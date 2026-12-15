"""Check the committed branch against its target, locally and in CI."""
import argparse
import ast
import json
import os
import re
import subprocess
import sys
import tempfile
import textwrap
from pathlib import Path


def git(*args):
    return subprocess.check_output(["git", *args]).decode("utf-8")


def changes(base):
    entries = iter(git("diff", "-M", "--name-status", "-z", base, "HEAD").split("\0")[:-1])
    for status in entries:
        old = next(entries)
        name = next(entries) if status.startswith("R") else old
        path = Path(name)
        if path.suffix not in {".py", ".js", ".mjs", ".cjs"} or path.is_symlink():
            continue
        diff = git("--literal-pathspecs", "diff", "-M", "-U0", base, "HEAD", "--", old, name)
        lines = set()
        removed = {}
        gaps = set()
        offsets = []
        for prev, size, start, count in re.findall(r"^@@ -(\d+)(?:,(\d+))? \+(\d+)(?:,(\d+))? @@", diff, re.M):
            offsets.append((int(prev), int(count or 1) - int(size or 1)))
            lines.update(range(int(start), int(start) + int(count or 1)))
            for row in range(int(prev), int(prev) + int(size or 1)):
                removed[row] = int(start)
            if count == "0":
                gaps.add(int(start))
        if not lines and not removed:
            continue
        source = "" if status == "D" else git("show", f"HEAD:{name}")
        prior = ast.parse(git("show", f"{base}:{old}")) if removed and old.endswith(".py") else None
        if prior:
            # Ruff reports a newly swallowed exception at the handler header,
            # even when its last statement was replaced by dedented code.
            for handler in ast.walk(prior):
                if not isinstance(handler, ast.ExceptHandler) or handler.lineno in removed:
                    continue
                if any(isinstance(n, ast.Raise) and n.lineno in removed for n in ast.walk(handler)):
                    lines.add(handler.lineno + sum(delta for row, delta in offsets if row < handler.lineno))
        yield path, lines, source, prior, removed, gaps


def exceptions(path, lines, source, gaps):
    if path.suffix == ".py":
        result = subprocess.run(
            ["ruff", "check", "--isolated", "--select", "BLE001,E722",
             "--output-format=json", "--stdin-filename", str(path), "-"],
            input=source, capture_output=True, encoding="utf-8",
        )
        if result.returncode > 1:
            raise ValueError(result.stderr)
        for item in json.loads(result.stdout):
            row = item["location"]["row"]
            if row in lines:
                yield f"{path}:{row}: {item['code']} {item['message']}"
        return

    # Skip quoted examples and comments before matching an empty handler.
    tokens = r"""//[^\n]*|/\*.*?\*/|/(?:\\.|\[(?:\\.|[^\]\\])*\]|[^/\\\n[])+/[a-z]*|'(?:\\.|[^'\\])*'|"(?:\\.|[^"\\])*"|\x60(?:\\.|[^\x60\\])*\x60"""
    handler = r"\bcatch\s*(?:\([^)]*\)\s*)?\{(?P<body>(?:\s|//[^\n]*|/\*(?:(?!\*/).)*\*/)*)\}"
    for match in re.finditer(tokens + "|" + handler, source, re.S):
        body = match["body"]
        if body is None or body.strip(" \t\r\n/*"):
            continue
        row = source.count("\n", 0, match.start()) + 1
        last = row + match[0].count("\n")
        if not lines.isdisjoint(range(row, last + 1)) or not gaps.isdisjoint(range(row, last)):
            yield f"{path}:{row}: empty catch needs a reason comment"


REVIEW = ("Scope", "Defaults", "Tests", "Reuse", "Float", "Platform", "Exceptions", "Entry points")
KINDS = ("Positive", "Negative", "Abnormal")


def record(body, bug):
    clean = re.sub(r"<!--.*?(?:-->|\Z)", "", body, flags=re.S)
    sections = re.split(r"(?m)^##[ \t]+(.+?)\s*$", clean)

    def fields(title, names, numbered=False):
        blocks = [content for heading, content in zip(sections[1::2], sections[2::2])
                  if heading.strip().casefold() == title.casefold()]
        if len(blocks) != 1:
            yield f"expected one ## {title}"
            return
        for index, name in enumerate(names, 1):
            prefix = rf"{index}\. " if numbered else ""
            values = re.findall(rf"^{prefix}{name}:[ \t]*(.*)$", blocks[0], re.I | re.M)
            if len(values) != 1 or values[0].strip().lower() in {"", "-", "tbd", "todo", "n/a"}:
                yield f"{title}: fill in {name} once"
            elif name == "Base SHA" and not re.fullmatch(r"[0-9a-fA-F]{7,40}", values[0].strip()):
                yield "Failing case: invalid Base SHA"

    if bug:
        yield from fields("Failing case", ("Base SHA", "Public fixture", "Command", "Expected", "Actual"))
    yield from fields("Test record", KINDS)
    yield from fields("Review", REVIEW, numbered=True)


def is_test(path):
    return path.suffix == ".py" and (path.name.startswith("test_") or path.name.endswith("_test.py"))


class ChangedTests:
    """Count only call-phase failures from changed test functions."""

    def __init__(self, selected):
        self.selected = selected
        self.failed = False
        self.error = False

    def pytest_collection_modifyitems(self, items):
        items[:] = [item for item in items if
                    (item.path.relative_to(Path.cwd()).as_posix(), item.location[1] + 1)
                    in self.selected]

    def pytest_runtest_logreport(self, report):
        if report.failed:
            if report.when == "call":
                self.failed = True
            else:
                self.error = True

    def pytest_exception_interact(self, call):
        if isinstance(call.excinfo.value, (FileNotFoundError, ImportError)):
            self.error = True


def red_on_base(base, tests):
    if not tests:
        yield "bug: no changed tests"
        return
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp) / "base"
        git("worktree", "add", "--quiet", "--detach", str(root), base)
        try:
            support = git("diff", "--name-only", "-z", "--diff-filter=AMR", base, "HEAD", "--", "tests/")
            for name in sorted(set(tests).union(filter(None, support.split("\0")))):
                if Path(name).is_symlink():
                    raise ValueError(f"unsupported test symlink: {name}")
                dest = root / name
                if not dest.resolve().is_relative_to(root.resolve()):
                    raise ValueError(f"unsafe test path: {name}")
                dest.parent.mkdir(parents=True, exist_ok=True)
                dest.write_bytes(subprocess.check_output(["git", "show", f"HEAD:{name}"]))
            # A fresh interpreter prevents imports from the head checkout.
            run = subprocess.run(
                [sys.executable, "-I", str(Path(__file__).resolve()), "--run-tests"],
                cwd=root, input=json.dumps(tests), encoding="utf-8",
                env={k: v for k, v in os.environ.items() if k != "PYTEST_ADDOPTS"},
            )
            if run.returncode:
                yield "base pytest: no failing changed test or collection/setup error"
        finally:
            git("worktree", "remove", "--force", str(root))


def run_tests():
    import pytest

    tests = json.load(sys.stdin)
    sys.path.insert(0, os.getcwd())
    plugin = ChangedTests({(path, name) for path, names in tests.items() for name in names})
    status = pytest.main(["-q", "--tb=short", "--", *tests], plugins=[plugin])
    return int(status != pytest.ExitCode.TESTS_FAILED or not plugin.failed or plugin.error)


def touched(node, lines):
    first = min([node.lineno, *(d.lineno for d in getattr(node, "decorator_list", []))])
    return not lines.isdisjoint(range(first, node.end_lineno + 1))


def text_io(call):
    func = call.func
    name = func.attr if isinstance(func, ast.Attribute) else getattr(func, "id", "")
    if name not in {"open", "read_text", "write_text"}:
        return False
    keywords = {arg.arg: arg.value for arg in call.keywords}
    position = int(name == "write_text")
    if name == "open":
        # Path.open(mode) vs open(file, mode) and io.open(file, mode).
        receiver = ast.unparse(func.value) if isinstance(func, ast.Attribute) else ""
        if receiver in {"Image", "PIL.Image", "tarfile", "os", "webbrowser", "zipfile"}:
            return False
        index = int(receiver in {"", "io", "builtins", "gzip", "lzma", "bz2"})
        position = index + 2
        mode = keywords.get("mode", call.args[index] if len(call.args) > index else None)
        if isinstance(mode, ast.Constant) and isinstance(mode.value, str) and re.fullmatch(r"[rwax+]*b[rwax+]*", mode.value):
            return False
        if receiver in {"gzip", "lzma", "bz2"} and (mode is None or (
            isinstance(mode, ast.Constant) and isinstance(mode.value, str) and "t" not in mode.value
        )):
            return False
    encoding = keywords.get("encoding", call.args[position] if len(call.args) > position else None)
    return encoding is None or (isinstance(encoding, ast.Constant) and not encoding.value)


def encoding_errors(path, tree, lines):
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and touched(node, lines) and text_io(node):
            yield f"{path}:{node.lineno}: text I/O needs encoding="
        if not isinstance(node, ast.Assign) or not touched(node, lines):
            continue
        value = node.value
        if not isinstance(value, (ast.Constant, ast.JoinedStr)):
            continue
        name = ast.unparse(node.targets[0])
        if isinstance(value, ast.JoinedStr):
            source = "".join(v.value if isinstance(v, ast.Constant) else "placeholder"
                             for v in value.values)
        else:
            source = value.value
        if not isinstance(source, str) or not re.search(r"\b(open|read_text|write_text)\s*\(", source):
            continue
        if not (re.search(r"(?i)(?:^|_)(?:py|python|launch|template)(?:_|$)", name)
                or (source.startswith("#!/") and "python" in source.splitlines()[0])
                or "def generate_launch_description(" in source):
            continue
        try:
            template = ast.parse(textwrap.dedent(source))
        except SyntaxError as exc:
            yield f"{path}:{value.lineno}: cannot parse {name}: {exc.msg}"
            continue
        for call in ast.walk(template):
            if isinstance(call, ast.Call) and text_io(call):
                row = value.lineno + call.lineno - 1
                if value.lineno == value.end_lineno or not lines.isdisjoint(range(row, value.lineno + call.end_lineno)):
                    yield f"{path}:{row}: {name} needs encoding="


DECISION = re.compile(r"classif|exclu(?:de|sion)|fallback|fastener", re.I)


def decision_changed(path, tree, lines):
    for node in ast.walk(tree):
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
            if DECISION.search(node.name) and touched(node, lines):
                return True
        if isinstance(node, (ast.Name, ast.Attribute)) and node.lineno in lines:
            if DECISION.search(ast.unparse(node)):
                return True
    return bool(DECISION.search(path.stem))


def test_ids(node):
    yield node.name
    for decorator in node.decorator_list:
        if not isinstance(decorator, ast.Call) or not ast.unparse(decorator.func).endswith(".parametrize"):
            continue
        for call in ast.walk(decorator):
            if isinstance(call, ast.keyword) and call.arg in {"id", "ids"}:
                for v in ast.walk(call.value):
                    if isinstance(v, ast.Constant) and isinstance(v.value, str):
                        yield v.value


def check(base, body, bug):
    errors = list(record(body, bug))
    tests = {}
    kinds = set()
    decisions = []
    for path, lines, source, prior, removed, gaps in changes(base):
        if path.suffix != ".py":
            errors.extend(exceptions(path, lines, source, gaps))
            continue
        tree = ast.parse(source, filename=str(path))
        # Removing the encoding keyword can leave no new line inside the call.
        if prior and gaps:
            for node in ast.walk(prior):
                start = removed.get(getattr(node, "lineno", None))
                if start is None:
                    continue
                if isinstance(node, ast.keyword) and node.arg == "encoding" and start in gaps:
                    lines.update(n.lineno for n in ast.walk(tree) if isinstance(n, ast.Call)
                                 and n.lineno <= start < n.end_lineno)
        errors.extend(exceptions(path, lines, source, gaps))
        errors.extend(encoding_errors(path, tree, lines))
        if is_test(path):
            for node in ast.walk(tree):
                if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)) and node.name.startswith("test") and touched(node, lines):
                    tests.setdefault(path.as_posix(), []).append(
                        min([node.lineno, *(d.lineno for d in node.decorator_list)])
                    )
                    for label in test_ids(node):
                        kinds.update(re.split("[^a-z]+", label.lower()))
        elif "tests" not in path.parts and (
            decision_changed(path, tree, lines) or (prior and decision_changed(path, prior, removed.keys()))
        ):
            decisions.append(str(path))
    missing = [kind.lower() for kind in KINDS if kind.lower() not in kinds]
    if decisions and missing:
        errors.append(f"{', '.join(decisions)}: changed tests need names or ids for {', '.join(missing)}")
    if bug:
        errors.extend(red_on_base(base, tests))
    for error in errors:
        print(error, file=sys.stderr)
    return int(bool(errors))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base", default="origin/main")
    parser.add_argument("--body", type=Path, required=True)
    parser.add_argument("--bug", action="store_true")
    args = parser.parse_args()
    base = git("merge-base", args.base, "HEAD").strip()
    return check(base, args.body.read_text(encoding="utf-8-sig"), args.bug)


if __name__ == "__main__":
    try:
        sys.exit(run_tests() if sys.argv[1:] == ["--run-tests"] else main())
    except (OSError, ValueError, SyntaxError, subprocess.CalledProcessError) as exc:
        sys.exit(f"PR gate: {exc}")
