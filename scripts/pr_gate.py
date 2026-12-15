"""Check the committed branch against its target, locally and in CI."""
import argparse
import ast
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import textwrap
from pathlib import Path


def git(*args):
    return subprocess.check_output(["git", *args]).decode("utf-8")


def changes(base):
    names = git("diff", "--name-only", "-z", "--diff-filter=AMR", base, "HEAD")
    for name in names.split("\0"):
        path = Path(name)
        if path.suffix not in {".py", ".js", ".mjs", ".cjs"} or path.is_symlink():
            continue
        diff = git("--literal-pathspecs", "diff", "-U0", base, "HEAD", "--", name)
        lines = set()
        for start, count in re.findall(r"^@@ -[\d,]+ \+(\d+)(?:,(\d+))? @@", diff, re.M):
            lines.update(range(int(start), int(start) + int(count or 1)))
        if lines:
            yield path, lines, git("show", f"HEAD:{name}")


def exceptions(path, lines, source):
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
    tokens = r"""//[^\n]*|/\*.*?\*/|'(?:\\.|[^'\\])*'|"(?:\\.|[^"\\])*"|\x60(?:\\.|[^\x60\\])*\x60"""
    handler = r"\bcatch\s*(?:\([^)]*\)\s*)?\{(?P<body>(?:\s|//[^\n]*|/\*.*?\*/)*)\}"
    for match in re.finditer(tokens + "|" + handler, source, re.S):
        body = match["body"]
        if body is None or body.strip(" \t\r\n/*"):
            continue
        row = source.count("\n", 0, match.start()) + 1
        if not lines.isdisjoint(range(row, row + match[0].count("\n") + 1)):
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
                    (item.path.relative_to(Path.cwd()).as_posix(), item.originalname)
                    in self.selected]

    def pytest_runtest_logreport(self, report):
        if report.failed:
            if report.when == "call":
                self.failed = True
            else:
                self.error = True


def red_on_base(base, tests):
    if not tests:
        yield "bug: no changed tests"
        return
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp) / "base"
        git("worktree", "add", "--quiet", "--detach", str(root), base)
        try:
            for name in tests:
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
    if name == "open":
        # Path.open(mode) vs open(file, mode) and io.open(file, mode).
        index = int(isinstance(func, ast.Name) or ast.unparse(func.value) in {"io", "builtins"})
        mode = keywords.get("mode", call.args[index] if len(call.args) > index else None)
        if isinstance(mode, ast.Constant) and isinstance(mode.value, str) and "b" in mode.value:
            return False
    encoding = keywords.get("encoding")
    return encoding is None or isinstance(encoding, ast.Constant) and not encoding.value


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
        if not re.search(r"(?i)(?:^|_)(?:py|python|launch)(?:_|$)", name):
            continue
        if isinstance(value, ast.JoinedStr):
            source = "".join(v.value if isinstance(v, ast.Constant) else "placeholder"
                             for v in value.values)
        else:
            source = value.value
        if not isinstance(source, str) or not re.search(r"\b(open|read_text|write_text)\s*\(", source):
            continue
        try:
            template = ast.parse(textwrap.dedent(source))
        except SyntaxError as exc:
            yield f"{path}:{value.lineno}: cannot parse {name}: {exc.msg}"
            continue
        for call in ast.walk(template):
            if isinstance(call, ast.Call) and text_io(call):
                row = value.lineno + call.lineno - 1
                if not lines.isdisjoint(range(row, value.lineno + call.end_lineno)):
                    yield f"{path}:{row}: {name} needs encoding="
