"""Real two-commit PRs, including a bug whose fix must stay out of the base."""
import subprocess
import sys
from pathlib import Path

import pytest

GATE = Path(__file__).with_name("pr_gate.py").resolve()
BODY = """## Failing case
Base SHA: abcdef0
Public fixture: synthetic
Command: pytest
Expected: two
Actual: one
## Test record
Positive: new match
Negative: existing match
Abnormal: empty input
## Review
1. Scope: new rule
2. Defaults: unchanged
3. Tests: see above
4. Reuse: same helper
5. Float: integer only
6. Platform: UTF-8
7. Exceptions: propagated
8. Entry points: CLI only
"""
OLD = """def fallback():
    return open("legacy")
"""


@pytest.fixture
def pr(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)

    def git(*args):
        subprocess.run(["git", *args], check=True)

    def save(files):
        for name, content in files.items():
            path = Path(name)
            path.parent.mkdir(exist_ok=True, parents=True)
            path.write_text(content, encoding="utf-8")
        git("add", ".")
        git("-c", "user.name=sample", "-c", "user.email=test@example.org", "commit", "-qm", "sample")

    git("init", "-q")
    save({"app.py": OLD + "\nvalue = 1\n", "tests/test_old.py": "def test_old(): assert False\n",
          "handler.py": "try: f()\nexcept Exception:\n    log()\n    raise\n",
          "handler.js": "try {} catch {\n  // optional\n}\n",
          "rule.py": "def pick(x):\n    if is_fallback(x): return 1\n",
          "reader.py": "p.read_text(\n    encoding='utf8',\n)\n"})

    def run(files, error="", body=BODY, bug=False):
        if "renamed.py" in files:
            Path("app.py").rename("renamed.py")
        save(files)
        Path("body.md").write_text(body, encoding="utf-8")
        result = subprocess.run(
            [sys.executable, str(GATE), "--base", "HEAD^", "--body", "body.md",
             *(["--bug"] if bug else [])],
            capture_output=True, encoding="utf-8",
        )
        output = result.stdout + result.stderr
        assert result.returncode == bool(error), output
        assert error in output, output

    return run


@pytest.mark.parametrize(("name", "source", "error"), [
    ("a.py", "try: f()\nexcept Exception: pass", "BLE001"),
    ("a.py", "try: f()\nexcept: pass", "E722"),
    ("a.py", "try: f()\nexcept ValueError: pass", ""),
    ("a.js", "try {} catch (e) {\n}", "empty catch"),
    ("a.mjs", "try {} catch { /* optional storage */ }", ""),
    ("a.js", "// catch {}\nconst a = 'catch {}'", ""),
    ("a.js", "try {} catch { /* */ }", "empty catch"),
    ("a.js", 'const re = /[&<>"]/g; try {} catch {} // "end"', "empty catch"),
])
def test_exceptions(pr, name, source, error):
    pr({name: source}, error)


@pytest.mark.parametrize(("source", "error"), [
    ("open('x')", "encoding="),
    ("p.read_text()", "encoding="),
    ("p.write_text('測試', encoding=None)", "encoding="),
    ("p.open('rb')", ""),
    ("open('x', mode='wb')", ""),
    ("Image.open('x.bmp')", ""),
    ("tarfile.open('x', mode='r:gz')", ""),
    ("p.read_text('utf-8')", ""),
    ("open('x', 'r', -1, 'utf-8')", ""),
    ("p.write_text('x', encoding='utf-8')", ""),
    ("PY_TEMPLATE = '''import os\nwith open('{name}') as f: pass\n'''", "encoding="),
    ("LAUNCH = '''def generate_launch_description():\n    return p.read_text(encoding='utf8')'''", ""),
    ("PY_TEMPLATE = '''def broken(:\n    open('x')'''", "parse"),
    ('"""Example: open(path)"""', ""),
])
def test_encoding(pr, source, error):
    pr({"a.py": source}, error)


def test_untouched_debt(pr):
    pr({"app.py": OLD + "\nvalue = 2\n"})


def test_rename(pr):
    pr({"renamed.py": OLD + "\nvalue = 1\n"})


def test_deleted_decision(pr):
    pr({"app.py": "\nvalue = 1\n"}, "positive")


@pytest.mark.parametrize(("path", "remaining", "error"), [
    ("handler.py", "try: f()\nexcept Exception:\n    log()\n", "BLE001"),
    ("handler.py", "try: f()\nexcept Exception:\n    log()\n    return_value = None\n", "BLE001"),
    ("handler.py", "try: f()\nexcept Exception:\n    log()\nresult = None\n", "BLE001"),
    ("rule.py", "def pick(x):\n    if x: return 1\n", "positive"),
    ("handler.js", "try {} catch {\n}\n", "empty catch"),
    ("reader.py", "p.read_text(\n)\n", "encoding="),
])
def test_deleted_safeguard(pr, path, remaining, error):
    pr({path: remaining}, error)


@pytest.mark.parametrize(("source", "tests", "error"), [
    ("def classify(x): return x", "def test_positive(): pass", "negative"),
    ("def _excluded(x): return x", "# positive negative abnormal", "positive"),
    ("def fallback(): return None", "def test_positive_negative(): pass", "abnormal"),
    ("def classify(x): return x", "def test_positive(): pass\ndef test_negative(): pass\ndef test_abnormal(): pass", ""),
    ("def classify(x): return x", """import pytest
@pytest.mark.parametrize('x', [1,2,3], ids=['positive','negative','abnormal'])
def test_rule(x): pass""", ""),
    ("def normal(): return True", "def test_rule(): pass", ""),
])
def test_kinds(pr, source, tests, error):
    pr({"rule.py": source, "tests/test_rule.py": tests}, error)


@pytest.mark.parametrize(("old", "new", "error"), [
    ("Positive: new match", "Positive: <!-- add -->", "Positive"),
    ("Negative: existing match", "", "Negative"),
    ("Abnormal: empty input", "Abnormal: TBD", "Abnormal"),
    ("8. Entry points: CLI only", "8. Entry points:", "Entry points"),
    ("4. Reuse: same helper", "4. Reuse: same helper\n4. Reuse: copy", "Reuse"),
    ("## Failing case", "## Context", ""),
])
def test_body(pr, old, new, error):
    pr({"note.md": "sample"}, error, BODY.replace(old, new))


@pytest.mark.parametrize(("test", "error"), [
    ("assert value == 2", ""),
    ("assert value == 1", "no failing"),
    ("pass", "no failing"),
    ("assert (", "never closed"),
    ("import pytest; pytest.skip()", "no failing"),
    ("from pathlib import Path; Path('missing').read_bytes()", "no failing"),
    ("import missing_dependency_391", "no failing"),
    ("assert value == 2\nimport missing_dependency_391", "pytest"),
])
def test_red(pr, test, error):
    pr({"app.py": OLD + "\nvalue = 2\n",
        "tests/test_old.py": f"def test_old(): assert False\nfrom app import value\ndef test_new(): {test}\n"},
       error, bug=True)


@pytest.mark.parametrize("body", [
    BODY[BODY.index("## Test record"):],
    "## Failing case\n<!-- placeholder -->\n" + BODY[BODY.index("## Test record"):],
    BODY.replace("Actual: one", "Actual: "),
])
def test_bug_body(pr, body):
    pr({"note.md": "sample"}, "Failing case", body, bug=True)


def test_missing_tests(pr):
    pr({"note.md": "sample"}, "no changed tests", bug=True)


def test_bug_support(pr):
    pr({"tests/conftest.py": "import pytest\n@pytest.fixture\ndef expected(): return 2",
        "tests/test_value.py": "from app import value\ndef test_value(expected): assert value == expected"},
       bug=True)
