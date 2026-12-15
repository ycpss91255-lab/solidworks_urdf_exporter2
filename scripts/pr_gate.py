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
