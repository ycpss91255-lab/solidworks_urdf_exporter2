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
