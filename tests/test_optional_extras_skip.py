"""Verify optional FCL behavior with fcl hidden from a fresh Python process."""

import os
import re
import subprocess
import sys
from pathlib import Path

_REPO_ROOT = Path(__file__).resolve().parent.parent

_TESTS = [
    "tests/test_coacd_collision.py::"
    "test_parts_ignore_intra_link_seams_catch_inter_link",
    "tests/test_collision_baseline_sync.py::"
    "test_rotated_world_overlap_is_baselined_not_flagged_new",
    "tests/test_coacd_collision.py::test_load_collision_parts_roundtrip",
]


def _run_without_fcl(*, require_fcl):
    args = ["-q", "-rs", "-p", "no:cacheprovider", *_TESTS]
    code = (
        "import sys; sys.modules['fcl'] = None; import pytest; "
        f"sys.exit(pytest.main({args!r}))"
    )
    env = dict(os.environ)
    env.pop("SW2ROBOT_REQUIRE_EXTRAS", None)
    if require_fcl:
        env["SW2ROBOT_REQUIRE_EXTRAS"] = "fcl"
    env["PYTHONPATH"] = os.pathsep.join(p for p in sys.path if p)
    env["PYTHONIOENCODING"] = "utf-8"
    return subprocess.run(
        [sys.executable, "-c", code],
        cwd=_REPO_ROOT,
        env=env,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        timeout=300,
    )


def _test_outcomes(stdout):
    summary = stdout.rstrip().splitlines()[-1] if stdout.strip() else ""
    return {
        outcome: int(count)
        for count, outcome in re.findall(
            r"\b(\d+) (passed|skipped|failed|errors?)\b", summary
        )
    }


def test_fcl_tests_skip_when_python_fcl_is_missing():
    # Fork developer installs allow missing FCL. Required CI extras still fail below.
    proc = _run_without_fcl(require_fcl=False)
    output = proc.stdout + proc.stderr
    assert proc.returncode == 0, output
    assert _test_outcomes(proc.stdout) == {"passed": 1, "skipped": 2}, output
    assert re.search(r"(?m)^SKIPPED.*python-fcl", proc.stdout), output


def test_fcl_tests_fail_when_python_fcl_is_required():
    proc = _run_without_fcl(require_fcl=True)
    output = proc.stdout + proc.stderr
    assert proc.returncode != 0, output
    assert _test_outcomes(proc.stdout) == {"passed": 1, "failed": 2}, output
