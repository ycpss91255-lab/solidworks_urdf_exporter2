"""Tests that need an optional extra must skip, not fail, when it is missing.

python-fcl is an optional dependency (only needed for live self-collision
queries).  Without it the fcl-backed tests must report a clear skip reason
instead of failing with RuntimeError.  The check runs the affected tests in a
subprocess where ``fcl`` is made unimportable, so it behaves the same whether
or not python-fcl is installed in the current environment.
"""
import os
import subprocess
import sys

_REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

_FCL_TESTS = [
    "tests/test_coacd_collision.py::"
    "test_parts_ignore_intra_link_seams_catch_inter_link",
    "tests/test_collision_baseline_sync.py::"
    "test_rotated_world_overlap_is_baselined_not_flagged_new",
]


def test_fcl_tests_skip_when_python_fcl_is_missing():
    # sys.modules['fcl'] = None makes importlib.util.find_spec('fcl') return
    # None, so skrobot's is_fcl_available() reports False.
    code = (
        "import sys; sys.modules['fcl'] = None; import pytest; "
        "sys.exit(pytest.main(['-q', '-rs', '-p', 'no:cacheprovider', "
        + ", ".join(repr(n) for n in _FCL_TESTS)
        + "]))"
    )
    env = dict(os.environ)
    env["PYTHONPATH"] = os.pathsep.join(p for p in sys.path if p)
    env["PYTHONIOENCODING"] = "utf-8"
    proc = subprocess.run(
        [sys.executable, "-c", code],
        cwd=_REPO_ROOT,
        env=env,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        timeout=300,
    )
    out = proc.stdout
    assert "2 skipped" in out, out
    assert "failed" not in out, out
    assert "error" not in out, out
    assert "python-fcl" in out, out
    assert proc.returncode == 0, out
