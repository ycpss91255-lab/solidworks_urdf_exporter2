"""The editor's first page load on a freshly started server (issue #60).

The page fires its first API calls together.  Before the fix, the request
handlers imported ``skrobot.utils`` and the exporter modules lazily, so two
request threads could enter ``skrobot.utils`` through different modules at
the same moment (the package ``__init__`` in one, ``skrobot.utils.inertia``
directly in the other).  Python's import locks then raised
``_DeadlockError`` in one thread and that call answered HTTP 500.

Each round starts the server in a fresh interpreter, because the race only
exists while nothing has imported those modules yet.
"""

import concurrent.futures as cf
import html
import os
import re
import shutil
import socket
import subprocess
import sys
import time
import urllib.error
import urllib.request

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
EXAMPLE = os.path.join(ROOT, "examples", "fingertip")

# the calls the editor page makes on load, in the order it makes them
FIRST_CALLS = ["/api/info", "/api/subassemblies", "/api/root_pose",
               "/api/components", "/api/collision_config",
               "/api/collision/init", "/api/collision/init"]
ROUNDS = 3


def _env():
    """The child interpreter sees the same modules as this one."""
    env = dict(os.environ)
    env["PYTHONPATH"] = os.pathsep.join(p for p in sys.path if p)
    env["PYTHONIOENCODING"] = "utf-8"
    env["PYTHONUNBUFFERED"] = "1"         # the log survives the kill below
    return env


def _free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def _get(base, path):
    try:
        with urllib.request.urlopen(base + path, timeout=120) as r:
            r.read()
            return r.status, ""
    except urllib.error.HTTPError as e:
        body = e.read().decode("utf-8", "replace")
        m = re.search(r"Message: (.*?)</p>", body, re.S)
        return e.code, html.unescape(m.group(1)) if m else body[:300]


@pytest.fixture(scope="module")
def built_package(tmp_path_factory):
    """A built copy of examples/fingertip, so the server does not build (and
    thereby import the exporter) before it starts serving."""
    pkg = tmp_path_factory.mktemp("cold") / "fingertip"
    shutil.copytree(EXAMPLE, pkg)
    proc = subprocess.run(
        [sys.executable, "-m", "sw2robot.exporter.build", str(pkg),
         "--config", str(pkg / "fingertip.joints.yaml")],
        cwd=ROOT, env=_env(), capture_output=True, text=True,
        encoding="utf-8", errors="replace", timeout=600)
    assert proc.returncode == 0, proc.stdout + proc.stderr
    assert (pkg / "urdf" / "fingertip.urdf").is_file()
    return pkg


def _cold_start(pkg, log_path):
    port = _free_port()
    base = f"http://127.0.0.1:{port}"
    with open(log_path, "w", encoding="utf-8") as log:
        proc = subprocess.Popen(
            [sys.executable, "-m", "sw2robot.editor.webserver", str(pkg),
             "--port", str(port), "--no-browser"],
            cwd=ROOT, env=_env(), stdout=log, stderr=subprocess.STDOUT)
        try:
            deadline = time.monotonic() + 120
            while True:
                if proc.poll() is not None:
                    break
                try:
                    urllib.request.urlopen(base + "/api/version",
                                           timeout=2).read()
                    break
                except (urllib.error.URLError, OSError):
                    if time.monotonic() > deadline:
                        break
                    time.sleep(0.1)
            assert proc.poll() is None, "the editor server exited early"
            with cf.ThreadPoolExecutor(len(FIRST_CALLS)) as ex:
                results = list(ex.map(lambda p: (p, *_get(base, p)),
                                      FIRST_CALLS))
        finally:
            proc.kill()
            proc.wait(timeout=30)
    with open(log_path, encoding="utf-8", errors="replace") as f:
        return results, f.read()


@pytest.mark.parametrize("round_no", range(1, ROUNDS + 1))
def test_first_page_load_has_no_500(built_package, tmp_path, round_no):
    results, log = _cold_start(built_package, tmp_path / "server.log")
    failed = [(path, code, msg) for path, code, msg in results if code >= 500]
    assert not failed, f"HTTP 5xx on a cold start: {failed}\n{log[-3000:]}"
    assert "_DeadlockError" not in log, log[-3000:]
    assert "deadlock detected" not in log, log[-3000:]
