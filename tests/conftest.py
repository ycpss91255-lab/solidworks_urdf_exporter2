import os
import sys
import tempfile

import pytest

from sw2robot.editor.autoinit import is_fcl_available

FCL_REQUIRED = "fcl" in os.environ.get("SW2ROBOT_REQUIRE_EXTRAS", "").split(",")

requires_fcl = pytest.mark.skipif(
    not FCL_REQUIRED and not is_fcl_available(),
    reason="needs the optional python-fcl package (pip install python-fcl, "
    'or the [ui] extra: pip install -e ".[ui,test]")',
)


def pytest_configure(config):
    if sys.platform != "win32":
        return
    try:
        import win32com
    except ImportError:
        # pywin32 is optional for checkouts that only test the SW-free paths.
        return

    # pywin32 initializes dicts.dat on the first win32com.client import.
    # Give each process a fresh cache before test collection imports it.
    cache = tempfile.TemporaryDirectory(prefix="sw2robot-pytest-gen-py-")
    config.add_cleanup(cache.cleanup)
    win32com.__gen_path__ = cache.name
    win32com.gen_py.__path__ = [cache.name]


@pytest.fixture(autouse=True)
def _no_background_mesh_conversion(monkeypatch):
    """Leave out the editor's background 3DXML -> GLB conversion.

    Every package open starts a thread that converts each ``.3dxml`` of the
    package, and a test's thread outlives the test: on one xdist worker they
    pile up and take the GIL from the tests after them.  No test reads that
    conversion; a mesh the viewer asks for is still converted when it is
    served.
    """
    try:
        from sw2robot.editor import webserver
    except ImportError:
        return
    monkeypatch.setattr(webserver, "_preconvert_meshes", lambda _pkg: None)
