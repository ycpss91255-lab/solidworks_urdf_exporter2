"""Early test setup shared by the pytest controller and xdist workers."""

import sys
import tempfile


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
