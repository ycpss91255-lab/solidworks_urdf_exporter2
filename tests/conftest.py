"""Shared test setup."""
import os
import sys
import tempfile

# One BLAS thread per test process, set before numpy is imported: with
# ``-n auto`` every worker's SVD would otherwise start a thread per core, and
# the suite's time would depend on the machine.  A value the person set wins.
for _var in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_var, "1")

import pytest  # noqa: E402

FCL_REQUIRED = "fcl" in os.environ.get("SW2ROBOT_REQUIRE_EXTRAS", "").split(",")


def pytest_configure(config):
    # Importing the editor can load win32com.client through the exporter.
    # Set both paths before that first import, even for single-file runs.
    global requires_fcl
    _private_com_cache(config)
    from sw2robot.editor.autoinit import is_fcl_available

    requires_fcl = pytest.mark.skipif(
        not FCL_REQUIRED and not is_fcl_available(),
        reason="needs the optional python-fcl package (pip install python-fcl, "
        'or the [ui] extra: pip install -e ".[ui,test]")',
    )


def _private_com_cache(config):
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


@pytest.fixture(autouse=True, scope="session")
def _reports_on_stdout_as_a_command_shows_them():
    """The ``sw2robot`` loggers' reports go to stdout as under a command
    (:func:`sw2robot._log.configure_cli_logging`), whatever test ran first:
    a test that reads what the user sees in the terminal sees them too."""
    from sw2robot._log import configure_cli_logging

    configure_cli_logging()


@pytest.fixture(autouse=True)
def _own_data_dir(tmp_path_factory, monkeypatch):
    """sw2robot's per-user data (the SolidWorks settings records) goes to a
    folder of the test, never to the user's own."""
    from sw2robot.exporter.sw_user_prefs import DATA_DIR_ENV
    monkeypatch.setenv(DATA_DIR_ENV, str(tmp_path_factory.mktemp("data")))


@pytest.fixture(autouse=True)
def _fresh_group_relations(monkeypatch):
    """Start each test with no stored rigid-group relations.

    A build reuses the whole-assembly solve of an earlier build with the
    same mates and settings (``tree.read_group_relations``); a test that
    replaces a function inside the solve must see it run.
    """
    from sw2robot.exporter.modelparts import tree
    monkeypatch.setattr(tree, "_relations", type(tree._relations)())
