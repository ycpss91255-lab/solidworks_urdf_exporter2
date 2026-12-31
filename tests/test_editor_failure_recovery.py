"""Exercise failure recovery at the real HTTP and worker boundaries."""
import threading
import urllib.error
import xml.etree.ElementTree as ET
from queue import Queue

import pytest
import yaml
from test_expand import _get_json, _post_json, _server, make_coordinate_frame_graph

from sw2robot.editor.server import commit, export, jobs, routes_joints
from sw2robot.exporter import export as builder
from sw2robot.exporter import ros_export


@pytest.fixture
def editor(tmp_path, monkeypatch):
    monkeypatch.setattr(commit, "_history", {})
    config = "base: plate-1\ncoordinate_system_links: off\n"
    with _server(tmp_path, make_coordinate_frame_graph(), config) as (base, yml):
        builder.build(str(yml.parent), config_path=str(yml), check_geometry=False)
        yield base, yml


def _start(base, path):
    try:
        return _get_json(base, path)[0]
    except urllib.error.HTTPError as error:
        error.close()
        return error.code


@pytest.mark.parametrize("path, module, target, success, status_path, failure", [
    pytest.param("/api/export/zip/start?ack=1", export, "_export_target",
                 ("t", b"zip"), None, AttributeError, id="export"),
    pytest.param("/api/auto_limits", routes_joints, "_run_auto_limits",
                 ([], None), "/api/auto_limits/status", KeyError, id="limits"),
    pytest.param("/api/collision/preview/init", ros_export, "collision_preview_glbs",
                 None, "/api/collision/preview/status", AssertionError, id="preview"),
])
def test_abnormal_worker_error_releases_guards_for_retry(
        editor, monkeypatch, path, module, target, success, status_path, failure):
    base, _ = editor
    workers = Queue()
    release = threading.Event()
    exc = failure("injected worker failure")

    def work(*args, **kwargs):
        workers.put(threading.current_thread())
        if not release.is_set():
            assert release.wait(20)
            raise exc
        return success

    monkeypatch.setattr(module, target, work)
    # Isolate even a broken worker that exits without clearing its running bit.
    for state in (jobs._prog, jobs._coll_preview_job, routes_joints._limjob):
        for key, value in list(state.items()):
            monkeypatch.setitem(state, key, value)
    assert _start(base, path) == 200
    worker = workers.get(timeout=10)
    try:
        assert _start(base, path) == 409
    finally:
        release.set()
        worker.join(10)
    assert not worker.is_alive()
    progress = _get_json(base, "/api/progress")[1]
    detail = _get_json(base, status_path)[1] if status_path else progress
    assert _start(base, path) == 200, (progress, detail)
    retry = workers.get(timeout=10)
    retry.join(10)
    assert not retry.is_alive()
    for state in (progress, detail):
        assert not state["running"]
        assert state["error"] == f"{failure.__name__}: {exc}"
    assert progress["done"]
    final = _get_json(base, "/api/progress")[1]
    assert final["done"] and not final["error"] and not final["cancelled"]


@pytest.mark.parametrize("endpoint, edit", [
    ("joint_config", None),
    ("set_inertial", {"link": "base_link", "mass": 0.42}),
    ("set_link_inertial", {"link": "base_link", "inertial": {"mass": 0.42}}),
    ("cad_motion", {"kind": "solving", "key": "", "value": "rigid"}),
    ("frame_links", {"names": ["top_servo_frame"]}),
    ("root_cad_frame", {"world_link": "top_servo_frame"}),
    ("subassembly_packages", {"name": "removed-1", "package": ""}),
    ("set_root_pose", {"xyz": [0.01, 0, 0]}),
    ("undo", {}),
    ("redo", {}),
])
def test_abnormal_post_restores_edit_and_history_before_positive_retry(
        editor, monkeypatch, endpoint, edit):
    base, yml = editor
    path = "/api/" + endpoint
    if endpoint in ("undo", "redo"):
        initial = yml.read_bytes()
        assert _post_json(base, path, {})[0] == 400
        assert yml.read_bytes() == initial
        assert commit._hist(str(yml.parent)) == {"undo": [], "redo": []}
        assert _post_json(base, "/api/set_root_pose", {"xyz": [0.01, 0, 0]})[0] == 200
        if endpoint == "redo":
            assert _post_json(base, "/api/undo", {})[0] == 200
            assert yml.read_bytes().splitlines() == initial.splitlines()
        # An external editor changed only line endings. Keep the build in sync.
        yml.write_bytes(yml.read_bytes().replace(b"\r\n", b"\n").replace(b"\n", b"\r\n"))
        builder.build(str(yml.parent), config_path=str(yml), check_geometry=False)
        assert b"\r\n" in yml.read_bytes()
    elif endpoint == "joint_config":
        config = _get_json(base, path)[1]
        edit = {"configuration": config["configuration"], "scope": "shared",
                "yaml": config["shared_yaml"] + "\nroot_xyz: [0.01, 0, 0]\n"}
    elif endpoint == "subassembly_packages":
        with yml.open("a", encoding="utf-8", newline="\n") as f:
            f.write("packages: {removed-1: missing_description}\n")
    before = yml.read_bytes()
    outputs = [yml.parent / "urdf/t.urdf", yml.parent / builder.ROOT_FRAME_FILE]
    original = [p.read_bytes() if p.exists() else None for p in outputs]
    history = commit._hist_copy(str(yml.parent))
    build = builder.build
    attempted = []

    def fail_once(*args, **kwargs):
        result = build(*args, **kwargs)
        if not attempted:
            attempted.append(yml.read_bytes())
            raise AssertionError("after rebuild")
        return result

    monkeypatch.setattr(builder, "build", fail_once)
    status, body = _post_json(base, path, edit)
    assert attempted and attempted[0] != before
    assert yml.read_bytes() == before
    assert commit._hist(str(yml.parent)) == history
    assert [p.read_bytes() if p.exists() else None for p in outputs] == original
    assert status == 500 and body["error"] == "AssertionError: after rebuild"
    assert _post_json(base, path, edit)[0] == 200
    assert yml.read_bytes() == attempted[0]


def test_negative_invalid_frame_never_rebuilds(editor, monkeypatch):
    base, yml = editor
    before = yml.read_bytes()
    monkeypatch.setattr(builder, "build", lambda *a, **kw: pytest.fail("invalid edit rebuilt"))
    status, body = _post_json(base, "/api/frame_links", {"names": ["absent"]})
    assert status == 400 and "unknown CAD frames" in body["error"]
    assert yml.read_bytes() == before
    assert commit._hist(str(yml.parent)) == {"undo": [], "redo": []}


@pytest.mark.parametrize("failure", [ET.ParseError, ArithmeticError, yaml.YAMLError])
def test_abnormal_parse_error_returns_json(editor, monkeypatch, failure):
    base, _ = editor

    def broken(*args, **kwargs):
        raise failure("unexpected failure")

    monkeypatch.setattr(builder, "build", broken)
    status, body = _post_json(base, "/api/set_inertial", {"link": "base_link", "mass": 0.42})
    assert status == 500 and body["error"] == f"{failure.__name__}: unexpected failure"

