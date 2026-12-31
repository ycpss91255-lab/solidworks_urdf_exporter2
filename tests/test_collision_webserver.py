"""The editor's collision endpoints on the fingertip example: read the
``collision:`` config, set a link's entry (validated, undoable, rebuilt, rolled
back when the build refuses it) and fit primitives to a link's mesh."""
import json
import os
import shutil
import threading
import urllib.error
import urllib.request
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import trimesh
import yaml

from sw2robot.exporter import collision, ros_export

EXAMPLE = os.path.join("examples", "fingertip")
BACK = "fingertip_back_1"
BASE = "screwlock_male_hard_jointbase_v4_1"     # the root: URDF base_link
ARC = {"name": "arc_0", "type": "cylinder", "xyz": [0, 0.01, 0],
       "rpy": [0, 0, 0], "radius": 0.005, "length": 0.02}
_needs_skrobot = pytest.mark.skipif(
    not ros_export.skrobot_primitive_available(),
    reason="scikit-robot per-mesh primitive API not installed")
FIT_PATH = "/api/collision/fit"
FIT_CENTER = (0.31, -0.12, 0.24)


def _free_port():
    import socket
    s = socket.socket()
    s.bind(("", 0))
    port = s.getsockname()[1]
    s.close()
    return port


def _get(base, path):
    with urllib.request.urlopen(base + path) as r:
        return json.loads(r.read().decode("utf-8"))


def _post(base, path, body=None):
    req = urllib.request.Request(
        base + path, data=json.dumps(body or {}).encode(),
        headers={"Content-Type": "application/json"}, method="POST")
    try:
        with urllib.request.urlopen(req) as r:
            return r.status, json.loads(r.read().decode("utf-8"))
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read().decode("utf-8"))


@pytest.fixture
def server(tmp_path):
    from sw2robot.editor import webserver
    from sw2robot.editor.server.package_lock import _key as package_key
    from sw2robot.exporter.export import build

    if not os.path.isdir(EXAMPLE):
        pytest.skip("fingertip example not present")
    pkg = tmp_path / "fingertip"
    shutil.copytree(EXAMPLE, pkg)
    build(str(pkg), config_path=str(pkg / "fingertip.joints.yaml"))
    httpd, port = webserver._bind_free_port(webserver._Handler, _free_port())
    httpd.daemon_threads = True
    threading.Thread(target=httpd.serve_forever,
                     kwargs={"poll_interval": 0.01}, daemon=True).start()
    base = f"http://127.0.0.1:{port}"
    try:
        assert _get(base, f"/api/open?path={pkg}")["mode"] == "cad"
        yield base, pkg
    finally:
        httpd.shutdown()
        httpd.server_close()
        webserver._um["state"] = None
        webserver._history.pop(package_key(pkg), None)


def _config(pkg):
    return yaml.safe_load((pkg / "fingertip.joints.yaml").read_text()) or {}


def _urdf_link(pkg, name):
    root = ET.parse(pkg / "urdf" / "fingertip.urdf").getroot()
    return next(link for link in root.findall("link")
                if link.get("name") == name)


def test_set_read_and_undo_a_primitive(server):
    base, pkg = server
    assert _get(base, "/api/collision_config")["links"] == {}
    status, r = _post(base, "/api/set_collision",
                      {"link": BACK, "entry": {"primitives": [ARC]}})
    assert status == 200 and r["changed"] and r["key"] == BACK
    assert _config(pkg)["collision"][BACK]["primitives"][0]["radius"] == 0.005
    # the URDF on disk was rebuilt with it
    col = _urdf_link(pkg, BACK).find("collision")
    assert col.get("name") == "arc_0"
    assert col.find("geometry/cylinder").get("length") == "0.02"
    # the panel reads it back under the URDF link name
    links = _get(base, "/api/collision_config")["links"]
    assert links[BACK]["entry"]["combine"] == "replace"
    # flow-style vectors keep the block readable
    assert "xyz: [0.0, 0.01, 0.0]" in (pkg / "fingertip.joints.yaml").read_text()

    status, _r = _post(base, "/api/undo")
    assert status == 200
    assert "collision" not in _config(pkg)
    assert _urdf_link(pkg, BACK).find("collision/geometry/mesh") is not None


def test_the_root_link_maps_to_its_component(server):
    base, pkg = server
    status, r = _post(base, "/api/set_collision",
                      {"link": "base_link", "entry": {"mode": "hull"}})
    assert status == 200 and r["key"] == BASE
    assert _config(pkg)["collision"] == {BASE: {"mode": "hull"}}
    assert "base_link" in _get(base, "/api/collision_config")["links"]
    # clearing it drops the whole block
    status, _r = _post(base, "/api/set_collision",
                       {"link": "base_link", "entry": None})
    assert status == 200 and "collision" not in _config(pkg)


def test_bad_entries_change_nothing(server):
    base, pkg = server
    before = (pkg / "fingertip.joints.yaml").read_text()
    status, r = _post(base, "/api/set_collision",
                      {"link": BACK, "entry": {"mode": "convex"}})
    assert status == 400 and "mode must be one of" in r["error"]
    # valid, but the build refuses it: rolled back, no undo step left
    status, r = _post(base, "/api/set_collision", {
        "link": BACK, "entry": {"mode": "file", "file": "meshes/nope.stl"}})
    assert status == 400 and "nope.stl" in r["error"]
    assert (pkg / "fingertip.joints.yaml").read_text() == before
    assert _get(base, "/api/history")["undo"] == []


def test_fit_returns_editable_primitives(server):
    base, _pkg = server
    status, r = _post(base, "/api/collision/fit", {
        "link": BACK, "method": "spheres", "count": 8, "taken": ["fit_sphere_0"]})
    assert status == 200, r
    prims = r["primitives"]
    assert 1 <= len(prims) <= 8
    assert prims[0]["name"] == "fit_sphere_1"
    assert r["report"]["uncovered"] < 1e-3
    # they are valid config primitives as returned
    status, saved = _post(base, "/api/set_collision",
                          {"link": BACK, "entry": {"primitives": prims}})
    assert status == 200 and len(saved["entry"]["primitives"]) == len(prims)

    status, r = _post(base, "/api/collision/fit",
                      {"link": BACK, "method": "cones"})
    assert status == 400 and "method" in r["error"]


def _set_fit_mesh(pkg, mesh):
    rel = "meshes/test_fit.stl"
    mesh.export(pkg / rel)
    path = pkg / "urdf" / "fingertip.urdf"
    tree = ET.parse(path)
    link = tree.find(f"./link[@name='{BACK}']")
    for visual in link.findall("visual"):
        link.remove(visual)
    visual = ET.SubElement(link, "visual")
    ET.SubElement(visual, "origin", xyz=" ".join(map(str, FIT_CENTER)))
    ET.SubElement(ET.SubElement(visual, "geometry"), "mesh", filename=f"../{rel}")
    tree.write(path)


@_needs_skrobot
@pytest.mark.parametrize("method", ["box", "cylinder", "sphere", "auto"])
def test_fit_single_primitive(server, method):
    base, pkg = server
    if method == "cylinder":
        mesh = trimesh.creation.cylinder(radius=0.02, height=0.09, sections=64)
    elif method == "sphere":
        mesh = trimesh.creation.icosphere(radius=0.03)
    else:
        mesh = trimesh.creation.box(extents=(0.04, 0.06, 0.08))
    _set_fit_mesh(pkg, mesh)

    taken = [f"fit_{shape}_0" for shape in ("box", "cylinder", "sphere", "capsule")]
    status, result = _post(base, FIT_PATH, {"link": BACK, "method": method, "taken": taken})
    assert status == 200, result
    primitive, = result["primitives"]
    assert result["link"] == BACK
    assert result["report"]["count"] == 1
    assert result["report"]["uncovered"] < 0.001
    assert primitive["name"] and primitive["name"] not in taken
    assert primitive["xyz"] == pytest.approx(FIT_CENTER, abs=0.001)
    if method == "auto":
        assert primitive["type"] in {"box", "cylinder", "sphere", "capsule"}
        return
    assert primitive["type"] == method
    if method == "box":
        assert sorted(primitive["size"]) == pytest.approx([0.04, 0.06, 0.08], abs=0.001)
    elif method == "cylinder":
        assert primitive["radius"] == pytest.approx(0.02, abs=0.001)
        assert primitive["length"] == pytest.approx(0.09, abs=0.001)
    else:
        assert primitive["radius"] == pytest.approx(0.03, abs=0.001)


@_needs_skrobot
def test_fit_single_primitive_crops_region(server):
    base, pkg = server
    _set_fit_mesh(pkg, trimesh.creation.box(extents=(0.10, 0.08, 0.06)))
    center = (FIT_CENTER[0] + 0.01, *FIT_CENTER[1:])
    status, result = _post(base, FIT_PATH, {
        "link": BACK, "method": "box",
        "region": {"center": center, "half_extents": [0.02, 0.015, 0.01]},
    })
    assert status == 200, result
    primitive, = result["primitives"]
    assert primitive["xyz"] == pytest.approx(center, abs=0.001)
    assert sorted(primitive["size"]) == pytest.approx([0.02, 0.03, 0.04], abs=0.001)


def test_fit_unknown_method_lists_options(server):
    base, _pkg = server
    status, result = _post(base, FIT_PATH, {"link": BACK, "method": "cones"})
    assert status == 400
    for method in ("spheres", "capsules", "box", "cylinder", "sphere", "auto"):
        assert f"'{method}'" in result["error"]


def test_fit_missing_scikit_robot(server, monkeypatch):
    base, _pkg = server
    monkeypatch.setattr(ros_export, "skrobot_primitive_available", lambda: False)
    status, result = _post(base, FIT_PATH, {"link": BACK, "method": "box"})
    assert status == 400
    assert "scikit-robot" in result["error"]


@pytest.mark.parametrize("entry", [
    {"mode": "hull"},
    {"mode": "coacd"},
    {"mode": "file", "file": "meshes/override.stl"},
    {"primitives": [ARC]},
], ids=["hull", "coacd", "file", "primitives"])
def test_global_collision_preview_skips_configured_collision(server, monkeypatch, entry):
    base, pkg = server
    if entry.get("mode") == "coacd":
        monkeypatch.setattr(collision, "generated_parts", lambda *_: [
            trimesh.creation.box(extents=(0.01, 0.01, 0.01)).export(file_type="stl")])
    if entry.get("mode") == "file":
        trimesh.creation.box(extents=(0.01, 0.01, 0.01)).export(pkg / entry["file"])
    status, result = _post(base, "/api/set_collision", {"link": BACK, "entry": entry})
    assert status == 200, result
    overlays = ros_export.collision_preview_glbs(str(pkg), "fingertip", mode="hull")
    assert "base_link" in overlays
    assert BACK not in overlays


@pytest.mark.parametrize("method", ["box", "cylinder", "sphere", "auto"])
def test_panel_single_primitive_method_is_localized(method):
    web = Path(__file__).resolve().parents[1] / "sw2robot" / "editor" / "web"
    key = f"coll.fit{method.title()}"
    panel = (web / "collision-edit.js").read_text(encoding="utf-8")
    select = panel.split("sel('cl-fmethod',", 1)[1].split("]], f.method)", 1)[0]
    assert f"['{method}', t('{key}')" in select
    translations = (web / "i18n.js").read_text(encoding="utf-8")
    entry = translations.split(f"'{key}':", 1)[1].split("}", 1)[0]
    assert "en:" in entry and "ja:" in entry
    for locale in ("zh-CN", "zh-TW"):
        translations = (web / f"i18n.{locale}.js").read_text(encoding="utf-8")
        assert f"'{key}':" in translations


def test_fit_multi_box_keeps_frame_open_and_merges_leftover(server):
    from sw2robot.exporter.collision_fit import union_signed_distance

    base, pkg = server
    bars = [
        trimesh.creation.box(extents=(0.10, 0.01, 0.004)).apply_translation((0, y, 0))
        for y in (-0.025, 0.025)
    ] + [
        trimesh.creation.box(extents=(0.01, 0.039, 0.004)).apply_translation((x, 0, 0))
        for x in (-0.045, 0.045)
    ]
    # An isolated flat fragment just above one bar should expand that box.
    fragment = trimesh.Trimesh(
        vertices=[[-0.002, 0.024, 0.003], [0.002, 0.024, 0.003], [0, 0.026, 0.003]],
        faces=[[0, 1, 2]],
    )
    frame = trimesh.util.concatenate([*bars, fragment])
    frame.apply_transform(trimesh.transformations.rotation_matrix(0.4, (0, 0, 1)))
    _set_fit_mesh(pkg, frame)

    status, result = _post(base, FIT_PATH, {
        "link": BACK, "method": "multi-box", "taken": ["fit_box_0"],
    })
    assert status == 200, result
    boxes = collision.parse_link_collision(
        {"primitives": result["primitives"]}, "collision.frame").primitives
    assert [p.name for p in boxes] == [f"fit_box_{i}" for i in range(1, 5)]
    assert all(p.type == collision.BOX for p in boxes)
    assert result["report"]["count"] == 4
    assert union_signed_distance(boxes, [FIT_CENTER])[0] > 0.019
    assert union_signed_distance(boxes, frame.vertices + FIT_CENTER).max() < 1e-6
    thicknesses = sorted(min(box.size) for box in boxes)
    assert thicknesses == pytest.approx([0.004, 0.004, 0.004, 0.005], abs=1e-6)
    assert sorted(max(box.size) for box in boxes) == pytest.approx(
        [0.039, 0.039, 0.10, 0.10], abs=1e-6)


@pytest.mark.parametrize("edit", ["reset", "configuration", "noop", "invalid"])
def test_fork_frame_edits_invalidate_only_committed_previews(server, monkeypatch, edit):
    from sw2robot.editor import webserver as web

    base, pkg = server
    if edit == "reset":
        assert _post(base, "/api/set_root_pose", {"xyz": [0.01, 0, 0]})[0] == 200
    before = (pkg / "urdf/fingertip.urdf").read_bytes()
    parts = {"base_link": "/pkg/old.glb"}
    job = dict(web._coll_preview_job, running=True, parts=parts.copy(),
               cancel=False, invalidated=False)
    _set_state(monkeypatch, web._coll_preview_job, **job)
    job = web._coll_preview_job
    _set_state(monkeypatch, web._coll, key="previous")
    if edit == "configuration":
        config = _get(base, "/api/joint_config")
        status, result = _post(base, "/api/joint_config", {
            "scope": "shared", "configuration": config["configuration"],
            "yaml": yaml.safe_dump({**config["shared"], "root_xyz": [0.02, 0, 0]}),
        })
    else:
        section = {"reset": "root_pose", "noop": "collision", "invalid": "unknown"}[edit]
        status, result = _post(base, "/api/reset_overrides", {"section": section})
    assert status == (400 if edit == "invalid" else 200), result
    changed = edit in ("reset", "configuration")
    assert ((pkg / "urdf/fingertip.urdf").read_bytes() != before) == changed
    assert job["parts"] == ({} if changed else parts)
    assert job["running"] and job["cancel"] == job["invalidated"] == changed
    assert web._coll["key"] == (None if changed else "previous")


@pytest.mark.parametrize(("endpoint", "body"), [
    ("cad_motion", {"kind": "solving", "key": "", "value": "rigid"}),
    ("root_cad_frame", {"world_link": "top_servo_frame"}),
    ("frame_links", {"names": ["top_servo_frame"]}),
    ("subassembly_packages", {"name": "removed-1", "package": ""}),
])
def test_fork_rebuild_drops_preview_parts(tmp_path, monkeypatch, endpoint, body):
    from test_expand import _post_json, _server, make_coordinate_frame_graph

    from sw2robot.editor import webserver as web

    config = "base: plate-1\ncoordinate_system_links: off\n"
    if endpoint == "subassembly_packages":
        config += "packages: {removed-1: missing_description}\n"
    with _server(tmp_path, make_coordinate_frame_graph(), config) as (base, path):
        job = dict(web._coll_preview_job, running=False, parts={"base_link": "/pkg/old.glb"})
        _set_state(monkeypatch, web._coll_preview_job, **job)
        job = web._coll_preview_job
        status, result = _post_json(base, "/api/" + endpoint, body)
        assert status == 200, result
        assert path.read_text(encoding="utf-8") != config
        assert job["parts"] == {}


def test_failed_pose_reset_preserves_preview(server, monkeypatch):
    from sw2robot.editor import webserver as web

    base, pkg = server
    assert _post(base, "/api/set_root_pose", {"xyz": [0.01, 0, 0]})[0] == 200
    config = pkg / "fingertip.joints.yaml"
    original = config.read_bytes()
    job = dict(web._coll_preview_job, running=False, parts={"base_link": "/pkg/old.glb"})
    _set_state(monkeypatch, web._coll_preview_job, **job)
    job = web._coll_preview_job

    def fail(*args, **kwargs):
        raise RuntimeError("injected pose rebuild failure")

    from sw2robot.editor.server import commit

    monkeypatch.setattr(commit, "_rebuild_cad", fail)
    status, result = _post(base, "/api/reset_overrides", {"section": "root_pose"})
    assert status == 500 and "injected pose rebuild failure" in result["error"]
    assert config.read_bytes() == original
    assert job["parts"] == {"base_link": "/pkg/old.glb"}


def test_enabling_embedded_frames_discards_previous_preview(tmp_path, monkeypatch):
    from test_expand import _server
    from test_sw2urdf_config import _payload_graph, _payload_xml_full

    from sw2robot.editor import webserver as web
    from sw2robot.exporter.export import build

    graph = _payload_graph(_payload_xml_full())
    graph.robot_name = "t"
    # Keep the link name fixed across modes, but move the embedded joint
    # frame along its axis so the old GLB would sit 30 mm off the part.
    graph.components[1].link_name = "hip_link"
    graph.components[1].mesh_file = "meshes/hip.stl"
    graph.coordinate_systems[1].document_from_frame[3] = 0.03
    with _server(tmp_path, graph, "sw2urdf_config: off\n") as (base, config):
        pkg = config.parent
        (pkg / "meshes").mkdir()
        trimesh.creation.box().export(pkg / "meshes/hip.stl")
        build(str(pkg), config_path=str(config), check_geometry=False)
        urdf = pkg / "urdf/t.urdf"

        def hip_origin():
            return ET.parse(urdf).find("./link[@name='hip_link']/collision/origin").attrib

        before = hip_origin()
        job = dict(web._coll_preview_job, running=False, parts={"hip_link": "/pkg/old.glb"})
        _set_state(monkeypatch, web._coll_preview_job, **job)
        job = web._coll_preview_job
        assert _post(base, "/api/set_sw2urdf_mode", {"mode": "off"})[0] == 200
        assert hip_origin() == before
        assert job["parts"] == {"hip_link": "/pkg/old.glb"}
        status, result = _post(base, "/api/set_sw2urdf_mode", {"mode": "sw2urdf_compat"})
        assert status == 200, result
        assert hip_origin() != before
        assert job["parts"] == {}


def _set_state(monkeypatch, state, **new):
    """Set ``new`` in a job's state and put all of it back after the test: the
    server's modules share the one dict, so it is changed in place."""
    for k, v in dict(state, **new).items():
        monkeypatch.setitem(state, k, v)


@pytest.mark.parametrize("missing", [False, True])
def test_preview_snapshots_the_open_urdf_before_start(server, monkeypatch, missing):
    from types import SimpleNamespace
    from unittest.mock import Mock

    from sw2robot.editor.server import routes_collision as routes

    base, pkg = server
    path = pkg / "urdf/fingertip.urdf"
    text = path.read_text(encoding="utf-8")
    thread = Mock()
    start = Mock(return_value=True)
    monkeypatch.setattr(routes, "threading", SimpleNamespace(Thread=thread))
    monkeypatch.setattr(routes, "_prog_start", start)
    _set_state(monkeypatch, routes._coll_preview_job, running=False)
    url = "/api/collision/preview/init?mode=hull"
    if missing:
        path.unlink()
        with pytest.raises(urllib.error.HTTPError) as exc:
            _get(base, url)
        assert exc.value.code == 400
        assert "cannot read the URDF to preview" in json.load(exc.value)["error"]
        start.assert_not_called()
        thread.assert_not_called()
        return
    assert _get(base, url)["running"]
    path.write_text("<robot name='later'/>", encoding="utf-8")
    thread.return_value.start.assert_called_once()
    assert thread.call_args.kwargs["args"] == (str(pkg), "fingertip", text, "balanced", "hull")


def test_frame_edit_rejects_late_preview_parts(server, monkeypatch):
    """An already running decomposition may finish after the edit."""
    from sw2robot.editor import webserver as web
    from sw2robot.exporter import ros_export

    base, pkg = server

    text = (pkg / "urdf/fingertip.urdf").read_text(encoding="utf-8")

    def generate(*args, progress, should_cancel, urdf_text, **kwargs):
        assert urdf_text == text
        progress(1, 2, BACK, "first.glb")
        assert _post(base, "/api/set_root_pose", {"xyz": [0.01, 0, 0]})[0] == 200
        progress(2, 2, "base_link", "late.glb")

    monkeypatch.setattr(ros_export, "collision_preview_glbs", generate)
    _set_state(monkeypatch, web._coll_preview_job,
               running=True, parts={}, inflight=[])
    web._run_coll_preview_job(str(pkg), "fingertip", text, "balanced")
    status = _get(base, "/api/collision/preview/status")
    assert not status["error"]
    assert not status["parts"]
    assert status["cancelled"]


def test_invalidated_glbs_are_not_used_by_self_collision(server, monkeypatch):
    from types import SimpleNamespace

    from skrobot.models import urdf

    from sw2robot.editor import autoinit
    from sw2robot.editor import webserver as web

    base, pkg = server
    _set_state(monkeypatch, web._coll, key="preview")
    _set_state(monkeypatch, web._coll_preview_job,
               parts={BACK: "/pkg/back.glb"})
    assert _post(base, "/api/set_root_pose", {"xyz": [0.01, 0, 0]})[0] == 200
    requested = []
    monkeypatch.setattr(urdf, "RobotModelFromURDF", lambda **kw: SimpleNamespace(joint_list=[]))
    monkeypatch.setattr(autoinit, "link_meshes", lambda robot: {BACK: object()})
    monkeypatch.setattr(autoinit, "load_collision_parts",
                        lambda path, names: requested.extend(names) or {})
    monkeypatch.setattr(autoinit, "SelfCollision",
                        lambda *a, **kw: SimpleNamespace(baseline=[]))
    web._coll["key"] = "new"
    web._build_collision(str(pkg / "urdf/fingertip.urdf"), "new", str(pkg))
    assert web._coll["ctx"] is not None
    assert not requested
