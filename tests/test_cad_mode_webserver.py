"""Integration tests for the CAD-mode edit endpoints that were migrated off the
full ``build()`` rebuild onto an instant in-place URDF edit (set_limits,
set_mimic) -- the same pattern flip/rename already use.  joints.yaml is still
written (persistence / re-extract / undo); the served URDF reflects the edit
without recomputing inertia.

Drives a real in-process HTTP server against a freshly-built copy of the
committed fingertip example (which HAS a graph.json, so it is a CAD package).
"""

import http.client
import json
import os
import shutil
import sys
import threading
import time
import urllib.request
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
FINGERTIP = REPO_ROOT / "examples" / "fingertip"

REV_JOINT = "fingertip_front_2__fingertip_back_1"
FIXED_JOINT = "fingertip_front_2__screwlock_male_hard_jointbase_v4_1"
TIP_LINK = "fingertip_back_1"
SCREW_LINK = "screwlock_male_hard_jointbase_v4_1"


def _require_fixture():
    if not (FINGERTIP / "graph.json").is_file():
        pytest.skip("missing fingertip fixture")


@pytest.fixture(scope="module")
def _built_cad(tmp_path_factory):
    """Build the fingertip CAD package ONCE (graph.json + meshes + urdf +
    joints.yaml)."""
    _require_fixture()
    from sw2robot.exporter.export import build

    pkg = tmp_path_factory.mktemp("cad")
    (pkg / "meshes").mkdir()
    shutil.copy2(FINGERTIP / "graph.json", pkg / "graph.json")
    for f in (FINGERTIP / "meshes").iterdir():
        if f.is_file():
            shutil.copy2(f, pkg / "meshes" / f.name)
    build(str(pkg))
    return pkg


@pytest.fixture
def server(_built_cad, tmp_path):
    from sw2robot.editor import webserver

    pkg = tmp_path / "pkg"
    shutil.copytree(_built_cad, pkg)
    httpd, port = webserver._bind_free_port(webserver._Handler, _free_port())
    httpd.daemon_threads = True
    threading.Thread(target=httpd.serve_forever,
                     kwargs={"poll_interval": 0.01}, daemon=True).start()
    base = f"http://127.0.0.1:{port}"
    try:
        r = _get_json(base, f"/api/open?path={pkg}")
        assert r.get("mode") == "cad"             # CAD package (has graph.json)
        yield base, pkg
    finally:
        httpd.shutdown()
        httpd.server_close()
        webserver._um["state"] = None


def _free_port():
    import socket
    s = socket.socket()
    s.bind(("", 0))
    p = s.getsockname()[1]
    s.close()
    return p


@pytest.mark.skipif(sys.platform != "win32", reason="Windows file sharing semantics")
def test_cad_motion_save_retries_windows_reader(server, monkeypatch):
    base, pkg = server
    config = next(pkg.glob("*.joints.yaml"))
    replace = os.replace
    collisions = 0
    block_next_replace = False

    def replace_with_reader(source, target):
        nonlocal collisions, block_next_replace
        if Path(target) == config and block_next_replace:
            block_next_replace = False
            # A normal Python reader on Windows does not share delete access.
            with config.open("rb"):
                try:
                    return replace(source, target)
                except PermissionError:
                    collisions += 1
                    raise
        return replace(source, target)

    monkeypatch.setattr(os, "replace", replace_with_reader)
    attempts = 30
    failures = []
    value = "rigid"
    for _ in range(attempts):
        block_next_replace = True
        try:
            status, row = _post(base, "/api/cad_motion",
                                {"kind": "solving", "key": "", "value": value})
            if status != 200 or row.get("effective") != value:
                failures.append((status, row))
            else:
                value = "flexible" if value == "rigid" else "rigid"
        except (http.client.RemoteDisconnected, json.JSONDecodeError) as error:
            failures.append(type(error).__name__)

    leftovers = list(pkg.glob(f"{config.name}.*.tmp"))
    print(f"Windows sharing collisions: {collisions}/{attempts}; "
          f"failed saves: {len(failures)}/{attempts}; temp files: {len(leftovers)}")
    assert collisions == attempts
    assert not failures
    assert not leftovers
    assert _get_json(base, "/api/cad_motion")["top_level"]["effective"] == "flexible"


def test_cad_motion_save_reports_persistent_permission_error(server, monkeypatch):
    base, pkg = server
    config = next(pkg.glob("*.joints.yaml"))
    original = config.read_bytes()
    replace = os.replace
    attempts = 0

    def replace_denied(source, target):
        nonlocal attempts
        if Path(target) == config:
            attempts += 1
            raise PermissionError("config is busy")
        return replace(source, target)

    monkeypatch.setattr(os, "replace", replace_denied)
    status, body = _post(base, "/api/cad_motion",
                         {"kind": "solving", "key": "", "value": "rigid"})
    assert status == 500
    assert "config is busy" in body["error"]
    assert attempts == 5
    assert config.read_bytes() == original
    assert not list(pkg.glob(f"{config.name}.*.tmp"))


def _get(base, path):
    with urllib.request.urlopen(base + path) as r:
        return r.read().decode("utf-8")


def _get_json(base, path):
    return json.loads(_get(base, path))


def _post(base, path, body):
    req = urllib.request.Request(
        base + path, data=json.dumps(body).encode(),
        headers={"Content-Type": "application/json"}, method="POST")
    try:
        with urllib.request.urlopen(req) as r:
            return r.status, json.loads(r.read().decode("utf-8"))
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read().decode("utf-8"))


def _served_urdf(base):
    return ET.fromstring(_get(base, _get_json(base, "/api/info")["urdf"]))


@pytest.mark.parametrize("bad", ["snapshots: [", "active: A\nsnapshots: {A: a, a: b}"])
def test_offline_abnormal_index_keeps_model_available(server, bad):
    base, pkg = server
    assert not _get_json(base, "/api/info").get("configuration_warning")
    (pkg / "configurations.yaml").write_text(bad, encoding="utf-8")
    info = _get_json(base, "/api/info")
    assert info["offline_configurations"] == []
    assert "configurations.yaml" in info["configuration_warning"]
    assert _served_urdf(base).tag == "robot"
    status, result = _post(base, "/api/configuration", {"configuration": "A"})
    assert status >= 400 and result["error"] in info["configuration_warning"]


@pytest.mark.parametrize("broken, cause", [(None, "graph.json"), (b"{", "Expecting"),
                                            (b"{}", "mismatched"),
                                            ('{"configuration":"三輪"}'.encode(), "robot_name")])
def test_offline_switch_error_and_recovery(server, broken, cause):
    from sw2robot.exporter import snapshots

    base, pkg = server
    graph = json.loads((pkg / "graph.json").read_bytes())
    for component in graph["components"]:
        if component.get("mesh_file"):
            component["mesh_file"] = component["mesh_file"].replace("\\", "/")
    paths = {"Default": f"{snapshots.STORE}/0", "三輪": f"{snapshots.STORE}/1"}
    for name, rel in paths.items():
        shutil.copytree(pkg / "meshes", pkg / rel / "meshes")
        (pkg / rel / "graph.json").write_text(json.dumps(dict(
            graph, configuration=name, configurations=list(paths))), encoding="utf-8")
    index = {"active": "Default", "snapshots": paths}
    snapshots.write(pkg, index)
    snapshots.activate(pkg, index)
    target = pkg / paths["三輪"] / "graph.json"
    original = target.read_bytes()
    target.unlink()
    if broken is not None:
        target.write_bytes(broken)
    assert _post(base, "/api/configuration", {"configuration": "default"})[0] == 400
    status, result = _post(base, "/api/configuration", {"configuration": "三輪"})
    assert status == 500 and cause in result["error"]
    assert "三輪" in result["error"] and "graph.json" in result["error"]
    assert snapshots.read(pkg) == index
    assert _get_json(base, "/api/info")["configuration"] == "Default"
    target.write_bytes(original)
    status, result = _post(base, "/api/configuration", {"configuration": "三輪"})
    assert status == 200 and result["configuration"] == "三輪"


def _joint(root, name):
    return next(j for j in root.findall("joint") if j.get("name") == name)


def _joints_yaml(pkg):
    return (pkg / "fingertip.joints.yaml").read_text(encoding="utf-8")


def _link(root, name):
    return next(l for l in root.findall("link") if l.get("name") == name)


def test_bulk_material_one_history_entry_and_exact_undo_redo(server):
    import yaml

    base, pkg = server
    path = pkg / "fingertip.joints.yaml"
    links = [TIP_LINK, SCREW_LINK]
    # Include a pre-existing mass override that changing density must undo.
    assert _post(base, "/api/set_masses", {"link": TIP_LINK, "mass": 0.42})[0] == 200
    before = path.read_bytes()
    depth = len(_get_json(base, "/api/history")["undo"])
    code, result = _post(base, "/api/set_material", {"links": links, "density": 1850})
    assert code == 200, result
    assert set(result["links"]) == set(links)
    after = path.read_bytes()
    densities = yaml.safe_load(after)["densities"]
    assert all(densities[link] == 1850 for link in links)
    assert len(_get_json(base, "/api/history")["undo"]) == depth + 1
    assert _post(base, "/api/undo", {})[0] == 200
    assert path.read_bytes() == before
    assert _post(base, "/api/redo", {})[0] == 200
    assert path.read_bytes() == after


@pytest.mark.parametrize("links", [[], "abc", [None], [""], {"a": 1}, [TIP_LINK, None]])
def test_bulk_material_bad_links_write_nothing(server, links):
    base, pkg = server
    path = pkg / "fingertip.joints.yaml"
    before = path.read_bytes()
    history = _get_json(base, "/api/history")
    assert _post(base, "/api/set_material", {"links": links, "density": 1850})[0] == 400
    assert path.read_bytes() == before
    assert _get_json(base, "/api/history") == history


def test_bulk_material_active_configuration_blocks_whole_batch(server):
    base, pkg = server
    graph_path = pkg / "graph.json"
    graph = json.loads(graph_path.read_text(encoding="utf-8"))
    graph["configuration"] = "A"
    graph_path.write_text(json.dumps(graph), encoding="utf-8")
    path = pkg / "fingertip.joints.yaml"
    with path.open("a", encoding="utf-8") as stream:
        stream.write(f"\nconfigurations:\n  A:\n    densities:\n      {TIP_LINK}: 900\n")
    before = path.read_bytes()
    history = _get_json(base, "/api/history")
    body = {"links": [SCREW_LINK, TIP_LINK], "density": 1850}
    assert _post(base, "/api/set_material", body)[0] == 409
    assert path.read_bytes() == before
    assert _get_json(base, "/api/history") == history
    assert _post(base, "/api/set_material", {"links": [SCREW_LINK], "density": 1850})[0] == 200


def test_redetect_couplings_respects_export_fastener_rule(tmp_path):
    from test_loop_mimic import _parallelogram

    from sw2robot.editor import webserver
    from sw2robot.exporter.jointcfg import write_template
    from sw2robot.exporter.model import build_model
    from sw2robot.exporter.urdf_writer import write_urdf

    graph = _parallelogram()
    graph.save(str(tmp_path / "graph.json"))
    config = {"fastener": ["inlink"]}
    assert sum(bool(j.mimic) for j in build_model(graph).joints) == 2
    exported = build_model(graph, config=config)
    assert all(j.mimic is None for j in exported.joints)
    (tmp_path / "urdf").mkdir()
    write_urdf(exported, str(tmp_path / "urdf" / "t.urdf"))
    path = tmp_path / "t.joints.yaml"
    write_template(exported, str(path))
    with path.open("a", encoding="utf-8") as stream:
        stream.write("\nfastener: [inlink]\n")
    before = path.read_bytes()

    httpd, port = webserver._bind_free_port(webserver._Handler, _free_port())
    httpd.daemon_threads = True
    threading.Thread(target=httpd.serve_forever,
                     kwargs={"poll_interval": 0.01}, daemon=True).start()
    try:
        base = f"http://127.0.0.1:{port}"
        assert _get_json(base, f"/api/open?path={tmp_path}")["mode"] == "cad"
        code, result = _post(base, "/api/redetect_couplings", {})
        assert code == 200, result
        assert result == {"detected": 0, "applied": [], "missed": []}
        assert path.read_bytes() == before
    finally:
        httpd.shutdown()
        httpd.server_close()
        webserver._um["state"] = None


def _add_free_concentric_hinge(pkg, *, ros2=False):
    import yaml
    from test_classify_geo import O, Z, coinc_planes, conc, dup
    from test_expand import _edge

    from sw2robot.exporter.export import build
    from sw2robot.exporter.state import GraphState

    # Give the fingertip hinge a synthetic concentric mate in the disposable
    # package so the HTTP round trip also exercises actual motion inference.
    graph_path = pkg / "graph.json"
    graph = GraphState.load(str(graph_path))
    for index, edge in enumerate(graph.edges):
        if {edge.a, edge.b} == {"fingertip_back-1", "fingertip_front-2"}:
            graph.edges[index] = _edge(edge.a, edge.b, dup(conc(O, Z), coinc_planes(O, Z)))
            break
    graph.save(str(graph_path))
    cfg_path = pkg / "fingertip.joints.yaml"
    cfg = yaml.safe_load(_joints_yaml(pkg))
    del cfg["joints"]
    cfg_path.write_text(yaml.safe_dump(cfg), encoding="utf-8", newline="\n")
    build(str(pkg), config_path=str(cfg_path), ros_pkg=ros2, ros_version=2,
          visual_format="obj", collision_format="glb", package_revision=True)


@pytest.mark.parametrize("surface", ["api", "build"])
def test_stale_cad_motion_overrides(server, capsys, surface):
    import yaml

    from sw2robot.exporter.export import build

    base, pkg = server
    path = pkg / "fingertip.joints.yaml"
    config = yaml.safe_load(_joints_yaml(pkg))
    missing_instance = "removed-subassembly-1"
    missing_mate = '["","fingertip_back-1","fingertip_front-2",99]'
    existing_mate = _get_json(base, "/api/cad_motion")["lock_rotation"][0]["key"]
    config["solving"] = {"": "flexible", missing_instance: "rigid"}
    config["lock_rotation"] = {missing_mate: False, existing_mate: False}
    path.write_text(yaml.safe_dump(config), encoding="utf-8")

    if surface == "api":
        rows = _get_json(base, "/api/cad_motion")
        assert rows["top_level"]["source"] == "override"
        assert any(row["key"] == existing_mate and row["source"] == "override"
                   for row in rows["lock_rotation"])
        assert rows.get("stale_overrides") == {
            "solving": {missing_instance: "rigid"},
            "lock_rotation": {missing_mate: False},
        }
    else:
        build(str(pkg), config_path=str(path))
        output = capsys.readouterr().out
        warnings = [line for line in output.splitlines() if "stale CAD motion override" in line]
        assert len(warnings) == 2
        assert any("solving" in line and missing_instance in line for line in warnings)
        assert any("lock_rotation" in line and missing_mate in line for line in warnings)
    assert yaml.safe_load(path.read_text(encoding="utf-8")) == config


@pytest.mark.parametrize("ros2", [False, True])
def test_cad_motion_override_api(server, ros2):
    import yaml

    base, pkg = server
    path = "/api/cad_motion"
    _add_free_concentric_hinge(pkg, ros2=ros2)
    ros_urdf = pkg.parent / "fingertip_description/urdf/fingertip_description.urdf"
    if ros2:
        assert _joint(ET.parse(ros_urdf).getroot(), REV_JOINT).get("type") == "revolute"
    urdf = _get_json(base, "/api/info")["urdf"]
    before = _get(base, urdf)
    assert _joint(ET.fromstring(before), REV_JOINT).get("type") == "revolute"
    rows = _get_json(base, path)["lock_rotation"]
    row = next(r for r in rows if {r["a"], r["b"]} ==
               {"fingertip_back-1", "fingertip_front-2"})
    key = row["key"]
    assert row["source"] == "cad"
    edit = {"kind": "lock_rotation", "key": key}
    assert _post(base, path, {**edit, "value": "true"})[0] == 400
    assert _post(base, path, {**edit, "key": "invalid", "value": True})[0] == 400
    assert _post(base, path, {**edit, "value": True})[0] == 200
    saved = yaml.safe_load(_joints_yaml(pkg))
    assert saved["lock_rotation"][key] is True
    row = next(r for r in _get_json(base, path)["lock_rotation"] if r["key"] == key)
    assert row["source"] == "override" and row["effective"] is True
    assert _joint(_served_urdf(base), REV_JOINT).get("type") == "fixed"
    if ros2:
        assert _joint(ET.parse(ros_urdf).getroot(), REV_JOINT).get("type") == "fixed"
        status_path = "/api/ros2_package"
        current = {"enabled": True, "up_to_date": True}
        assert _get_json(base, "/api/info")["ros2_package"] == current
        packaged = ET.parse(ros_urdf).getroot()
        for tag, suffix in (("visual", ".obj"), ("collision", ".glb")):
            meshes = [m.get("filename") for m in packaged.findall(f".//{tag}/geometry/mesh")]
            assert meshes and all(path.endswith(suffix) for path in meshes)
        mesh = ros_urdf.parents[1] / meshes[0].removeprefix("package://fingertip_description/")
        revision = pkg / "sw2robot_revision.json"
        assert revision.is_file()
        expected = ros_urdf.read_bytes()
        mesh.unlink()
        assert _get_json(base, status_path) == {"enabled": True, "up_to_date": False}
        ros_urdf.unlink()
        revision.unlink()
        assert _post(base, status_path, {}) == (200, current)
        assert ros_urdf.read_bytes() == expected
        assert revision.is_file() and mesh.is_file()
    else:
        assert _get_json(base, "/api/info")["ros2_package"]["enabled"] is False
        assert _post(base, "/api/ros2_package", {})[0] == 409
    assert _post(base, path, {**edit, "value": None})[0] == 200
    assert "lock_rotation" not in yaml.safe_load(_joints_yaml(pkg))
    assert _get(base, urdf) == before


@pytest.mark.parametrize("block_restore", [False, True])
def test_cad_motion_failed_rebuild_restores_joint_config(server, monkeypatch, block_restore):
    from sw2robot.exporter import export

    base, pkg = server
    path = "/api/cad_motion"
    cfg_path = pkg / "fingertip.joints.yaml"
    build = export.build
    build(str(pkg), config_path=str(cfg_path))
    urdf = _get_json(base, "/api/info")["urdf"]
    before_urdf = _get(base, urdf)
    before_config = cfg_path.read_bytes()
    before_history = _get_json(base, "/api/history")
    row = _get_json(base, path)["lock_rotation"][0]
    attempts = []
    replace = os.replace

    def replace_denied(source, target):
        if Path(target) == cfg_path:
            raise PermissionError("config is busy")
        return replace(source, target)

    def fail_once(*args, **kwargs):
        attempts.append(cfg_path.read_bytes())
        if len(attempts) == 1:
            if block_restore:
                monkeypatch.setattr(os, "replace", replace_denied)
            raise RuntimeError("test rebuild error")
        return build(*args, **kwargs)

    monkeypatch.setattr(export, "build", fail_once)
    code, result = _post(base, path, {
        "kind": "lock_rotation", "key": row["key"], "value": True,
    })
    assert "test rebuild error" in result["error"]
    if block_restore:
        assert code == 500 and "Could not restore the previous settings" in result["error"]
        assert len(attempts) == 1 and cfg_path.read_bytes() == attempts[0] != before_config
        assert not list(pkg.glob(f"{cfg_path.name}.*.tmp"))
    else:
        assert code == 400
        assert len(attempts) == 2 and attempts[0] != attempts[1] == before_config
        assert cfg_path.read_bytes() == before_config
    assert _get(base, urdf) == before_urdf
    assert _get_json(base, "/api/history") == before_history


# --------------------------------------------------------------- set_mass_only
def test_set_mass_only_drops_geometry_in_working_urdf(server):
    """Toggling mass-only on a fixed child strips its visual/collision from the
    served URDF straight away (weight kept), and clears it back on toggle-off."""
    base, _pkg = server
    assert _link(_served_urdf(base), SCREW_LINK).find("visual") is not None

    code, r = _post(base, "/api/set_mass_only", {"link": SCREW_LINK, "on": True})
    assert code == 200 and r["applied"] is True
    scr = _link(_served_urdf(base), SCREW_LINK)
    assert scr.find("visual") is None and scr.find("collision") is None
    assert scr.find("inertial") is not None            # weight kept
    # /api/components reports it mass-only + parent_joint fixed (drives the UI)
    comp = _get_json(base, "/api/components")
    assert SCREW_LINK in comp["mass_only"]
    assert comp["links"][SCREW_LINK]["parent_joint"] == "fixed"

    code, r = _post(base, "/api/set_mass_only", {"link": SCREW_LINK, "on": False})
    assert code == 200 and r["applied"] is False
    assert _link(_served_urdf(base), SCREW_LINK).find("visual") is not None


# -------------------------------------------------------------- set_frame_only
def test_set_frame_only_exports_a_bare_frame_and_toggles_back(server):
    """The per-link geometry checkbox: OFF exports the link as a bare frame --
    no visual, no collision, no inertial -- while keeping it (and its joint) in
    the tree.  ON restores all three."""
    base, pkg = server
    before = _link(_served_urdf(base), TIP_LINK)
    assert before.find("visual") is not None
    assert before.find("inertial") is not None

    code, r = _post(base, "/api/set_frame_only", {"link": TIP_LINK, "on": True})
    assert code == 200 and r["on"] is True
    root = _served_urdf(base)
    tip = _link(root, TIP_LINK)
    assert tip.find("visual") is None and tip.find("collision") is None
    assert tip.find("inertial") is None          # unlike mass-only
    # the link and its joint stay in the tree (it still carries the axis)
    assert _joint(root, REV_JOINT).find("child").get("link") == TIP_LINK
    # parse, don't grep: the generated joints.yaml DOCUMENTS `frame_only:` in a
    # comment, so a substring check would pass without any list being written
    import yaml as _yaml
    assert _yaml.safe_load(_joints_yaml(pkg))["frame_only"] == [TIP_LINK]
    # /api/components reports it, which is what re-checks the box in the UI
    assert _get_json(base, "/api/components")["links"][TIP_LINK]["frame_only"]

    code, r = _post(base, "/api/set_frame_only", {"link": TIP_LINK, "on": False})
    assert code == 200 and r["on"] is False
    after = _link(_served_urdf(base), TIP_LINK)
    assert after.find("visual") is not None and after.find("inertial") is not None
    assert not (_yaml.safe_load(_joints_yaml(pkg)).get("frame_only") or [])
    assert not _get_json(base, "/api/components")["links"][TIP_LINK]["frame_only"]


# --------------------------------------------------------------- set_limits
def _build_ros2(pkg):
    from sw2robot.exporter.export import build

    build(str(pkg), config_path=str(pkg / "fingertip.joints.yaml"),
          ros_pkg=True, ros_version=2)
    return pkg.parent / "fingertip_description/urdf/fingertip_description.urdf"


def test_ros2_refresh_preserves_description_only_options(server):
    from sw2robot.exporter.export import build

    base, pkg = server
    ros_urdf = _build_ros2(pkg)
    meshes = ros_urdf.parents[1] / "meshes"
    missing = next(meshes.glob("*.dae"))
    missing.unlink()
    remaining = {path: (path.stat().st_mtime_ns, path.read_bytes())
                 for path in meshes.iterdir() if path.is_file()}
    build(str(pkg), config_path=str(pkg / "fingertip.joints.yaml"), ros_version=2,
          description_only=True, allow_incomplete_meshes=True)
    assert _post(base, "/api/set_masses", {"link": TIP_LINK, "mass": 0.42})[0] == 200
    assert float(_link(ET.parse(ros_urdf).getroot(), TIP_LINK).find("inertial/mass")
                 .get("value")) == 0.42
    assert not missing.exists()
    assert remaining == {path: (path.stat().st_mtime_ns, path.read_bytes())
                         for path in meshes.iterdir() if path.is_file()}
    assert _get_json(base, "/api/ros2_package")["up_to_date"]


@pytest.mark.parametrize(("route", "edit"), [
    ("set_masses", {"mass": 0.42}),
    ("set_material", {"density": 5000}),
    ("set_inertial", {"mass": 0.42, "com": [0.01, 0.02, 0.03]}),
])
def test_cad_inertial_edits_refresh_ros2_package(server, route, edit):
    base, pkg = server
    ros_urdf = _build_ros2(pkg)

    def mass(root):
        return float(_link(root, TIP_LINK).find("inertial/mass").get("value"))

    original = mass(ET.parse(ros_urdf).getroot())
    assert _post(base, f"/api/{route}", {"link": TIP_LINK, **edit})[0] == 200
    working = mass(_served_urdf(base))
    assert working != pytest.approx(original)
    assert mass(ET.parse(ros_urdf).getroot()) == pytest.approx(working)
    assert _get_json(base, "/api/ros2_package")["up_to_date"]


def test_cad_inertial_edit_survives_failed_ros2_refresh(server, monkeypatch):
    from sw2robot.exporter import ros2_package_state

    base, pkg = server
    ros_urdf = _build_ros2(pkg)
    previous_export = ros_urdf.read_bytes()
    calls = []

    def fail_write(*args, **kwargs):
        calls.append(1)
        raise OSError("simulated unwritable ROS output")

    monkeypatch.setattr(ros2_package_state, "write_ros_description_package", fail_write)
    assert _post(base, "/api/set_inertial", {"link": TIP_LINK, "mass": 0.42})[0] == 200
    assert calls == [1]
    assert float(_link(_served_urdf(base), TIP_LINK).find("inertial/mass").get("value")) == 0.42
    assert ros_urdf.read_bytes() == previous_export
    assert not _get_json(base, "/api/ros2_package")["up_to_date"]


def test_ros2_refresh_keeps_combined_meshes_and_tracks_their_files(server, monkeypatch):
    import sys

    from sw2robot.exporter.build import main

    base, pkg = server
    args = ["build", str(pkg), "--config", str(pkg / "fingertip.joints.yaml"),
            "--ros2", "--merge-fixed", "--visual-format", "obj"]
    monkeypatch.setattr(sys, "argv", [*args, "--combine-link-meshes"])
    main()
    package = pkg.parent / "fingertip_description"
    urdf = package / "urdf/fingertip_description.urdf"

    def mesh_paths():
        return {pkg.parent / mesh.get("filename").removeprefix("package://")
                for mesh in ET.parse(urdf).findall(".//geometry/mesh")}

    combined = mesh_paths()
    assert combined and all(path.is_file() for path in combined)
    assert all(len(link.findall("visual")) <= 1 for link in ET.parse(urdf).findall("link"))

    # A real editor rebuild must use the same ROS 2 options as the initial CLI export.
    assert _post(base, "/api/set_masses", {"link": TIP_LINK, "mass": 0.42})[0] == 200
    assert float(_link(ET.parse(urdf).getroot(), TIP_LINK).find("inertial/mass")
                 .get("value")) == 0.42
    assert all(len(link.findall("visual")) <= 1 for link in ET.parse(urdf).findall("link"))
    assert mesh_paths() == combined
    assert _get_json(base, "/api/ros2_package")["up_to_date"]

    # Combined mesh and material files are part of the generated inventory.
    visual = next(path for path in sorted(combined) if path.suffix == ".obj")
    material = visual.with_suffix(".mtl")
    assert material.is_file()
    material.unlink()
    assert not _get_json(base, "/api/ros2_package")["up_to_date"]
    assert _post(base, "/api/ros2_package", {}) == (
        200, {"enabled": True, "up_to_date": True})
    assert material.is_file()
    assert mesh_paths() == combined

    monkeypatch.setattr(sys, "argv", [*args[:-1], "dae"])
    main()
    assert any(len(link.findall("visual")) > 1 for link in ET.parse(urdf).findall("link"))
    obsolete = combined - mesh_paths()
    assert obsolete and all(not path.exists() for path in obsolete)
    assert not material.exists()


@pytest.mark.parametrize(("route", "body"), [
    ("set_limits", {"limits": [{"child": TIP_LINK, "lower": -0.1, "upper": 0.2}]}),
    ("set_physics", {"physics": [{"child": TIP_LINK, "effort": 12}]}),
    ("set_axis", {"joints": [REV_JOINT]}),
    ("set_mimic", {"changes": [{"child": TIP_LINK, "master": FIXED_JOINT}]}),
    ("rename", {"kind": "joint", "old": REV_JOINT, "new": "renamed_hinge"}),
    ("set_color", {"link": TIP_LINK, "color": "#ff00ff"}),
])
def test_live_cad_edits_refresh_ros2_package(server, route, body):
    base, pkg = server
    if route == "set_mimic":
        assert _post(base, "/api/set_types",
                     {"changes": [{"child": SCREW_LINK, "type": "revolute"}]})[0] == 200
    ros_urdf = _build_ros2(pkg)
    before = ros_urdf.stat().st_mtime_ns
    assert _post(base, f"/api/{route}", body)[0] == 200
    if route == "set_limits":
        assert float(_joint(ET.parse(ros_urdf).getroot(), REV_JOINT).find("limit")
                     .get("lower")) == -0.1
    assert ros_urdf.stat().st_mtime_ns != before
    assert _get_json(base, "/api/ros2_package")["up_to_date"]


def test_reextract_refreshes_ros2_package(server, monkeypatch):
    from sw2robot.editor.core import extract_and_import
    from sw2robot.exporter import export

    base, pkg = server
    ros_urdf = _build_ros2(pkg)
    before = ros_urdf.stat().st_mtime_ns
    monkeypatch.setattr(export, "extract", lambda *args, **kwargs: str(pkg))
    extract_and_import("fingertip.SLDASM")
    assert ros_urdf.stat().st_mtime_ns != before
    assert _get_json(base, "/api/ros2_package")["up_to_date"]


def test_ros2_status_detects_source_mesh_changes(server):
    base, pkg = server
    _build_ros2(pkg)
    assert _get_json(base, "/api/ros2_package")["up_to_date"]
    mesh = next((pkg / "meshes").glob("*.3dxml"))
    with mesh.open("ab") as stream:
        stream.write(b"changed")
    assert not _get_json(base, "/api/ros2_package")["up_to_date"]


@pytest.mark.parametrize("flag", ["joint_reviewed", "mass_reviewed"])
def test_ros2_package_stays_current_after_review_flags(server, flag):
    import yaml

    base, pkg = server
    ros_urdf = _build_ros2(pkg)
    original_mtime = ros_urdf.stat().st_mtime_ns
    current = {"enabled": True, "up_to_date": True}
    assert _get_json(base, "/api/ros2_package") == current
    for reviewed in (True, False):
        code, payload = _post(base, f"/api/set_{flag}",
                              {"link": TIP_LINK, "reviewed": reviewed})
        assert code == 200 and payload["reviewed"] is reviewed
        key = REV_JOINT if flag == "joint_reviewed" else TIP_LINK
        assert (key in yaml.safe_load(_joints_yaml(pkg)).get(flag, [])) is reviewed
        assert ros_urdf.stat().st_mtime_ns == original_mtime
        assert _get_json(base, "/api/ros2_package") == current

    # An export setting still invalidates the snapshot even though the working
    # URDF and package have not been rebuilt.
    config = yaml.safe_load(_joints_yaml(pkg))
    config["colors"] = {TIP_LINK: "#112233"}
    (pkg / "fingertip.joints.yaml").write_text(
        yaml.safe_dump(config, sort_keys=False), encoding="utf-8")
    assert not _get_json(base, "/api/ros2_package")["up_to_date"]


def test_live_cad_edit_during_extract_is_rejected(server, monkeypatch):
    from sw2robot.editor import webserver

    base, pkg = server
    config = _joints_yaml(pkg)
    monkeypatch.setitem(webserver._job, "running", True)
    code, _ = _post(base, "/api/set_limits",
                    {"limits": [{"child": TIP_LINK, "lower": -0.1, "upper": 0.2}]})
    assert code == 409
    assert _joints_yaml(pkg) == config


def test_set_limits_reflected_without_rebuild(server):
    # Round-trip YAML numbers replace fixed-width decimals in fork edits.
    import yaml

    base, pkg = server
    # capture the link inertia before, to confirm the edit did NOT recompute it
    tip_inertia = next(l.find("inertial/inertia").attrib
                       for l in _served_urdf(base).findall("link")
                       if l.get("name") == TIP_LINK)

    code, r = _post(base, "/api/set_limits",
                    {"limits": [{"child": TIP_LINK, "lower": -0.3,
                                 "upper": 0.7, "continuous": False}]})
    assert code == 200 and r["applied"] == [TIP_LINK]

    lim = _joint(_served_urdf(base), REV_JOINT).find("limit")
    assert float(lim.get("lower")) == -0.3 and float(lim.get("upper")) == 0.7
    # inertia untouched -> the slow build() rebuild was skipped
    after_inertia = next(l.find("inertial/inertia").attrib
                         for l in _served_urdf(base).findall("link")
                         if l.get("name") == TIP_LINK)
    assert after_inertia == tip_inertia
    # joints.yaml persisted the limit (survives re-extract / undo)
    rows = yaml.safe_load(_joints_yaml(pkg))["joints"]
    row = next(row for row in rows if row["child"] == TIP_LINK)
    assert (row["lower"], row["upper"]) == (-0.3, 0.7)


def test_set_limits_then_undo(server):
    """Undo still works across the new instant edit: it restores joints.yaml and
    rebuilds, so the original limit comes back in the served URDF."""
    base, _pkg = server
    orig_lo = _joint(_served_urdf(base), REV_JOINT).find("limit").get("lower")

    _post(base, "/api/set_limits",
          {"limits": [{"child": TIP_LINK, "lower": -0.3, "upper": 0.7,
                       "continuous": False}]})
    assert float(_joint(_served_urdf(base), REV_JOINT)
                 .find("limit").get("lower")) == -0.3

    code, r = _post(base, "/api/undo", {})
    assert code == 200 and r.get("done") == "undo"
    assert _joint(_served_urdf(base), REV_JOINT).find("limit").get("lower") == orig_lo


# --------------------------------------------------------------- set_mimic
def test_mass_only_keeps_stripped_link_in_working_urdf(server):
    """CAD mode: marking a fixed child mass-only writes type: fixed + the
    mass_only: list and rebuilds.  The working URDF KEEPS the link (so it stays
    selectable in the tree) but with its geometry stripped; the export folds it."""
    base, pkg = server
    code, _ = _post(base, "/api/set_types",
                    {"changes": [{"child": SCREW_LINK, "type": "mass_only"}]})
    assert code == 200
    # reported to the front-end + persisted in joints.yaml
    assert SCREW_LINK in _get_json(base, "/api/components")["mass_only"]
    assert "mass_only:" in _joints_yaml(pkg)
    # working URDF: link present (selectable) but geometry dropped
    screw = next((l for l in _served_urdf(base).findall("link")
                  if l.get("name") == SCREW_LINK), None)
    assert screw is not None
    assert screw.find("visual") is None and screw.find("collision") is None
    # switching back to a real type restores the geometry and clears the flag
    code, _ = _post(base, "/api/set_types",
                    {"changes": [{"child": SCREW_LINK, "type": "fixed"}]})
    assert code == 200
    assert SCREW_LINK not in _get_json(base, "/api/components")["mass_only"]
    screw = next(l for l in _served_urdf(base).findall("link")
                 if l.get("name") == SCREW_LINK)
    assert screw.find("visual") is not None


def test_mass_only_folds_in_merged_view_matching_export(server):
    """CAD mode: the plain editor view keeps the mass-only link (selectable), but
    the "merge fixed" preview (?merged=1) folds it into its fixed parent -- so the
    preview matches what the ROS export produces instead of leaving a stray
    geometry-less link behind."""
    base, pkg = server
    code, _ = _post(base, "/api/set_types",
                    {"changes": [{"child": SCREW_LINK, "type": "mass_only"}]})
    assert code == 200
    # plain view: link + its fixed joint kept (so the joint row stays)
    plain = _served_urdf(base)
    assert SCREW_LINK in {l.get("name") for l in plain.findall("link")}
    assert FIXED_JOINT in {j.get("name") for j in plain.findall("joint")}
    # merged view: the mass-only link folds away (weight lumped into the parent)
    merged = ET.fromstring(_get(base, _get_json(base, "/api/info")["urdf"]
                                + "?merged=1"))
    assert SCREW_LINK not in {l.get("name") for l in merged.findall("link")}
    assert FIXED_JOINT not in {j.get("name") for j in merged.findall("joint")}


def test_variant_preview_urdf_is_rendered_in_memory(server):
    base, pkg = server
    before = sorted(p.name for p in (pkg / "urdf").iterdir())

    r = _get_json(base, "/api/collapsed_preview_urdf")
    assert r["ok"] is True and r["variant"] == "collapsed"
    assert r["urdf"].endswith(".collapsed.variant-preview.urdf")
    # served from memory: nothing is written beside the package's URDF
    assert sorted(p.name for p in (pkg / "urdf").iterdir()) == before

    preview = ET.fromstring(_get(base, r["urdf"]))
    normal = _served_urdf(base)
    assert preview.get("name") == "fingertip_collapsed"
    # the fingertip has no sub-assemblies: its variant is the same robot
    assert {l.get("name") for l in preview.findall("link")} == {
        l.get("name") for l in normal.findall("link")}
    assert {j.get("name") for j in preview.findall("joint")} == {
        j.get("name") for j in normal.findall("joint")}


def test_variant_preview_urdf_rejects_invalid_joints_yaml(server):
    base, pkg = server
    (pkg / "fingertip.joints.yaml").write_text(
        "joints: [unterminated\n", encoding="utf-8")

    with pytest.raises(urllib.error.HTTPError) as caught:
        urllib.request.urlopen(base + "/api/collapsed_preview_urdf")

    assert caught.value.code == 400
    payload = json.loads(caught.value.read().decode("utf-8"))
    assert "invalid joints.yaml" in payload["error"]


def test_components_offer_unlink_for_an_existing_mimic_ring(server):
    import yaml

    base, pkg = server
    code, result = _post(base, "/api/set_types",
                         {"changes": [{"child": SCREW_LINK, "type": "revolute"}]})
    assert code == 200, result
    path = next(pkg.glob("*.joints.yaml"))
    cfg = yaml.safe_load(path.read_text(encoding="utf-8"))
    masters = {TIP_LINK: FIXED_JOINT, SCREW_LINK: REV_JOINT}
    for row in cfg["joints"]:
        if row["child"] in masters:
            row["mimic"] = {"joint": masters[row["child"]]}
    path.write_text(yaml.safe_dump(cfg, sort_keys=False), encoding="utf-8")
    rings = json.loads(_get(base, "/api/components"))["mimic_rings"]
    assert set(rings) == set(masters)
    assert all(set(ring) == set(masters.values()) for ring in rings.values())
    code, result = _post(base, "/api/set_mimic",
                         {"changes": [{"child": TIP_LINK, "clear": True}]})
    assert code == 200, result
    assert not json.loads(_get(base, "/api/components"))["mimic_rings"]
    rows = yaml.safe_load(path.read_text(encoding="utf-8"))["joints"]
    assert [r["child"] for r in rows if "mimic" in r] == [SCREW_LINK]


def test_set_mimic_reflected_without_rebuild(server):
    base, pkg = server
    # make the fixed joint movable first (set_types still uses build() in CAD --
    # type changes can re-derive the axis), so it can drive a mimic
    code, _ = _post(base, "/api/set_types",
                    {"changes": [{"child": SCREW_LINK, "type": "revolute"}]})
    assert code == 200

    code, r = _post(base, "/api/set_mimic",
                    {"changes": [{"child": TIP_LINK, "master": FIXED_JOINT,
                                  "multiplier": 0.5, "offset": 0.1}]})
    assert code == 200 and r["applied"] == [TIP_LINK]
    mim = _joint(_served_urdf(base), REV_JOINT).find("mimic")
    assert mim is not None
    assert mim.get("joint") == FIXED_JOINT
    assert float(mim.get("multiplier")) == 0.5 and float(mim.get("offset")) == 0.1
    assert "mimic" in _joints_yaml(pkg)

    # unlink removes it again
    code, r = _post(base, "/api/set_mimic",
                    {"changes": [{"child": TIP_LINK, "clear": True}]})
    assert code == 200
    assert _joint(_served_urdf(base), REV_JOINT).find("mimic") is None


def test_joint_drives_are_read_from_the_urdf(tmp_path):
    from sw2robot.editor.webserver import _joint_drives_from_urdf
    (tmp_path / "r.urdf").write_text(
        '<robot name="r"><link name="a"/><link name="b"/>'
        '<joint name="j" type="revolute"><parent link="a"/><child link="b"/>'
        '<!-- sw2robot-drive: motor; turned by a motor (XL430_1) -->'
        '</joint></robot>', encoding="utf-8")
    assert _joint_drives_from_urdf(str(tmp_path), "r.urdf") == {
        "b": {"drive": "motor", "why": "turned by a motor (XL430_1)"}}


@pytest.mark.parametrize("joint_type", ["planar", "floating"])
def test_cad_multi_dof_joint_round_trip(server, joint_type):
    import yaml

    from sw2robot.exporter.export import build

    base, pkg = server
    before = _joint(_served_urdf(base), REV_JOINT)
    code, response = _post(
        base, "/api/set_types",
        {"changes": [{"name": REV_JOINT, "child": TIP_LINK, "type": joint_type}]},
    )
    assert code == 200, response
    assert response["applied"], response
    assert any(row["type"] == joint_type and row["child"] == TIP_LINK
               for row in yaml.safe_load(_joints_yaml(pkg))["joints"])
    for rebuild in (False, True):
        if rebuild:
            build(str(pkg), config_path=str(pkg / "fingertip.joints.yaml"))
        joint = _joint(_served_urdf(base), REV_JOINT)
        assert joint.get("type") == joint_type
        assert joint.find("limit") is None
        if joint_type == "planar":
            normal = tuple(map(float, joint.find("axis").get("xyz").split()))
            expected = tuple(map(float, before.find("axis").get("xyz").split()))
            assert normal == pytest.approx(expected)
        else:
            assert joint.find("axis") is None


def test_multi_dof_ros_description_and_simulator_limits(server):
    from sw2robot.exporter.check import check_package
    from sw2robot.exporter.mjcf_export import write_mjcf_package
    from sw2robot.exporter.ros_export import build_ros_description

    base, pkg = server
    code, response = _post(
        base, "/api/set_types",
        {"changes": [
            {"name": REV_JOINT, "child": TIP_LINK, "type": "planar"},
            {"name": FIXED_JOINT, "child": SCREW_LINK, "type": "floating"},
        ]},
    )
    assert code == 200, response
    assert [a["name"] for a in response["applied"]] == [REV_JOINT, FIXED_JOINT]
    report = check_package(str(pkg), config_path=pkg / "fingertip.joints.yaml",
                           screw_check=False)
    assert {f["subjects"][0] for f in report["findings"]
            if f["code"] == "joint-scalar-control-unsupported"} == {
                REV_JOINT, FIXED_JOINT}

    files = dict(build_ros_description(str(pkg), "fingertip", ros_version=2))
    prefix = "fingertip_description/"
    root = ET.fromstring(files[prefix + "urdf/fingertip_description.urdf.xacro"])
    for name, kind in ((REV_JOINT, "planar"), (FIXED_JOINT, "floating")):
        assert any(j.get("name") == "${prefix}" + name and j.get("type") == kind
                   for j in root.iter("joint"))
        assert name.encode() not in files[prefix + "config/ros2_controllers.yaml"]
    assert b"/clock" in files[prefix + "config/ros_gz_bridge.yaml"]
    namespace = {}
    exec(files[prefix + "launch/gz_sim.launch.py"], namespace)
    with pytest.raises(RuntimeError, match=r"Gazebo.*(planar.*floating|floating.*planar)"):
        namespace["generate_launch_description"]()
    with pytest.raises(ValueError, match=r"MuJoCo.*(planar.*floating|floating.*planar)"):
        write_mjcf_package(str(pkg), "fingertip", str(pkg / "mjcf-test"))


def test_planar_mate_normal_and_flip_survive_rebuild(server):
    from test_classify_geo import O, X, coinc_planes, dup
    from test_expand import _edge

    from sw2robot.exporter.export import build
    from sw2robot.exporter.state import GraphState

    base, pkg = server
    graph_path = pkg / "graph.json"
    graph = GraphState.load(str(graph_path))
    index = next(i for i, edge in enumerate(graph.edges)
                 if {edge.a, edge.b} == {"fingertip_back-1", "fingertip_front-2"})
    edge = graph.edges[index]
    graph.edges[index] = _edge(edge.a, edge.b, dup(coinc_planes(O, X)))
    graph.save(str(graph_path))
    code, result = _post(
        base, "/api/set_types",
        {"changes": [{"name": REV_JOINT, "child": TIP_LINK, "type": "planar"}]},
    )
    assert code == 200, result
    assert [a["name"] for a in result["applied"]] == [REV_JOINT], result

    def normal():
        joint = _joint(_served_urdf(base), REV_JOINT)
        return tuple(map(float, joint.find("axis").get("xyz").split()))

    assert normal() == pytest.approx([1, 0, 0])
    code, result = _post(base, "/api/set_axis", {"joints": [REV_JOINT]})
    assert code == 200 and result["applied"] == [REV_JOINT], result
    assert normal() == pytest.approx([-1, 0, 0])
    build(str(pkg), config_path=str(pkg / "fingertip.joints.yaml"))
    assert normal() == pytest.approx([-1, 0, 0])

    code, result = _post(base, "/api/set_mimic", {
        "changes": [{"child": TIP_LINK, "master": FIXED_JOINT},
                    {"child": SCREW_LINK, "master": REV_JOINT}],
    })
    assert code == 200 and result["missed"] == [TIP_LINK, SCREW_LINK], result
    assert _joint(_served_urdf(base), REV_JOINT).find("mimic") is None


def test_default_actuator_export_diagnostics(server, capsys):
    from sw2robot.exporter.export import build

    base, pkg = server
    capsys.readouterr()
    build(str(pkg))
    joint = _joint(_served_urdf(base), REV_JOINT)
    limits = {"effort": 10, "velocity": 3.14}
    assert {key: float(joint.find("limit").get(key)) for key in limits} == limits
    expected = [{"joint": REV_JOINT, "limits": limits}]
    assert _get_json(base, "/api/diagnostics")["default_actuator_limits"] == expected
    assert _get_json(base, "/api/info")["default_actuator_limits"] == expected
    assert "effort=10, velocity=3.14" in capsys.readouterr().out

def test_physics_edits_update_actuator_diagnostics_after_rebuild(server, monkeypatch):
    from sw2robot.editor import webserver

    base, _ = server
    rebuilds = []
    rebuild = webserver._rebuild_cad

    def track(*args, **kwargs):
        rebuilds.append(args[0])
        return rebuild(*args, **kwargs)

    from sw2robot.editor.server import commit

    monkeypatch.setattr(commit, "_rebuild_cad", track)
    for physics, remaining, values in [
        ({"effort": 10, "velocity": None}, {"velocity": 3.14}, (10, 3.14)),
        ({"effort": 42, "velocity": 7}, {}, (42, 7)),
        ({"effort": None, "velocity": 1}, {"effort": 10}, (10, 1)),
    ]:
        status, result = _post(base, "/api/set_physics", {
            "physics": [{"child": TIP_LINK, **physics}],
        })
        assert status == 200 and result["applied"] == [TIP_LINK], result
        limit = _joint(_served_urdf(base), REV_JOINT).find("limit")
        assert tuple(float(limit.get(field)) for field in ("effort", "velocity")) == values
        expected = [{"joint": REV_JOINT, "limits": remaining}] if remaining else []
        assert _get_json(base, "/api/diagnostics")["default_actuator_limits"] == expected
        assert _get_json(base, "/api/info")["default_actuator_limits"] == expected
    status, result = _post(base, "/api/set_physics", {
        "physics": [{"child": TIP_LINK, "velocity": 0}],
    })
    assert status == 400 and "velocity 0" in result["error"]
    assert _get_json(base, "/api/diagnostics")["default_actuator_limits"] == expected
    assert rebuilds


def test_continuous_limit_edit_clears_actuator_diagnostics_after_rebuild(
        server, monkeypatch):
    from sw2robot.editor import webserver

    base, _ = server
    rebuilds = []
    rebuild = webserver._rebuild_cad

    def track(*args, **kwargs):
        rebuilds.append(args[0])
        return rebuild(*args, **kwargs)

    from sw2robot.editor.server import commit

    monkeypatch.setattr(commit, "_rebuild_cad", track)
    assert _get_json(base, "/api/diagnostics")["default_actuator_limits"]
    status, result = _post(base, "/api/set_limits", {
        "limits": [{"child": TIP_LINK, "lower": 0, "upper": 0, "continuous": True}],
    })
    assert status == 200 and result["applied"] == [TIP_LINK], result
    assert _joint(_served_urdf(base), REV_JOINT).get("type") == "continuous"
    assert _get_json(base, "/api/diagnostics")["default_actuator_limits"] == []
    assert _get_json(base, "/api/info")["default_actuator_limits"] == []
    assert rebuilds


def test_continuous_limit_edit_omits_placeholder_only_limit(server):
    base, _ = server
    status, result = _post(base, "/api/set_limits", {
        "limits": [{"child": TIP_LINK, "lower": 0, "upper": 0, "continuous": True}],
    })
    assert status == 200 and result["applied"] == [TIP_LINK], result
    assert _joint(_served_urdf(base), REV_JOINT).find("limit") is None
    status, result = _post(base, "/api/set_physics", {
        "physics": [{"child": TIP_LINK, "effort": 42, "velocity": 7}],
    })
    assert status == 200 and result["applied"] == [TIP_LINK], result
    assert _joint(_served_urdf(base), REV_JOINT).find("limit").attrib == {
        "effort": "42", "velocity": "7",
    }


def test_joint_rename_updates_actuator_diagnostics_after_rebuild(server, monkeypatch):
    from sw2robot.editor import webserver
    from sw2robot.exporter import check

    base, pkg = server
    rebuilds = []
    rebuild = webserver._rebuild_cad

    def track(*args, **kwargs):
        rebuilds.append(args[0])
        return rebuild(*args, **kwargs)

    from sw2robot.editor.server import commit

    monkeypatch.setattr(commit, "_rebuild_cad", track)
    status, result = _post(base, "/api/rename", {
        "kind": "joint", "old": REV_JOINT, "new": "tip_hinge",
    })
    assert status == 200 and result["ok"], result
    assert _joint(_served_urdf(base), "tip_hinge") is not None
    expected = [{"joint": "tip_hinge", "limits": {"effort": 10, "velocity": 3.14}}]
    assert _get_json(base, "/api/diagnostics")["default_actuator_limits"] == expected
    assert _get_json(base, "/api/info")["default_actuator_limits"] == expected
    report = check.check_package(str(pkg), str(pkg / "fingertip.joints.yaml"), screw_check=False)
    finding, = [item for item in report["findings"]
                if item["code"] == "joint-default-actuator-limits"]
    assert finding["subjects"] == ["tip_hinge"]
    assert finding["message"].startswith("tip_hinge:")
    assert rebuilds


def test_skipped_export_check_without_log(server, monkeypatch):
    from sw2robot.exporter import validate

    def unavailable(*args, **kwargs):
        raise OSError("example geometry unavailable")

    monkeypatch.setattr(validate, "warn_dropped_geometry", unavailable)
    base, _ = server
    start = _get_json(base, "/api/export/zip/start?ack=1&ros=2&meshes=stl")
    assert start.get("started") is True
    deadline = time.monotonic() + 30
    progress = _get_json(base, "/api/progress")
    while not progress.get("done") and time.monotonic() < deadline:
        time.sleep(0.05)
        progress = _get_json(base, "/api/progress")
    assert progress.get("done") and not progress.get("error"), progress
    result = progress["result"]
    assert result["ready"] and "log_download" not in result
    assert result["geometry_diagnostics"] == [{
        "kind": "skipped",
        "message": "Dropped-geometry check skipped on export: OSError('example geometry unavailable')",
    }]


@pytest.mark.parametrize("change", ["positive", "negative_visible", "abnormal_renamed"])
def test_notice_hidden_occurrences(server, change):
    base, pkg = server
    path = pkg / "graph.json"
    graph = json.loads(path.read_text(encoding="utf-8"))
    part = graph["components"][0]
    name = part["name"]
    graph["hidden"] = [] if change == "negative_visible" else [name]
    if change == "abnormal_renamed":
        part["name"] = "腕-1"
    path.write_text(json.dumps(graph), encoding="utf-8")
    assert _get_json(base, "/api/components")["hidden_paths"] == (
        [name] if change == "positive" else [])


def test_hidden_component_export_diagnostics(server, capsys):
    from sw2robot.exporter.export import build

    base, pkg = server
    name = "screwlock_male_hard_jointbase_v4-1"
    graph_path = pkg / "graph.json"
    graph = json.loads(graph_path.read_text(encoding="utf-8"))
    graph["hidden"] = [name]
    graph_path.write_text(json.dumps(graph), encoding="utf-8")

    urdf = build(str(pkg))
    assert SCREW_LINK not in {link.get("name") for link in ET.parse(urdf).findall("link")}
    expected = [{"name": name, "subassembly_path": ""}]
    assert _get_json(base, "/api/info").get("dropped_hidden_components") == expected
    assert _get_json(base, "/api/diagnostics")["dropped_hidden_components"] == expected
    assert f"Hidden component omitted from export: {name}" in capsys.readouterr().out

    start = _get_json(base, "/api/export/zip/start?ack=1&ros=2&meshes=stl")
    assert start.get("started") is True
    deadline = time.monotonic() + 30
    progress = _get_json(base, "/api/progress")
    while not progress.get("done") and time.monotonic() < deadline:
        time.sleep(0.05)
        progress = _get_json(base, "/api/progress")
    assert progress.get("done") and not progress.get("error"), progress
    assert progress["result"]["dropped_hidden_components"] == expected

    graph["hidden"] = []
    graph_path.write_text(json.dumps(graph), encoding="utf-8")
    build(str(pkg))
    assert _get_json(base, "/api/diagnostics")["dropped_hidden_components"] == []


def test_cad_motion_top_level_rigid(server):
    import yaml

    base, pkg = server
    path = "/api/cad_motion"
    before = _served_urdf(base)
    assert any(j.get("type") != "fixed" for j in before.findall("joint"))
    assert any(not row["cad"] for row in _get_json(base, path)["lock_rotation"])
    edit = {"kind": "solving", "key": ""}
    code, row = _post(base, path, {**edit, "value": "rigid"})
    assert code == 200, row
    assert row["effective"] == "rigid"
    assert yaml.safe_load(_joints_yaml(pkg))["solving"][""] == "rigid"
    joints = _served_urdf(base).findall("joint")
    assert joints and {j.get("type") for j in joints} == {"fixed"}
    assert _post(base, path, {**edit, "value": None})[0] == 200
    assert _joint(_served_urdf(base), REV_JOINT).get("type") == "revolute"


def test_cad_motion_bulk_lock_rebuilds_once(server, monkeypatch):
    import yaml

    from sw2robot.exporter import export

    base, pkg = server
    path = "/api/cad_motion"
    _add_free_concentric_hinge(pkg)
    rows = _get_json(base, path)["lock_rotation"]
    assert len(rows) > 1
    assert _joint(_served_urdf(base), REV_JOINT).get("type") == "revolute"
    build = export.build
    rebuilt = []

    def record_build(*args, **kwargs):
        rebuilt.append(yaml.safe_load(_joints_yaml(pkg))["lock_rotation"])
        return build(*args, **kwargs)

    monkeypatch.setattr(export, "build", record_build)
    edit = {"action": "lock_all_concentric"}
    code, result = _post(base, path, edit)
    assert code == 200, result
    assert rebuilt == [{row["key"]: True for row in rows}]
    assert all(row["effective"] is True and row["source"] == "override"
               for row in result["lock_rotation"])
    assert _joint(_served_urdf(base), REV_JOINT).get("type") == "fixed"
    assert _post(base, path, edit)[0] == 200
    assert len(rebuilt) == 1


@pytest.mark.parametrize("kind", ["solving", "lock_rotation"])
def test_cad_motion_section_reset_removes_yaml_key(server, kind):
    import yaml

    base, pkg = server
    path = "/api/cad_motion"
    _add_free_concentric_hinge(pkg)
    assert _post(base, path, {"kind": "solving", "key": "", "value": "rigid"})[0] == 200
    assert _post(base, path, {"action": "lock_all_concentric"})[0] == 200
    before = yaml.safe_load(_joints_yaml(pkg))
    status, result = _post(base, path, {"action": f"reset_{kind}"})
    assert status == 200, result
    assert yaml.safe_load(_joints_yaml(pkg)) == {
        key: value for key, value in before.items() if key != kind
    }
    assert all(row["source"] == "cad" for row in result[kind])
    if kind == "solving":
        assert result["top_level"]["source"] == "cad"


@pytest.mark.parametrize(("section", "keys"), [
    ("frame_links", {"coordinate_system_links": []}),
    ("root_pose", {"root_xyz": [0.01, 0, 0], "root_rpy": [0, 0, 0.1]}),
    ("collision", {"collision": {TIP_LINK: {"mode": "none"}}}),
    ("inertial", {"inertial": {TIP_LINK: {"mass": 0.5}},
                  "masses": {TIP_LINK: 0.5}, "densities": {TIP_LINK: 1000}}),
])
def test_reset_override_section_removes_keys(server, section, keys):
    import yaml

    base, pkg = server
    path = next(pkg.glob("*.joints.yaml"))
    original = yaml.safe_load(path.read_text(encoding="utf-8"))
    path.write_text(yaml.safe_dump({**original, **keys}), encoding="utf-8")
    status, result = _post(base, "/api/reset_overrides", {"section": section})
    assert status == 200, result
    assert yaml.safe_load(path.read_text(encoding="utf-8")) == {
        key: value for key, value in original.items() if key not in keys
    }


def test_reset_joint_overrides_preserves_configured_edges(server):
    import yaml

    base, pkg = server
    path = next(pkg.glob("*.joints.yaml"))
    original = yaml.safe_load(path.read_text(encoding="utf-8"))
    row = next(row for row in original["joints"] if row["type"] == "revolute")
    row["safety_controller"] = {"k_position": 0.7, "k_velocity": 1.0}
    path.write_text(yaml.safe_dump(original), encoding="utf-8")
    assert _post(base, "/api/set_types", {"changes": [{
        "name": REV_JOINT, "child": TIP_LINK, "type": "fixed",
    }]})[0] == 200
    assert _joint(_served_urdf(base), REV_JOINT).get("type") == "fixed"
    status, result = _post(base, "/api/reset_overrides", {
        "section": "joints", "child": TIP_LINK,
    })
    assert status == 200, result
    current = yaml.safe_load(path.read_text(encoding="utf-8"))
    restored = next(item for item in current["joints"] if item["child"] == TIP_LINK)
    assert restored["parent"] == row["parent"]
    assert "safety_controller" not in restored
    assert _joint(_served_urdf(base), REV_JOINT).get("type") == "revolute"
    assert _post(base, "/api/reset_overrides", {"section": "joints"})[0] == 200
    assert _joint(_served_urdf(base), REV_JOINT).get("type") == "revolute"


def test_reset_joint_restores_cad_mimic(tmp_path):
    _check_loop_joint_reset(tmp_path)


def test_reset_reversed_tree_has_no_dangling_mimics(tmp_path):
    _check_loop_joint_reset(tmp_path, reversed_tree=True)


def _check_loop_joint_reset(tmp_path, *, reversed_tree=False):
    import yaml
    from test_loop_mimic import _parallelogram

    from sw2robot.editor import webserver
    from sw2robot.exporter.jointcfg import write_template
    from sw2robot.exporter.jointref import row_id
    from sw2robot.exporter.model import build_model
    from sw2robot.exporter.urdf_writer import write_urdf

    graph = _parallelogram()
    graph.save(str(tmp_path / "graph.json"))
    model = build_model(graph)
    (tmp_path / "urdf").mkdir()
    write_urdf(model, str(tmp_path / "urdf" / "t.urdf"))
    path = tmp_path / "t.joints.yaml"
    write_template(model, str(path))
    if reversed_tree:
        config = yaml.safe_load(path.read_text(encoding="utf-8"))
        config["joints"] = [
            {"parent": parent, "child": child, "type": "fixed"}
            for parent, child in [("base", "outlink"), ("outlink", "coupler"),
                                  ("coupler", "inlink")]
        ]
        path.write_text(yaml.safe_dump(config), encoding="utf-8")
    follower = next(j for j in model.joints if j.mimic)
    httpd, port = webserver._bind_free_port(webserver._Handler, _free_port())
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{port}"
    try:
        assert _get_json(base, f"/api/open?path={tmp_path}")["mode"] == "cad"
        original = _joint(_served_urdf(base), follower.name).find("mimic").attrib
        code, result = _post(base, "/api/reset_overrides", {"section": "joints"})
        assert code == 200, result
        if not reversed_tree:
            mimic = _joint(_served_urdf(base), follower.name).find("mimic")
            assert mimic is not None and mimic.attrib == original
        rows = yaml.safe_load(path.read_text(encoding="utf-8"))["joints"]
        names = {row_id(row) for row in rows}
        assert [(row_id(row), row["mimic"]["joint"]) for row in rows
                if row.get("mimic") and row["mimic"]["joint"] not in names] == []
    finally:
        httpd.shutdown()
        httpd.server_close()


def test_reset_joint_restores_exporter_axis(server, monkeypatch):
    import yaml

    from sw2robot.exporter import model
    from sw2robot.exporter.jointcfg import write_template
    from sw2robot.exporter.state import GraphState

    base, pkg = server
    auto_parent_map = model._auto_parent_map

    def inferred_axis(comps, adjacency, root, *args):
        parents, edges = auto_parent_map(comps, adjacency, root, *args)
        edge = next(edge for edge in edges.values() if edge["type"] == "revolute")
        edge["axis"] = ([0.01, 0.02, 0.03], [1.0, 0.0, 0.0])
        return parents, edges

    from sw2robot.exporter.modelparts import config_tree

    monkeypatch.setattr(config_tree, "_auto_parent_map", inferred_axis)
    graph = GraphState.load(str(pkg / "graph.json"))
    defaults = model.build_model(graph)
    path = pkg / "fingertip.joints.yaml"
    write_template(defaults, str(path))
    cfg = yaml.safe_load(path.read_text(encoding="utf-8"))
    row = next(row for row in cfg["joints"] if row["child"] == TIP_LINK)
    expected = {key: row[key] for key in ("axis_dir", "axis_point")}
    row.update(axis_dir=[0, 1, 0], axis_point=[0, 0, 0])
    path.write_text(yaml.safe_dump(cfg), encoding="utf-8")
    code, result = _post(base, "/api/reset_overrides", {
        "section": "joints", "child": TIP_LINK,
    })
    assert code == 200, result
    current = yaml.safe_load(path.read_text(encoding="utf-8"))
    restored = next(row for row in current["joints"] if row["child"] == TIP_LINK)
    assert {key: restored.get(key) for key in expected} == expected
    assert _joint(_served_urdf(base), REV_JOINT).find("axis").get("xyz") == "1 0 0"


def test_reset_ros_destination_keeps_exported_files(server):
    from sw2robot.editor import webserver

    base, pkg = server
    webserver._export_zip(str(pkg), "fingertip", ros_version=2, ros_pkg_dir="../ros")
    exported = pkg.parent / "ros" / "fingertip_description" / "package.xml"
    assert exported.is_file()
    assert _get_json(base, "/api/info")["ros_pkg_dir"]
    assert _get_json(base, "/api/ros2_package")["enabled"]
    code, result = _post(base, "/api/reset_overrides", {"section": "ros_destination"})
    assert code == 200 and result["changed"], result
    assert _get_json(base, "/api/info")["ros_pkg_dir"] == ""
    assert _post(base, "/api/reset_overrides", {"section": "joints"})[0] == 200
    assert not _get_json(base, "/api/ros2_package")["enabled"]
    assert not (pkg.parent / "fingertip_description").exists()
    assert exported.is_file()


def test_unticking_colcon_removes_only_exporter_marker(server):
    from sw2robot.editor import webserver

    _, pkg = server
    marker = pkg / "COLCON_IGNORE"
    webserver._export_zip(str(pkg), "fingertip", ros_version=2, colcon_ignore=True)
    assert marker.is_file()
    webserver._export_zip(str(pkg), "fingertip", ros_version=2, colcon_ignore=False)
    assert not marker.exists()
    marker.write_text("user-owned", encoding="utf-8")
    webserver._export_zip(str(pkg), "fingertip", ros_version=2, colcon_ignore=True)
    webserver._export_zip(str(pkg), "fingertip", ros_version=2, colcon_ignore=False)
    assert marker.read_text(encoding="utf-8") == "user-owned"


def test_colcon_ignore_works_without_hard_links(tmp_path, monkeypatch):
    import errno

    from sw2robot.exporter import ros_export

    def unsupported(*args):
        raise OSError(errno.ENOTSUP, "hard links are unavailable")

    monkeypatch.setattr(ros_export.os, "link", unsupported)
    ros_export.set_colcon_ignore(tmp_path, True)
    marker = tmp_path / "COLCON_IGNORE"
    assert marker.is_file()
    ros_export.set_colcon_ignore(tmp_path, False)
    assert not marker.exists()
    ros_export.set_colcon_ignore(tmp_path, True)
    replacement = tmp_path / "external-marker"
    replacement.touch()
    replacement.replace(marker)
    ros_export.set_colcon_ignore(tmp_path, False)
    assert marker.is_file()


def test_set_limits_of_a_small_range_is_reported_applied(server):
    """Fork edits preserve the full binary64 value in YAML and the served URDF."""
    import math

    import yaml

    base, pkg = server
    ten = math.radians(10)
    code, r = _post(base, "/api/set_limits",
                    {"limits": [{"child": TIP_LINK, "lower": -ten,
                                 "upper": ten, "continuous": False}]})
    assert code == 200 and r["applied"] == [TIP_LINK], r
    lim = _joint(_served_urdf(base), REV_JOINT).find("limit")
    assert float(lim.get("lower")) == -ten
    assert float(lim.get("upper")) == ten
    rows = yaml.safe_load(_joints_yaml(pkg))["joints"]
    row = next(row for row in rows if row["child"] == TIP_LINK)
    assert (row["lower"], row["upper"]) == (-ten, ten)


def test_components_carry_the_build_report(server):
    """The editor shows what the last rebuild inferred on its own."""
    base, _pkg = server
    notes = _get_json(base, "/api/components")["build_report"]
    assert any(n["subject"] == SCREW_LINK and n["kind"] == "inferred"
               for n in notes), notes


def _wait_collision_ready(base):
    import time

    deadline = time.monotonic() + 30
    while True:
        ready = _get_json(base, "/api/collision/init")
        if ready["ready"]:
            return ready
        assert not ready["error"], ready
        assert time.monotonic() < deadline, ready
        time.sleep(0.05)


@pytest.mark.parametrize("kind,dof", [("planar", 3), ("floating", 6)])
def test_live_collision_moves_multi_dof_after_type_edit(server, kind, dof):
    base, _ = server
    _wait_collision_ready(base)
    code, result = _post(
        base, "/api/set_types",
        {"changes": [{"name": REV_JOINT, "child": TIP_LINK, "type": kind}]},
    )
    assert code == 200, result
    assert [a["name"] for a in result["applied"]] == [REV_JOINT], result
    # the scalar model of the old URDF is not used for the new one
    code, result = _post(base, "/api/collision", {"angles": {REV_JOINT: 0.05}})
    assert code == 200 and result == {"ready": False}, result
    _wait_collision_ready(base)
    pose = [0.001 * (i + 1) for i in range(dof)]
    code, result = _post(base, "/api/collision", {
        "angles": {REV_JOINT: pose}, "link_poses": [TIP_LINK]})
    assert code == 200 and result["ready"] is True, result
    assert TIP_LINK in result["link_poses"]


def test_package_without_saved_configurations_offers_no_switch(server):
    base, _pkg = server
    info = _get_json(base, "/api/info")
    assert info["offline_configurations"] == []
    assert info["configuration_warning"] is None
    status, result = _post(base, "/api/configuration", {"configuration": "Default"})
    assert status == 400 and "unknown offline configuration" in result["error"]


def _two_snapshots(pkg):
    """Save the package's graph as two configurations, the second without
    the last component."""
    from sw2robot.exporter import snapshots

    graph = json.loads((pkg / "graph.json").read_bytes())
    for component in graph["components"]:
        if component.get("mesh_file"):
            component["mesh_file"] = component["mesh_file"].replace("\\", "/")
    paths = {"Default": f"{snapshots.STORE}/0", "三輪": f"{snapshots.STORE}/1"}
    for name, rel in paths.items():
        shutil.copytree(pkg / "meshes", pkg / rel / "meshes")
        state = dict(graph, configuration=name, configurations=list(paths))
        if name == "三輪":
            state["components"] = graph["components"][:-1]
        (pkg / rel / "graph.json").write_text(json.dumps(state), encoding="utf-8")
    index = {"active": "Default", "snapshots": paths}
    snapshots.write(pkg, index)
    snapshots.activate(pkg, index)
    return index, paths, len(graph["components"])


def _manifest_snapshots(pkg):
    from sw2robot.exporter import cad_source

    index, paths, _ = _two_snapshots(pkg)
    assembly = pkg.parent / "demo.SLDASM"
    assembly.write_bytes(b"original")
    for name, rel in paths.items():
        manifest = cad_source.make_manifest(pkg, assembly, name, [], "test", "test")
        cad_source.save_manifest(pkg / rel, manifest)
    assembly.write_bytes(b"changed")
    return index, paths


@pytest.mark.parametrize("editor", [False, True], ids=["exporter", "editor"])
def test_positive_snapshot_manifest_follows_configuration(server, editor):
    from sw2robot.exporter import cad_source, export, snapshots

    base, pkg = server
    index, paths = _manifest_snapshots(pkg)
    root = pkg / cad_source.MANIFEST_FILE
    root.write_bytes(b"stale")
    for name in ("三輪", "Default", "三輪"):
        if editor:
            status, info = _post(base, "/api/configuration", {"configuration": name})
            assert status == 200 and info["configuration"] == name
        else:
            snapshots.write(pkg, {**index, "active": name})
            export.build(str(pkg), check_geometry=False)
        assert root.read_bytes() == (pkg / paths[name] / root.name).read_bytes()
        changes = cad_source.check_package(pkg)["changes"]
        assert [(c["status"], c["configurations"]) for c in changes] == [("changed", [name])]


@pytest.mark.parametrize("editor", [False, True], ids=["exporter", "editor"])
@pytest.mark.parametrize("contents,expected", [
    pytest.param(None, "no_manifest", id="negative-legacy"),
    pytest.param(b"{broken", "invalid_manifest", id="abnormal-malformed"),
])
def test_snapshot_manifest_never_reuses_previous_source(server, editor, contents, expected):
    from sw2robot.exporter import cad_source, export, snapshots

    base, pkg = server
    index, paths = _manifest_snapshots(pkg)
    root = pkg / cad_source.MANIFEST_FILE
    shutil.copy2(pkg / paths["Default"] / root.name, root)
    other = pkg / paths["三輪"] / root.name
    if contents is None:
        other.unlink()
    else:
        other.write_bytes(contents)
    if editor:
        assert _post(base, "/api/configuration", {"configuration": "三輪"})[0] == 200
    else:
        snapshots.write(pkg, {**index, "active": "三輪"})
        export.build(str(pkg), check_geometry=False)
    assert (root.read_bytes() if root.exists() else None) == contents
    assert cad_source.check_package(pkg)["status"] == expected


@pytest.mark.parametrize("editor", [False, True], ids=["exporter", "editor"])
@pytest.mark.parametrize("legacy", [False, True])
def test_abnormal_snapshot_manifest_rollback(server, monkeypatch, editor, legacy):
    from sw2robot.exporter import cad_source, export, snapshots

    base, pkg = server
    index, paths = _manifest_snapshots(pkg)
    root = pkg / cad_source.MANIFEST_FILE
    original = (pkg / paths["Default"] / root.name).read_bytes()
    root.write_bytes(original)
    other = pkg / paths["三輪"] / root.name
    if legacy:
        other.unlink()
    observed = []
    write = snapshots._atomic_write

    def fail_graph(path, data):
        if path == pkg / "graph.json" and json.loads(data)["configuration"] == "三輪":
            observed.append(root.read_bytes() if root.exists() else None)
            raise OSError("failed graph publication")
        write(path, data)

    monkeypatch.setattr(snapshots, "_atomic_write", fail_graph)
    if editor:
        status, result = _post(base, "/api/configuration", {"configuration": "三輪"})
        assert status == 500 and "failed graph publication" in result["error"]
        assert snapshots.read(pkg) == index
    else:
        snapshots.write(pkg, {**index, "active": "三輪"})
        with pytest.raises(OSError, match="failed graph publication"):
            export.build(str(pkg), check_geometry=False)
    assert observed == [None if legacy else other.read_bytes()]
    assert json.loads((pkg / "graph.json").read_bytes())["configuration"] == "Default"
    assert root.read_bytes() == original


def test_offline_switch_rebuilds_from_the_saved_snapshot(server):
    base, pkg = server
    _index, _paths, n = _two_snapshots(pkg)
    info = _get_json(base, "/api/info")
    assert info["offline_configurations"] == ["Default", "三輪"]
    links = len(_served_urdf(base).findall("link"))
    status, result = _post(base, "/api/configuration", {"configuration": "三輪"})
    assert status == 200 and result["configuration"] == "三輪"
    assert len(_served_urdf(base).findall("link")) == links - 1
    status, result = _post(base, "/api/configuration", {"configuration": "Default"})
    assert status == 200 and result["configuration"] == "Default"
    assert len(_served_urdf(base).findall("link")) == links


def test_offline_switch_rejects_malformed_json(server):
    base, _pkg = server
    req = urllib.request.Request(base + "/api/configuration", data=b"{",
                                 headers={"Content-Type": "application/json"},
                                 method="POST")
    with pytest.raises(urllib.error.HTTPError) as err:
        urllib.request.urlopen(req)
    assert err.value.code == 400
    assert "Invalid JSON" in json.loads(err.value.read())["error"]
