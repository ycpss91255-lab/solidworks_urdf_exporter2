"""CAD-mode mass-editor endpoints (Part C): /api/components mass fields,
/api/set_masses (target mass, mutually exclusive with density), the
/api/set_mass_reviewed acknowledgement, /api/set_mass_only toggle, and the
default-mass export gate.

Drives a real in-process HTTP server against a synthetic CAD package (a
graph.json with known material/density state + a joints.yaml), so the
default-mass detection is deterministic without needing SolidWorks."""
import json
import threading
import urllib.error
import urllib.request
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml


def _eye():
    return list(np.eye(4).flatten())


def _free_port():
    import socket
    s = socket.socket()
    s.bind(("", 0))
    p = s.getsockname()[1]
    s.close()
    return p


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


def _link_mass(base, link):
    for l in _served_urdf(base).findall("link"):
        if l.get("name") == link:
            return float(l.find("inertial/mass").get("value"))
    raise KeyError(link)


@pytest.fixture
def server(tmp_path):
    from sw2robot.editor import webserver
    from sw2robot.exporter.export import build
    from sw2robot.exporter.state import ComponentState, GraphState

    pkg = tmp_path / "pkg"
    pkg.mkdir()
    GraphState(
        robot_name="demo", source_assembly="x.SLDASM",
        components=[
            # material assigned + non-default density -> never flagged
            ComponentState(name="base", link_name="base", world=_eye(),
                           fixed=True, material="ABS", density=1040.0,
                           sw_mass=1.0, sw_com=[0, 0, 0],
                           sw_inertia=[1, 0, 0, 1, 0, 1]),
            # no material, SW default ~1000 density -> flagged as default mass
            ComponentState(name="guess", link_name="guess", world=_eye(),
                           density=1000.0, sw_mass=0.2, sw_com=[0, 0, 0],
                           sw_inertia=[2, 0, 0, 2, 0, 2]),
        ]).save(str(pkg / "graph.json"))
    cfg = pkg / "demo.joints.yaml"
    cfg.write_text(yaml.safe_dump({
        "base": "base",
        "joints": [{"parent": "base", "child": "guess", "type": "fixed"}]}))
    build(str(pkg), config_path=str(cfg))

    httpd, port = webserver._bind_free_port(webserver._Handler, _free_port())
    httpd.daemon_threads = True
    threading.Thread(target=httpd.serve_forever,
                     kwargs={"poll_interval": 0.01}, daemon=True).start()
    base = f"http://127.0.0.1:{port}"
    try:
        assert _get_json(base, f"/api/open?path={pkg}")["mode"] == "cad"
        yield base, pkg
    finally:
        httpd.shutdown()
        httpd.server_close()
        webserver._um["state"] = None


def _yaml(pkg):
    return yaml.safe_load((pkg / "demo.joints.yaml").read_text()) or {}


# --------------------------------------------------------------- /api/components

def test_components_exposes_mass_fields_and_default_flag(server):
    base, _pkg = server
    r = _get_json(base, "/api/components")
    assert r["default_mass_links"] == ["guess"]
    # links are keyed by the FINAL display name: the root component "base" is
    # emitted as the URDF root link "base_link"; every built link is present
    base_l, guess_l = r["links"]["base_link"], r["links"]["guess"]
    # base: assigned material, has SW mass, not flagged
    assert base_l["default_mass"] is False
    assert base_l["material"] == "ABS"
    assert np.isclose(base_l["current_mass"], 1.0)
    # guess: default mass, flagged, not yet reviewed
    assert guess_l["default_mass"] is True
    assert guess_l["reviewed"] is False
    assert guess_l["mass"] is None                       # no target override yet
    assert np.isclose(guess_l["current_mass"], 0.2)      # from the built URDF


def test_components_excludes_frame_only_link_from_default_mass_review(server):
    base, _pkg = server
    assert _get_json(base, "/api/components")["default_mass_links"] == ["guess"]

    code, response = _post(base, "/api/set_frame_only", {"link": "guess", "on": True})
    assert code == 200, response
    links = {link.get("name"): link for link in _served_urdf(base).findall("link")}
    assert links["base_link"].find("inertial") is not None
    assert links["guess"].find("inertial") is None

    assert _get_json(base, "/api/components")["default_mass_links"] == []


def test_default_mass_review_includes_an_automatically_selected_root(server):
    from sw2robot.editor.webserver import _default_mass_links
    from sw2robot.exporter.export import build
    from sw2robot.exporter.state import GraphState

    base, pkg = server
    graph_path = str(pkg / "graph.json")
    graph = GraphState.load(graph_path)
    graph.components[0].material = None
    graph.save(graph_path)
    config = _yaml(pkg)
    del config["base"]
    config_path = pkg / "demo.joints.yaml"
    config_path.write_text(yaml.safe_dump(config))
    build(str(pkg), config_path=str(config_path))

    urdf_path = "urdf/demo.urdf"
    root_link = ET.parse(pkg / urdf_path).find("link[@name='base_link']")
    assert root_link.find("inertial") is not None
    assert _default_mass_links(str(pkg), urdf_path) == {"base", "guess"}

    code, response = _post(base, "/api/set_inertial", {"link": "base_link", "mass": 3.0})
    assert code == 200, response
    assert _yaml(pkg)["inertial"]["base"] == {"mass": 3.0}
    assert _link_mass(base, "base_link") == 3.0
    code, response = _post(base, "/api/set_masses", {"link": "base_link", "mass": 4.0})
    assert code == 200, response
    assert not _yaml(pkg).get("inertial")
    assert _yaml(pkg)["masses"] == {"base": 4.0}
    assert _link_mass(base, "base_link") == 4.0


# --------------------------------------------------------------- /api/set_masses

def test_set_masses_sets_urdf_mass_and_resolves_flag(server):
    base, pkg = server
    code, r = _post(base, "/api/set_masses", {"link": "guess", "mass": 0.5})
    assert code == 200 and np.isclose(r["mass"], 0.5)
    assert np.isclose(_link_mass(base, "guess"), 0.5)    # rescaled in the URDF
    assert _yaml(pkg)["masses"]["guess"] == 0.5
    # setting a mass resolves the default-mass flag
    assert _get_json(base, "/api/components")["default_mass_links"] == []


def test_components_reflects_stored_overrides_for_repopulation(server):
    """The panel repopulates its inputs from /api/components, so the payload must
    echo back stored overrides (target mass, density) + parent_joint (which gates
    the mass-only checkbox)."""
    base, _pkg = server
    _post(base, "/api/set_masses", {"link": "guess", "mass": 0.5})
    _post(base, "/api/set_material", {"link": "base_link", "density": 2700})
    r = _get_json(base, "/api/components")
    g, b = r["links"]["guess"], r["links"]["base_link"]
    assert g["mass"] == 0.5            # target-mass field repopulates
    assert b["override"] == 2700       # density field repopulates
    assert g["parent_joint"] == "fixed"   # fixed child -> mass-only enabled
    assert b["parent_joint"] is None      # root link -> mass-only disabled


def test_set_masses_rejects_non_positive(server):
    base, _pkg = server
    code, r = _post(base, "/api/set_masses", {"link": "guess", "mass": 0})
    assert code == 400 and "positive" in r["error"]


def test_set_masses_clears_density_and_vice_versa(server):
    """Mass and density are mutually exclusive per link."""
    base, pkg = server
    _post(base, "/api/set_material", {"link": "guess", "density": 1500})
    assert _yaml(pkg).get("densities", {}).get("guess") == 1500
    # now set a target mass -> the density entry for the link is dropped
    _post(base, "/api/set_masses", {"link": "guess", "mass": 0.4})
    y = _yaml(pkg)
    assert "guess" not in y.get("densities", {})
    assert y["masses"]["guess"] == 0.4
    # and back the other way: setting density drops the mass entry
    _post(base, "/api/set_material", {"link": "guess", "density": 900})
    y = _yaml(pkg)
    assert "guess" not in y.get("masses", {})
    assert y["densities"]["guess"] == 900


# ----------------------------------------------------------- /api/set_mass_reviewed

def test_set_mass_reviewed_clears_flag_without_changing_mass(server):
    base, pkg = server
    before = _link_mass(base, "guess")
    code, r = _post(base, "/api/set_mass_reviewed",
                    {"link": "guess", "reviewed": True})
    assert code == 200 and r["reviewed"] is True
    assert _yaml(pkg)["mass_reviewed"] == ["guess"]
    comp = _get_json(base, "/api/components")
    assert comp["default_mass_links"] == []
    assert comp["links"]["guess"]["reviewed"] is True
    assert np.isclose(_link_mass(base, "guess"), before)   # mass untouched
    # un-review restores the flag
    _post(base, "/api/set_mass_reviewed", {"link": "guess", "reviewed": False})
    assert _get_json(base, "/api/components")["default_mass_links"] == ["guess"]


def test_set_mass_reviewed_list_is_one_undo_step(server):
    """The panel's "acknowledge all flagged" sends every link at once: one
    edit, so a single undo takes the whole acknowledgement back."""
    # text, not bytes: the editor writes LF, the fixture the platform newline
    base, pkg = server
    yml = pkg / "demo.joints.yaml"
    before = yml.read_text(encoding="utf-8")
    steps = len(_get_json(base, "/api/history")["undo"])
    code, r = _post(base, "/api/set_mass_reviewed",
                    {"links": ["guess", "base_link"], "reviewed": True})
    assert code == 200, r
    assert sorted(_yaml(pkg)["mass_reviewed"]) == ["base", "guess"]
    assert len(_get_json(base, "/api/history")["undo"]) == steps + 1
    assert _post(base, "/api/undo", {})[0] == 200
    assert yml.read_text(encoding="utf-8") == before


# --------------------------------------------------------------- /api/set_mass_only

def test_set_mass_only_toggles_on_fixed_child(server):
    base, pkg = server
    code, r = _post(base, "/api/set_mass_only", {"link": "guess", "on": True})
    assert code == 200 and r["applied"] is True
    assert "guess" in (_yaml(pkg).get("mass_only") or [])
    code, r = _post(base, "/api/set_mass_only", {"link": "guess", "on": False})
    assert code == 200 and r["applied"] is False


def test_mass_only_and_frame_only_replace_each_other(server):
    """Both drop the shape and the build lets frame-only win, so turning one
    on turns the other off: the file never holds a setting the build
    ignores, and the mass panel shows what was asked for."""
    base, pkg = server
    assert _post(base, "/api/set_frame_only", {"link": "guess", "on": True})[0] == 200
    code, r = _post(base, "/api/set_mass_only", {"link": "guess", "on": True})
    assert code == 200 and r["applied"] is True
    assert "frame_only" not in _yaml(pkg)
    assert _get_json(base, "/api/components")["mass_only"] == ["guess"]
    assert _post(base, "/api/set_frame_only", {"link": "guess", "on": True})[0] == 200
    assert _yaml(pkg)["frame_only"] == ["guess"]
    assert "mass_only" not in _yaml(pkg)


def test_excluding_the_base_part_is_refused(server):
    """The build cannot root the robot at an excluded part: the edit is
    refused with the build's reason (a 4xx the panel shows), not a 500."""
    base, pkg = server
    yml = pkg / "demo.joints.yaml"
    before = yml.read_text(encoding="utf-8")
    code, r = _post(base, "/api/set_exclude", {"name": "base", "on": True})
    assert code == 409, r
    assert "base 'base' names a part this build excludes" in r["error"]
    assert yml.read_text(encoding="utf-8") == before


# --------------------------------------------------------------- export gate

def _get_code(base, path):
    req = urllib.request.Request(base + path)
    try:
        with urllib.request.urlopen(req) as r:
            return r.status, json.loads(r.read().decode())
    except urllib.error.HTTPError as e:
        body = e.read().decode()
        try:
            return e.code, json.loads(body)
        except json.JSONDecodeError:
            return e.code, {}


def test_export_start_blocked_lists_default_links(server):
    base, _pkg = server
    # the export endpoints are GET; an unresolved default-mass link -> 409
    code, r = _get_code(base, "/api/export/zip/start?ros=2&meshes=dae")
    assert code == 409
    assert r["default_mass_links"] == ["guess"]
    # acknowledging resolves it, so the gate would no longer block
    _post(base, "/api/set_mass_reviewed", {"link": "guess", "reviewed": True})
    assert _get_json(base, "/api/components")["default_mass_links"] == []


def test_export_gate_helper_blocks_and_ack_bypasses(server):
    from sw2robot.editor import webserver
    _base, pkg = server

    class Cls:
        pkg_dir = str(pkg)
        urdf_rel = "urdf/demo.urdf"

    assert webserver._export_gate(Cls, {}) is not None        # blocked
    assert webserver._export_gate(Cls, {"ack": ["1"]}) is None  # bypass


def test_cad_inertial_override_round_trip(server):
    base, pkg = server
    entries = ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")
    values = [2, 0.1, 0.2, 3, 0.3, 4]
    override = {"mass": 3.5, "com": [0.1, -0.2, 0.3],
                "rpy": [0.2, -0.4, 0.1], **dict(zip(entries, values))}
    code, response = _post(base, "/api/set_inertial", {"link": "guess", **override})
    assert code == 200, response
    assert _yaml(pkg)["inertial"]["guess"] == override
    link = _get_json(base, "/api/components")["links"]["guess"]
    assert link["inertial"] == override
    assert not link["default_mass"]
    item = _served_urdf(base).find("./link[@name='guess']/inertial")
    assert float(item.find("mass").get("value")) == override["mass"]
    for attr, key in [("xyz", "com"), ("rpy", "rpy")]:
        assert [float(x) for x in item.find("origin").get(attr).split()] == override[key]
    tensor = item.find("inertia")
    assert [float(tensor.get(key)) for key in entries] == values

    for bad, reason in [({"izz": 10}, "triangle inequality"),
                        ({"ixx": -1}, "positive definite"),
                        ({"rpy": [0, 0]}, "three numbers")]:
        code, response = _post(base, "/api/set_inertial", {"link": "guess", **bad})
        assert code == 400
        assert reason in response["error"]
        assert _yaml(pkg)["inertial"]["guess"] == override
        assert _link_mass(base, "guess") == override["mass"]

    code, response = _post(base, "/api/set_inertial", {"link": "guess", "mass": None})
    assert code == 200, response
    assert _link_mass(base, "guess") == 0.2
    assert _get_json(base, "/api/components")["links"]["guess"]["default_mass"]
    assert _yaml(pkg)["inertial"]["guess"] == {k: v for k, v in override.items() if k != "mass"}

    assert _post(base, "/api/set_inertial", {"link": "guess", "mass": 3.5})[0] == 200
    code, response = _post(base, "/api/set_masses", {"link": "guess", "mass": 0.25})
    assert code == 200, response
    assert "mass" not in _yaml(pkg)["inertial"]["guess"]
    assert _link_mass(base, "guess") == 0.25
    assert _post(base, "/api/set_masses", {"link": "guess", "mass": None})[0] == 200

    code, response = _post(base, "/api/set_inertial", {"link": "guess", "clear": True})
    assert code == 200, response
    assert "guess" not in _yaml(pkg).get("inertial", {})
    assert _link_mass(base, "guess") == 0.2


def test_cad_partial_inertial_from_official_fingertip(tmp_path):
    import shutil
    from pathlib import Path

    from sw2robot.exporter.export import build

    fixture = Path(__file__).resolve().parents[1] / "examples" / "fingertip"
    pkg = shutil.copytree(fixture, tmp_path / "fingertip")
    config = pkg / "fingertip.joints.yaml"
    urdf = pkg / "urdf" / "fingertip.urdf"
    path = "./link[@name='fingertip_back_1']/inertial"
    build(str(pkg), config_path=str(config))
    original = ET.parse(urdf).find(path)
    with config.open("a", encoding="utf-8") as stream:
        stream.write("\ninertial:\n  fingertip_back_1: {mass: 0.42, rpy: [0.1, 0.2, 0.3]}\n")
    build(str(pkg), config_path=str(config))
    updated = ET.parse(urdf).find(path)
    assert float(updated.find("mass").get("value")) == 0.42
    assert updated.find("origin").get("rpy") == "0.1 0.2 0.3"
    assert updated.find("origin").get("xyz") == original.find("origin").get("xyz")
    assert updated.find("inertia").attrib == original.find("inertia").attrib


@pytest.mark.parametrize(
    ("old", "key", "original_mass", "original_density"),
    [("guess", "guess", 0.2, 1000), ("base_link", "base", 1.0, 1040)],
)
@pytest.mark.parametrize("source", ["masses", "material", "inertial"])
def test_mass_settings_follow_in_place_link_rename(
    server, old, key, original_mass, original_density, source
):
    from sw2robot.exporter.export import build

    base, pkg = server
    if old == "base_link":
        config = _yaml(pkg)
        del config["base"]
        path = pkg / "demo.joints.yaml"
        path.write_text(yaml.safe_dump(config), encoding="utf-8")
        build(str(pkg), config_path=str(path))

    name = "renamed_link"
    status, response = _post(base, "/api/rename", {"kind": "link", "old": old, "new": name})
    assert status == 200, response
    assert _link_mass(base, name) == original_mass

    if source == "material":
        status, response = _post(base, "/api/set_material", {"link": name, "density": 2000})
        assert status == 200, response
        assert _yaml(pkg)["densities"] == {key: 2000}
        # Derived masses are emitted with six significant digits.
        expected = original_mass * 2000 / original_density
        assert _link_mass(base, name) == pytest.approx(expected, rel=5e-6)
    elif source == "masses":
        status, response = _post(base, "/api/set_masses", {"link": name, "mass": 0.75})
        assert status == 200, response
        assert _yaml(pkg)["masses"] == {key: 0.75}
        assert _link_mass(base, name) == 0.75
    else:
        assert _get_json(base, "/api/components")["links"][name]["inertial_editable"]
        status, response = _post(base, "/api/set_inertial", {"link": name, "mass": 0.75})
        assert status == 200, response
        assert _yaml(pkg)["inertial"] == {key: {"mass": 0.75}}
        assert _link_mass(base, name) == 0.75


def _link_inertial(base, link):
    el = next(l for l in _served_urdf(base).findall("link")
              if l.get("name") == link).find("inertial")
    return (float(el.find("mass").get("value")),
            [float(v) for v in el.find("origin").get("xyz").split()],
            {k: float(v) for k, v in el.find("inertia").attrib.items()})


def test_set_link_inertial_writes_the_entry_and_clear_restores_cad(server):
    base, pkg = server
    cad = _link_inertial(base, "guess")
    code, r = _post(base, "/api/set_link_inertial", {
        "link": "guess", "inertial": {"mass": 0.25, "com": [0.01, 0, -0.02],
                                      "ixy": -0.1}})
    assert code == 200, r
    assert _yaml(pkg)["inertial"]["guess"] == {
        "mass": 0.25, "com": [0.01, 0, -0.02], "ixy": -0.1}
    mass, com, tensor = _link_inertial(base, "guess")
    assert mass == 0.25 and com == [0.01, 0, -0.02]
    assert tensor["ixy"] == -0.1 and tensor["ixx"] == cad[2]["ixx"]
    links = _get_json(base, "/api/components")["links"]
    assert links["guess"]["inertial"]["mass"] == 0.25
    assert links["guess"]["urdf_inertial"]["com"] == [0.01, 0, -0.02]
    # Clear overrides: the CAD values come back, and the section goes
    code, r = _post(base, "/api/set_link_inertial",
                    {"link": "guess", "inertial": None})
    assert code == 200, r
    assert "inertial" not in _yaml(pkg)
    assert _link_inertial(base, "guess") == cad


@pytest.mark.parametrize("entry, match", [
    ({"mass": -1}, "not positive"),
    ({"ixx": 1.0, "iyy": 1.0, "izz": 5.0}, "not physically valid"),
])
def test_set_link_inertial_rejects_an_invalid_entry(server, entry, match):
    base, pkg = server
    before = (pkg / "demo.joints.yaml").read_text(encoding="utf-8")
    code, r = _post(base, "/api/set_link_inertial",
                    {"link": "guess", "inertial": entry})
    assert code in (400, 409) and match in r["error"]
    assert "guess" in r["error"]
    assert (pkg / "demo.joints.yaml").read_text(encoding="utf-8") == before



def test_set_color_on_a_port_is_refused_with_nothing_written(server):
    # a port is a link without a part: the build accepts no `colors:`
    # entry for it, so the edit is refused before it is written and
    # later edits still build
    base, pkg = server
    cfg = pkg / "demo.joints.yaml"
    cfg.write_text(yaml.safe_dump({
        "base": "base",
        "joints": [{"parent": "base", "child": "guess", "type": "fixed"}],
        "ports": [{"name": "plate", "parent": "guess",
                   "xyz": [0.0, 0.0, 0.05]}]}), encoding="utf-8")
    from sw2robot.exporter.export import build
    build(str(pkg), config_path=str(cfg))
    before = cfg.read_text(encoding="utf-8")
    code, r = _post(base, "/api/set_color",
                    {"link": "plate", "color": "#3366cc"})
    assert code == 409, r
    assert "colors: 'plate' names no link" in r["error"]
    assert cfg.read_text(encoding="utf-8") == before
    code, r = _post(base, "/api/set_masses", {"link": "guess", "mass": 0.5})
    assert code == 200, r
    # a part's colour is still kept
    code, r = _post(base, "/api/set_color",
                    {"link": "guess", "color": "#3366cc"})
    assert code == 200, r
    assert _yaml(pkg)["colors"] == {"guess": "#3366cc"}
