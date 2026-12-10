"""Configuration-specific joint settings on the official fingertip example."""

import json

import yaml
from test_cad_mode_webserver import (  # noqa: F401
    _built_cad,
    _get_json,
    _post,
    _served_urdf,
    server,
)

from sw2robot.exporter.export import build


def _fixture(pkg, active):
    graph = pkg / "graph.json"
    data = json.loads(graph.read_text(encoding="utf-8"))
    data.update(configuration=active, configurations=["Open", "Closed"])
    graph.write_text(json.dumps(data), encoding="utf-8")
    path = pkg / "fingertip.joints.yaml"
    cfg = yaml.safe_load(path.read_text(encoding="utf-8"))
    cfg.update(root_link_name="shared_base", configurations={
        "Closed": {"root_link_name": "closed_base"},
        "Old": {"root_link_name": "recovered_base"},
    })
    path.write_text(yaml.safe_dump(cfg), encoding="utf-8")
    return path


def test_export_uses_actual_configuration(server, capsys):  # noqa: F811
    base, pkg = server
    for active, expected in [("Closed", "closed_base"), ("Open", "shared_base")]:
        _fixture(pkg, active)
        build(str(pkg))
        assert _served_urdf(base).find(f"./link[@name='{expected}']") is not None
    assert "'Old'" in capsys.readouterr().out


def test_editor_reassigns_and_edits_layers(server):  # noqa: F811
    base, pkg = server
    _fixture(pkg, "Open")
    endpoint = "/api/joint_config"
    assert _get_json(base, endpoint)["orphans"] == ["Old"]
    assert _post(base, endpoint, {"from": "Old", "to": "Closed"})[0] == 400
    assert _post(base, endpoint, {"from": "Old", "to": "Open"})[0] == 200
    data = _get_json(base, endpoint)
    assert data["configuration"] == "Open"
    assert data["effective"]["root_link_name"] == "recovered_base"
    assert data["orphans"] == []
    assert _post(base, endpoint, {
        "configuration": "Open", "scope": "override", "yaml": "root_link_name: edited_base",
    })[0] == 200
    assert _served_urdf(base).find("./link[@name='edited_base']") is not None
    assert _get_json(base, endpoint)["shared"]["root_link_name"] == "shared_base"


def test_configuration_edit_refreshes_tracked_ros2_package(server):  # noqa: F811
    base, pkg = server
    path = _fixture(pkg, "Closed")
    build(str(pkg), config_path=str(path), ros_pkg=True, ros_version=2)
    urdf = pkg.parent / "fingertip_description/urdf/fingertip_description.urdf"
    assert b'name="closed_base"' in urdf.read_bytes()

    assert _post(base, "/api/joint_config", {
        "configuration": "Closed", "scope": "override", "yaml": "root_link_name: edited_base",
    })[0] == 200
    assert _served_urdf(base).find("./link[@name='edited_base']") is not None
    assert b'name="edited_base"' in urdf.read_bytes()
    assert _get_json(base, "/api/ros2_package")["up_to_date"]


def test_manual_ros2_regeneration_preserves_active_layer_color(server):  # noqa: F811
    import xml.etree.ElementTree as ET

    base, pkg = server
    path = _fixture(pkg, "Closed")
    config = yaml.safe_load(path.read_text(encoding="utf-8"))
    config["configurations"]["Closed"]["colors"] = {"fingertip_back_1": "#ff0000"}
    path.write_text(yaml.safe_dump(config), encoding="utf-8")
    build(str(pkg), config_path=str(path), ros_pkg=True, ros_version=2, visual_format="obj")
    urdf = pkg.parent / "fingertip_description/urdf/fingertip_description.urdf"
    mesh = ET.parse(urdf).find("./link[@name='fingertip_back_1']/visual/geometry/mesh")
    material = (pkg.parent / mesh.get("filename").removeprefix("package://")).with_suffix(".mtl")
    original = material.read_bytes()
    material.unlink()

    assert _post(base, "/api/ros2_package", {}) == (200, {"enabled": True, "up_to_date": True})
    assert material.read_bytes() == original


def test_nested_settings_and_stale_revision(server):  # noqa: F811
    base, pkg = server
    path = _fixture(pkg, "Closed")
    cfg = yaml.safe_load(path.read_text(encoding="utf-8"))
    cfg["link_names"] = {"fingertip_back_1": "shared_tip", "fingertip_front_2": "shared_front"}
    cfg["configurations"]["Closed"]["link_names"] = {"fingertip_back_1": "closed_tip"}
    path.write_text(yaml.safe_dump(cfg), encoding="utf-8")
    endpoint = "/api/joint_config"
    data = _get_json(base, endpoint)
    assert data["effective"]["link_names"] == {
        "fingertip_back_1": "closed_tip", "fingertip_front_2": "shared_front",
    }
    edit = {"configuration": "Closed", "scope": "shared", "yaml": data["shared_yaml"],
            "revision": data["revision"]}
    assert _post(base, endpoint, {**edit, "yaml": "root_link_name: new_shared"})[0] == 200
    assert _post(base, endpoint, edit)[0] == 409
    assert _served_urdf(base).find("./link[@name='closed_base']") is not None


def test_editor_root_pose_uses_effective_values(server):  # noqa: F811
    base, pkg = server
    path = _fixture(pkg, "Closed")
    cfg = yaml.safe_load(path.read_text(encoding="utf-8"))
    cfg["root_xyz"] = [0.1, 0.2, 0.3]
    cfg["configurations"]["Closed"]["root_rpy"] = [0.2, 0.3, 0.4]
    path.write_text(yaml.safe_dump(cfg), encoding="utf-8")
    build(str(pkg))
    pose = _get_json(base, "/api/root_pose")
    assert pose["xyz"] == [0.1, 0.2, 0.3]
    assert pose["rpy"] == [0.2, 0.3, 0.4]


def test_quick_edit_preserves_inactive_joint_list(server):  # noqa: F811
    base, pkg = server
    path = pkg / "fingertip.joints.yaml"
    original = path.read_text(encoding="utf-8")
    _fixture(pkg, "Open")
    shared = yaml.safe_load(original)
    closed = yaml.safe_dump({"configurations": {"Closed": {"joints": shared["joints"]}}},
                            sort_keys=False)
    path.write_text(original + "\n" + closed, encoding="utf-8")
    limits = {"limits": [{"child": "fingertip_back_1", "lower": -0.5, "upper": 0.75}]}
    assert _post(base, "/api/set_limits", limits)[0] == 200
    saved = path.read_text(encoding="utf-8")
    assert saved.endswith(closed)
    assert next(j for j in yaml.safe_load(saved)["joints"]
                if j["child"] == "fingertip_back_1")["upper"] == 0.75
    graph = pkg / "graph.json"
    data = json.loads(graph.read_text(encoding="utf-8"))
    graph.write_text(json.dumps({**data, "configuration": "Closed"}), encoding="utf-8")
    assert _post(base, "/api/set_limits", limits)[0] == 409
    assert path.read_text(encoding="utf-8") == saved


TIP = "fingertip_back_1"
ENDPOINT = "/api/joint_config"


def _setup_review(pkg, override, active="Closed", shared=None):
    graph = pkg / "graph.json"
    data = json.loads(graph.read_text(encoding="utf-8"))
    data.update(configuration=active, configurations=["Open", "Closed"])
    graph.write_text(json.dumps(data), encoding="utf-8")
    path = pkg / "fingertip.joints.yaml"
    text = path.read_text(encoding="utf-8")
    if shared:
        text += "\n" + yaml.safe_dump(shared, sort_keys=False)
    if override is not None:
        text += "\n" + yaml.safe_dump({"configurations": {active: override}}, sort_keys=False)
    path.write_text(text, encoding="utf-8")
    build(str(pkg), config_path=str(path))
    return path


def _links(base):
    return [x.get("name") for x in _served_urdf(base).findall("link")]


def test_color_with_override_link_name(server):  # noqa: F811
    base, pkg = server
    path = _setup_review(pkg, {"link_names": {TIP: "closed_tip"}})
    assert "closed_tip" in _links(base)
    status, reply = _post(base, "/api/set_color", {"link": "closed_tip", "color": "#ff0000"})
    assert status == 200
    assert reply["link"] == TIP
    assert yaml.safe_load(path.read_text())["colors"] == {TIP: "#ff0000"}


def test_frame_only_with_override_link_name(server):  # noqa: F811
    base, pkg = server
    path = _setup_review(pkg, {"link_names": {TIP: "closed_tip"}})
    status, reply = _post(base, "/api/set_frame_only", {"link": "closed_tip", "on": True})
    assert status == 200
    assert yaml.safe_load(path.read_text()).get("frame_only") == [TIP]


def test_mass_with_override_link_name(server):  # noqa: F811
    base, pkg = server
    path = _setup_review(pkg, {"link_names": {TIP: "closed_tip"}})
    status, reply = _post(base, "/api/set_masses", {"link": "closed_tip", "mass": 0.5})
    assert status == 200
    mass = _served_urdf(base).find("./link[@name='closed_tip']/inertial/mass").get("value")
    assert yaml.safe_load(path.read_text())["masses"] == {TIP: 0.5}
    assert abs(float(mass) - 0.5) < 1e-9


def test_unrelated_override_allows_quick_limits(server):  # noqa: F811
    base, pkg = server
    _setup_review(pkg, {"root_link_name": "closed_base"})
    status, reply = _post(base, "/api/set_limits",
                          {"limits": [{"child": TIP, "lower": -0.5, "upper": 0.5}]})
    assert reply.get("applied") == [TIP]
    assert status == 200


def test_collision_edit_with_override_link_name(server):  # noqa: F811
    base, pkg = server
    path = _setup_review(pkg, {"link_names": {TIP: "closed_tip"}})
    status, reply = _post(base, "/api/set_collision",
                          {"link": "closed_tip", "entry": {"mode": "none"}})
    assert status == 200
    assert reply["key"] == TIP
    assert yaml.safe_load(path.read_text())["collision"] == {TIP: {"mode": "none"}}
    assert "closed_tip" in _get_json(base, "/api/collision_config")["links"]


def test_target_override_edit_preserves_yaml_comments(server):  # noqa: F811
    base, pkg = server
    path = _setup_review(pkg, None)
    inactive = "  Open:\n    # keep this note\n    root_link_name: open_base\n"
    path.write_text(path.read_text(encoding="utf-8") + "\nconfigurations:\n" + inactive
                    + "  Closed:\n    root_link_name: stale_base\n", encoding="utf-8")
    text = "# keep my edited note\nroot_link_name: closed_base\n"
    assert _post(base, ENDPOINT, {
        "configuration": "Closed", "scope": "override", "yaml": text,
    })[0] == 200
    assert inactive in path.read_text(encoding="utf-8")
    assert _get_json(base, ENDPOINT)["override_yaml"] == text


def test_other_link_color_override_does_not_block_quick_edit(server):  # noqa: F811
    base, pkg = server
    path = _setup_review(pkg, {"link_names": {TIP: "closed_tip"},
                               "colors": {"fingertip_front_2": "#00ff00"}})
    status, _ = _post(base, "/api/set_color", {"link": "closed_tip", "color": "#ff0000"})
    assert status == 200
    assert yaml.safe_load(path.read_text())["colors"] == {TIP: "#ff0000"}
    assert _post(base, "/api/set_color",
                 {"link": "fingertip_front_2", "color": "#ffffff"})[0] == 409


def test_reassign_keeps_section_text(server):  # noqa: F811
    base, pkg = server
    path = _setup_review(pkg, None)
    path.write_text(path.read_text(encoding="utf-8")
                    + "\nconfigurations:\n  Old:\n    # reassignment note\n"
                    "    root_link_name: reassigned_base\n", encoding="utf-8")
    assert _post(base, ENDPOINT, {"from": "Old", "to": "Closed"})[0] == 200
    assert _get_json(base, ENDPOINT)["override_yaml"] == (
        "# reassignment note\nroot_link_name: reassigned_base\n")


def test_edit_flow_override_keeps_wrapper_comment(server):  # noqa: F811
    base, pkg = server
    path = _setup_review(pkg, None)
    path.write_text(path.read_text(encoding="utf-8")
                    + "\nconfigurations: {Closed: {root_link_name: stale_base}}  # keep wrapper\n",
                    encoding="utf-8")
    assert _post(base, ENDPOINT, {
        "configuration": "Closed", "scope": "override", "yaml": "root_link_name: edited_base",
    })[0] == 200
    assert "# keep wrapper" in path.read_text(encoding="utf-8")


def test_edit_comments_only_override_keeps_text(server):  # noqa: F811
    base, pkg = server
    _setup_review(pkg, {"root_link_name": "stale_base"})
    text = "# restore root_link_name later\n"
    assert _post(base, ENDPOINT, {
        "configuration": "Closed", "scope": "override", "yaml": text,
    })[0] == 200
    data = _get_json(base, ENDPOINT)
    assert data["override"] == {}
    assert data["override_yaml"] == text


def test_edit_keeps_inactive_layer_aliases_to_shared_settings(server):  # noqa: F811
    base, pkg = server
    path = _setup_review(pkg, None)
    shared = "colors: &shared_colors {fingertip_back_1: '#ff0000'}\n"
    inactive = "  Open:\n    # inherited color\n    colors: *shared_colors\n"
    path.write_text(path.read_text(encoding="utf-8") + "\n" + shared + "configurations:\n"
                    + inactive + "  Closed:\n    root_link_name: stale_base\n", encoding="utf-8")
    assert _post(base, ENDPOINT, {
        "configuration": "Closed", "scope": "override", "yaml": "root_link_name: edited_base",
    })[0] == 200
    assert inactive in path.read_text(encoding="utf-8")


def test_active_layer_can_edit_settings_referencing_shared_anchors(server):  # noqa: F811
    base, pkg = server
    path = _setup_review(pkg, None)
    original = path.read_text(encoding="utf-8") + (
        "\ncolors: &shared_colors {fingertip_back_1: '#ff0000'}\n"
        "configurations:\n  Closed:\n    # keep the shared anchor\n"
        "    colors: *shared_colors\n    root_link_name: closed_base\n")
    path.write_text(original, encoding="utf-8")
    overlay = _get_json(base, ENDPOINT)["override_yaml"]
    assert overlay == "# keep the shared anchor\ncolors: *shared_colors\nroot_link_name: closed_base\n"
    assert _post(base, ENDPOINT, {
        "configuration": "Closed", "scope": "override",
        "yaml": overlay.replace("closed_base", "edited_base"),
    })[0] == 200
    assert "    # keep the shared anchor\n    colors: *shared_colors\n" in path.read_text(encoding="utf-8")



