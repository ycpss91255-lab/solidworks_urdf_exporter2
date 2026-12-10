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
