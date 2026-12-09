"""Rebuild after editing ROS 2 package mounts while preserving the CAD URDF."""

import yaml
from test_expand import _get_json, _post_json, _server, make_graph
from test_variant_editor_export import _zip

from sw2robot.exporter.export import build


def test_edit_installed_subassembly_package(tmp_path, monkeypatch):
    prefix = tmp_path / "installed"
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(prefix))
    package = "servo_description"
    share = prefix / "share"
    marker = share / "ament_index/resource_index/packages" / package
    marker.parent.mkdir(parents=True)
    marker.touch()
    urdf = share / package / "urdf"
    urdf.mkdir(parents=True)
    (urdf / f"{package}.module.xacro").touch()
    revision = urdf / "sw2robot_revision.json"
    revision.write_text('{"version": 1, "graph_sha256": "' + "0" * 64 + '"}')

    with _server(tmp_path / "model", make_graph(), "# Keep this\nbase: plate-1\n") as (
        base, config,
    ):
        path = "/api/subassembly_packages"
        _, data = _get_json(base, path)
        assert data["installed"] == [package]
        assert data["instances"] == [{"name": "servo-1", "mount": None}]
        exported = config.parent / "urdf/t.urdf"
        build(str(config.parent), config_path=str(config), check_geometry=False)
        original = exported.read_bytes()
        default_urdf = "t_description/urdf/t_description.urdf"
        default_export = _zip(base, "ack=1").read(default_urdf)
        exported.unlink()
        body = {"name": "servo-1", "package": package, "prefix": "arm_"}
        code, data = _post_json(base, path, body)
        assert code == 200, data
        assert data["rebuilt"] is True
        assert exported.read_bytes() == original
        assert _zip(base, "ack=1").read(default_urdf) == default_export
        ros2 = _zip(base, "ros=2&ack=1")
        assert package.encode() in ros2.read("t_description/package.xml")
        assert b"arm_" in ros2.read("t_description/urdf/t_description.module.xacro")
        assert "does not match" in data["instances"][0]["mount"]["diagnostic"]
        assert yaml.safe_load(config.read_text())["packages"] == {
            "servo-1": {"package": package, "prefix": "arm_"},
        }
        assert config.read_text().startswith("# Keep this\nbase: plate-1\n")
        code, data = _post_json(base, path, {"name": "servo-1", "package": package})
        assert code == 200, data
        assert data["instances"][0]["mount"]["automatic_prefix"] is True
        assert data["instances"][0]["mount"]["prefix"] == "servo_1_"
        assert yaml.safe_load(config.read_text())["packages"] == {"servo-1": package}
        code, data = _post_json(base, path, {**body, "prefix": ""})
        assert code == 200, data
        assert data["instances"][0]["mount"]["prefix"] == ""
        assert data["instances"][0]["mount"]["automatic_prefix"] is False
        exported.unlink()
        code, data = _post_json(base, path, {**body, "prefix": ""})
        assert code == 200, data
        assert data["changed"] is False
        assert data["rebuilt"] is True
        assert exported.read_bytes() == original
        marker.unlink()
        _, data = _get_json(base, path)
        assert data["installed"] == []
        assert "not installed" in data["instances"][0]["mount"]["diagnostic"]
        original_config = config.read_bytes()
        code, error = _post_json(base, path, {**body, "prefix": "has spaces"})
        assert code == 400
        assert "invalid prefix" in error["error"]
        assert config.read_bytes() == original_config
        code, data = _post_json(base, path, {"name": "servo-1", "package": ""})
        assert code == 200, data
        assert data["instances"][0]["mount"] is None
        assert config.read_text() == "# Keep this\nbase: plate-1\n"
        assert exported.read_bytes() == original


def test_clear_stale_package_mount(tmp_path, monkeypatch):
    monkeypatch.delenv("AMENT_PREFIX_PATH", raising=False)
    text = "base: plate-1\npackages: {removed-1: missing_description}\n"
    with _server(tmp_path, make_graph(), text) as (base, config):
        path = "/api/subassembly_packages"
        _, data = _get_json(base, path)
        assert "unknown subassembly instance" in data["instances"][0]["mount"]["diagnostic"]
        code, data = _post_json(base, path, {"name": "removed-1", "package": ""})
        assert code == 200, data
        assert data["instances"] == [{"name": "servo-1", "mount": None}]
        assert config.read_text() == "base: plate-1\n"
