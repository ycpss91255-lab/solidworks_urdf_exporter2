"""Rebuild after editing ROS 2 package mounts while preserving the CAD URDF."""

from hashlib import sha256

import yaml
from test_expand import _get_json, _post_json, _server, make_graph
from test_golden_cad_pipeline import without_link_key_stamps
from test_variant_editor_export import _zip

from sw2robot.exporter.export import build

# Baseline eefee9f2302d52c2f1803edd0e6df86eb21776a7 for make_graph().
# ZIP member names and bytes are stable. ZIP entry timestamps vary per request.
MAIN_CAD_URDF = "a9b653aa0acbfd53a5cd90f2650a50bcec63d137f4be3a7ab70cbe2e0a632d23"
MAIN_ROS1_PAYLOAD = "aabd2c31f98b0a8fc9d35341a32dc20a14b85a315fda09a524a8fe87ac4b5315"
# The reusable module intentionally carries mount-axis support.
ROS2_MODULE = "t_description/urdf/t_description.module.xacro"
# Includes the headless display launch and its joint_state_publisher dependency.
MAIN_ROS2_OTHER_FILES = "29ea8784190e9f75c704d06c8f52264f1cf25f0e31afffe49c355b22061f54e2"


def _payload_sha256(base, query, *, compare_main_ros2=False):
    digest = sha256()
    with _zip(base, query) as archive:
        for name in sorted(archive.namelist()):
            if compare_main_ros2 and name == ROS2_MODULE:
                continue
            content = archive.read(name)
            if name.endswith((".urdf", ".urdf.xacro")):
                content = without_link_key_stamps(content)
            if compare_main_ros2 and name == "t_description/launch/gz_sim.launch.py":
                # Compare the rest of the launch with main while also checking
                # that the exported callback includes the shutdown guard.
                callback = b"        def _on_spawner_exit(event, context):\n"
                guarded = callback + b"            if context.is_shutdown:\n                return []\n"
                assert content.count(guarded) == 1
                content = content.replace(guarded, callback, 1)
            if name == "t_description/CMakeLists.txt":
                # This fixture has no mesh files. Account for the removed
                # directory when comparing all other bytes with main.
                assert not any(path.startswith("t_description/meshes/")
                               for path in archive.namelist())
                suffix = b" launch rviz config" if "ros=2" in query else b""
                install = b"install(DIRECTORY urdf" + suffix + b"\n"
                assert install in content
                content = content.replace(install, b"install(DIRECTORY urdf meshes"
                                          + suffix + b"\n", 1)
            digest.update(name.encode() + b"\0" + len(content).to_bytes(8, "big") + content)
    return digest.hexdigest()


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
        build(str(config.parent), config_path=str(config), check_geometry=False,
              ros_pkg=True, ros_version=2)
        assert sha256(without_link_key_stamps(exported.read_bytes())).hexdigest() == MAIN_CAD_URDF
        assert _payload_sha256(base, "ack=1") == MAIN_ROS1_PAYLOAD
        assert (_payload_sha256(base, "ros=2&ack=1", compare_main_ros2=True)
                == MAIN_ROS2_OTHER_FILES)
        original_ros2 = _payload_sha256(base, "ros=2&ack=1")
        exported.unlink()
        body = {"name": "servo-1", "package": package, "prefix": "arm_"}
        code, data = _post_json(base, path, body)
        assert code == 200, data
        assert data["rebuilt"] is True
        assert sha256(without_link_key_stamps(exported.read_bytes())).hexdigest() == MAIN_CAD_URDF
        assert _payload_sha256(base, "ack=1") == MAIN_ROS1_PAYLOAD
        ros2 = _zip(base, "ros=2&ack=1")
        assert package.encode() in ros2.read("t_description/package.xml")
        assert b"arm_" in ros2.read(ROS2_MODULE)
        ros_package = config.parent.parent / "t_description"
        module = config.parent.parent / ROS2_MODULE
        assert package.encode() in (ros_package / "package.xml").read_bytes()
        assert b"arm_" in module.read_bytes()
        module.unlink()
        assert _post_json(base, "/api/ros2_package", {}) == (
            200, {"enabled": True, "up_to_date": True})
        assert b"arm_" in module.read_bytes()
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
        assert sha256(without_link_key_stamps(exported.read_bytes())).hexdigest() == MAIN_CAD_URDF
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
        assert sha256(without_link_key_stamps(exported.read_bytes())).hexdigest() == MAIN_CAD_URDF
        assert _payload_sha256(base, "ros=2&ack=1") == original_ros2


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
