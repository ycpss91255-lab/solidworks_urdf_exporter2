"""Rebuild after editing ROS 2 package mounts while preserving the CAD URDF."""

from hashlib import sha256

import pytest
import yaml
from test_expand import _get_json, _post_json, _server, make_graph
from test_golden_cad_pipeline import without_link_key_stamps
from test_variant_editor_export import _zip

from sw2robot.exporter.export import build

# Baseline eefee9f2302d52c2f1803edd0e6df86eb21776a7 for make_graph().
# ZIP member names and bytes are stable. ZIP entry timestamps vary per request.
MAIN_CAD_URDF = "a9b653aa0acbfd53a5cd90f2650a50bcec63d137f4be3a7ab70cbe2e0a632d23"
MAIN_ROS1_PAYLOAD = "aabd2c31f98b0a8fc9d35341a32dc20a14b85a315fda09a524a8fe87ac4b5315"
# Baseline at 26f5874 with both robot macro files excluded.
ROS2_MACRO = "t_description/urdf/t_description.urdf.xacro"
MAIN_ROS2_OTHER_FILES = "bd1172184b988a936d2ed8646a9daf2aa3958395e6fdc5d9dc6697dc86381d1a"


def _payload_sha256(base, query, *, compare_main_ros2=False):
    digest = sha256()
    with _zip(base, query) as archive:
        for name in sorted(archive.namelist()):
            if compare_main_ros2 and name == ROS2_MACRO:
                continue
            content = archive.read(name)
            if name.endswith((".urdf", ".urdf.xacro")):
                content = without_link_key_stamps(content)
            if compare_main_ros2 and name == "t_description/launch/display.launch.py":
                # #571 makes both generated launch readers locale-independent.
                reader = b'open(urdf, encoding="utf-8")'
                assert content.count(reader) == 1
                content = content.replace(reader, b"open(urdf)")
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


@pytest.mark.parametrize("custom", [False, True], ids=["standard", "custom-entry"])
def test_edit_installed_subassembly_package(tmp_path, monkeypatch, custom):
    prefix = tmp_path / "installed"
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(prefix))
    package = "servo_description"
    share = prefix / "share"
    marker = share / "ament_index/resource_index/packages" / package
    marker.parent.mkdir(parents=True)
    marker.touch()
    urdf = share / package / "urdf"
    urdf.mkdir(parents=True)
    stem, macro = ("servo-model", "servo_model") if custom else (package, package)
    (urdf / f"{stem}.urdf.xacro").write_text(
        '<robot xmlns:xacro="http://ros.org/wiki/xacro">'
        f'<xacro:macro name="{macro}" params="mount_joint:=0"/></robot>', encoding="utf-8")
    entry = {"urdf_stem": stem, "macro": macro} if custom else {}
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
        assert b"arm_" in ros2.read(ROS2_MACRO)
        ros_package = config.parent.parent / "t_description"
        module = config.parent.parent / ROS2_MACRO
        assert package.encode() in (ros_package / "package.xml").read_bytes()
        assert b"arm_" in module.read_bytes()
        module.unlink()
        assert _post_json(base, "/api/ros2_package", {}) == (
            200, {"enabled": True, "up_to_date": True})
        assert b"arm_" in module.read_bytes()
        assert "does not match" in data["instances"][0]["mount"]["diagnostic"]
        assert yaml.safe_load(config.read_text())["packages"] == {
            "servo-1": {"package": package, "prefix": "arm_", **entry},
        }
        assert config.read_text().startswith("# Keep this\nbase: plate-1\n")
        code, data = _post_json(base, path, {"name": "servo-1", "package": package})
        assert code == 200, data
        assert data["instances"][0]["mount"]["automatic_prefix"] is True
        assert data["instances"][0]["mount"]["prefix"] == "servo_1_"
        assert yaml.safe_load(config.read_text())["packages"] == {
            "servo-1": {"package": package, **entry} if custom else package,
        }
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
        if custom:
            code, data = _post_json(base, path, body)
            assert code == 200, data
            assert yaml.safe_load(config.read_text())["packages"] == {
                "servo-1": {"package": package, "prefix": "arm_", **entry},
            }
            assert f"/urdf/{stem}.urdf.xacro".encode() in module.read_bytes()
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
