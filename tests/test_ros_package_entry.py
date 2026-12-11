"""Round-trip generated package entry points without a ROS installation."""

import numpy as np
from lxml import etree
from scipy.spatial.transform import Rotation

from sw2robot.exporter.geometry import urdf_link_world_poses, urdf_origin_matrix
from sw2robot.exporter.package_mounts import PackageMount
from sw2robot.exporter.package_revision import installed_module_packages, package_revision_diagnostic
from sw2robot.exporter.ros_export import _has_nested_ros_description, _ros2_control_files
from sw2robot.exporter.state import GraphState


def test_main_entry_is_discovered(tmp_path, monkeypatch):
    package = "child_description"
    source = '<robot name="child"><link name="base_link"/></robot>'
    for arc, data in _ros2_control_files(source, etree.fromstring(source), package, "child"):
        path = tmp_path / "share" / arc
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)
    folder = tmp_path / "share" / package
    (folder / "package.xml").touch()
    (folder / "urdf" / f"{package}.module.xacro").unlink(missing_ok=True)
    marker = tmp_path / "share/ament_index/resource_index/packages" / package
    marker.parent.mkdir(parents=True)
    marker.touch()
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(tmp_path))
    assert _has_nested_ros_description(tmp_path)
    assert installed_module_packages() == [package]
    graph = GraphState(robot_name="parent")
    assert "revision metadata" in package_revision_diagnostic(graph, "child", "child", package)


def test_nested_package_mount_keeps_root_frames(tmp_path, monkeypatch):
    from xacro import process_file, substitution_args

    def generate(package, body, mounts=(), axis=None):
        source = f'<robot name="{package}">{body}</robot>'
        files = dict(_ros2_control_files(
            source, etree.fromstring(source), package, package, package_mounts=mounts,
            up_axis=axis, cad_root="base_link"))
        for arc, data in files.items():
            path = tmp_path / "share" / arc
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(data)
        marker = tmp_path / "share/ament_index/resource_index/packages" / package
        marker.parent.mkdir(parents=True, exist_ok=True)
        marker.touch()
        return files

    def joint(child, xyz):
        return (f'<joint name="attach" type="fixed"><parent link="base_link"/>'
                f'<child link="{child}"/><origin xyz="{xyz}" rpy="0 0 0"/></joint>')

    def mount(package):
        return PackageMount(package, package + "_", "attach", {"placeholder"}, set(),
                            {"placeholder": package + "_base_link"})

    monkeypatch.setenv("AMENT_PREFIX_PATH", str(tmp_path))
    monkeypatch.setattr(substitution_args, "_eval_find", lambda pkg: str(tmp_path / "share" / pkg))
    generate("leaf", '<link name="base_link"><visual><geometry>'
             '<mesh filename="package://leaf/mesh.stl"/></geometry></visual></link>')
    generate("child", '<link name="base_link"/><link name="placeholder"/>'
             + joint("placeholder", "0 1 2"), [mount("leaf")], "y")
    files = generate("host", '<link name="base_link"/><link name="placeholder"/>'
                     + joint("placeholder", "1 2 3"), [mount("child")], "z")
    directory = tmp_path / "share/host/urdf"
    robot = etree.fromstring(process_file(str(directory / "host_control.urdf.xacro")).toxml())
    poses = urdf_link_world_poses(robot)
    # Non-CAD-root mounts request y. Override the direct call to request z
    # from the Y-native child, while preserving its root link's mount pose.
    entry = tmp_path / "override.xacro"
    entry.write_text(
        '<robot xmlns:xacro="http://ros.org/wiki/xacro" name="host">'
        '<xacro:include filename="share/child/urdf/child.urdf.xacro"/>'
        '<link name="world"/><xacro:child parent_link="world" prefix="child_" '
        'xyz="1 2 3" up_axis="z" mount_joint="true"/></robot>', encoding="utf-8")
    reframed = etree.fromstring(process_file(str(entry)).toxml())
    changed = urdf_link_world_poses(reframed)
    np.testing.assert_array_equal(changed["child_base_link"], poses["child_base_link"])
    leaf = "child_leaf_base_link"
    expected = np.eye(4)
    expected[:3, :3] = Rotation.from_euler("x", 90, degrees=True).as_matrix()
    expected[:3, 3] = [1, 0, 4]
    visual = reframed.find(f"link[@name='{leaf}']/visual")
    for actual in (changed[leaf], changed[leaf] @ urdf_origin_matrix(visual.find("origin"))):
        assert 1000 * np.linalg.norm(actual[:3, 3] - expected[:3, 3]) <= 1e-6
        error = Rotation.from_matrix(actual[:3, :3].T @ expected[:3, :3])
        assert np.degrees(error.magnitude()) <= 1e-6
    assert not any(name.endswith((".module.xacro", ".display.xacro")) for name in files)
