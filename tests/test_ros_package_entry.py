"""Round-trip generated package entry points without a ROS installation."""

import numpy as np
import pytest
from lxml import etree
from scipy.spatial.transform import Rotation

from sw2robot.exporter.geometry import urdf_link_world_poses, urdf_origin_matrix
from sw2robot.exporter.package_mounts import PackageMount
from sw2robot.exporter.package_revision import (
    installed_module_packages,
    package_revision_diagnostic,
)
from sw2robot.exporter.ros_export import (
    _has_nested_ros_description,
    _ros2_control_files,
    write_ros_description_files,
)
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
    graph = GraphState(robot_name="parent", source_assembly="parent.SLDASM")
    assert "revision metadata" in package_revision_diagnostic(graph, "child", "child", package)


def test_default_expansion_keeps_comments_and_optional_origins(tmp_path):
    from xacro import process_file

    source = """
        <robot name="child">
          <link name="base_link">
            <visual><!-- original visual -->
              <origin xyz="1 2 3"/><geometry><box size="1 1 1"/></geometry>
            </visual>
            <collision><!-- original collision -->
              <geometry><box size="1 1 1"/></geometry>
            </collision>
          </link>
        </robot>
    """
    macro = tmp_path / "child.urdf.xacro"
    entry = tmp_path / "standalone.xacro"
    entry.write_text(
        '<robot name="standalone" xmlns:xacro="http://ros.org/wiki/xacro">'
        '<xacro:include filename="child.urdf.xacro"/><link name="world"/><xacro:child/></robot>',
        encoding="utf-8")
    expansions = []
    for axis in (None, "z"):
        files = dict(_ros2_control_files(
            source, etree.fromstring(source), "child", "child", up_axis=axis))
        macro.write_bytes(files["child/urdf/child.urdf.xacro"])
        expansions.append(process_file(str(entry)).documentElement.toxml())
    assert expansions[0] == expansions[1]
    entry.write_text(entry.read_text(encoding="utf-8").replace(
        "<xacro:child/>", '<xacro:child up_axis="y"/>'), encoding="utf-8")
    reframed = etree.fromstring(process_file(str(entry)).toxml())
    root = reframed.find("link[@name='base_link']")
    assert root.find("visual/origin").get("xyz") == "1 3 -2"
    assert root.find("collision/origin") is not None


def test_reexport_removes_owned_legacy_xacros(tmp_path):
    source = tmp_path / "source"
    source.mkdir()
    output = tmp_path / "output"
    package = "child_description"
    legacy = [
        (f"{package}/urdf/{package}.module.xacro", b"<robot/>"),
        (f"{package}/urdf/{package}.display.xacro", b"<robot/>"),
    ]
    write_ros_description_files(source, output, package, legacy, ros_version=2)
    robot = '<robot name="child"><link name="base_link"/></robot>'
    files = _ros2_control_files(robot, etree.fromstring(robot), package, package)
    write_ros_description_files(source, output, package, files, ros_version=2)
    assert all(not (output / name).exists() for name, _ in legacy)
    assert (output / package / "urdf" / f"{package}.urdf.xacro").is_file()


@pytest.mark.parametrize("legacy_leaf", [False, True])
@pytest.mark.parametrize("sourced", [False, True], ids=["unsourced", "sourced"])
@pytest.mark.parametrize("rgba", [None, "0.2 0.4 0.6 0.5"])
def test_nested_package_mount_keeps_root_frames(tmp_path, monkeypatch, legacy_leaf, sourced, capsys, rgba):
    from xacro import process_file, substitution_args

    def generate(package, body, mounts=(), axis=None, cad_root="base_link"):
        source = f'<robot name="{package}">{body}</robot>'
        files = dict(_ros2_control_files(
            source, etree.fromstring(source), package, package, package_mounts=mounts,
            up_axis=axis, cad_root=cad_root))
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

    monkeypatch.setenv("AMENT_PREFIX_PATH", str(tmp_path) if sourced else "")
    monkeypatch.setattr(substitution_args, "_eval_find", lambda pkg: str(tmp_path / "share" / pkg))
    base = ('<link name="base_link"><visual><geometry>'
            '<mesh filename="package://leaf/mesh.stl"/></geometry></visual></link>')
    generate("leaf", base)
    if legacy_leaf:
        folder = tmp_path / "share/leaf/urdf"
        (folder / "leaf.urdf.xacro").unlink()
        (folder / "leaf.module.xacro").write_text(
            '<robot xmlns:xacro="http://ros.org/wiki/xacro" name="leaf">'
            '<xacro:macro name="leaf_module" params="parent prefix *origin">'
            '<joint name="${prefix}mount_joint" type="fixed"><parent link="${parent}"/>'
            '<child link="${prefix}base_link"/><xacro:insert_block name="origin"/></joint>'
            + base.replace('name="base_link"', 'name="${prefix}base_link"')
            + '</xacro:macro></robot>', encoding="utf-8")
    elif not sourced:
        # An incremental install can leave a stale legacy module beside the main entry.
        (tmp_path / "share/leaf/urdf/leaf.module.xacro").write_text(
            '<robot xmlns:xacro="http://ros.org/wiki/xacro">'
            '<xacro:macro name="leaf_module" params="parent prefix *origin">'
            '<link name="stale"/></xacro:macro></robot>', encoding="utf-8")
    generate("child", '<link name="base_link"/><link name="placeholder"/>'
             + joint("placeholder", "0 1 2"), [mount("leaf")], "y")
    outer = mount("child")
    outer.rgba = rgba
    files = generate("host", '<link name="base_link"/><link name="placeholder"/>'
                     + joint("placeholder", "1 2 3"), [outer], "z", "placeholder")
    directory = tmp_path / "share/host/urdf"
    robot = etree.fromstring(process_file(str(directory / "host_control.urdf.xacro")).toxml())
    poses = urdf_link_world_poses(robot)
    assert set(poses) == {"world", "base_link", "child_base_link", "child_leaf_base_link"}
    assert {joint.get("name"): (joint.find("parent").get("link"), joint.find("child").get("link"))
            for joint in robot.findall("joint")} == {
        "world_to_base_link_joint": ("world", "base_link"),
        "child_mount_joint": ("base_link", "child_base_link"),
        "child_leaf_mount_joint": ("child_base_link", "child_leaf_base_link"),
    }
    child_pose = np.eye(4)
    child_pose[:3, 3] = [1, 2, 3]
    leaf_pose = np.eye(4)
    leaf_pose[:3, :3] = Rotation.from_euler("x", 90, degrees=True).as_matrix()
    leaf_pose[:3, 3] = [1, 0, 4]
    visual = robot.find("link[@name='child_leaf_base_link']/visual")
    if legacy_leaf or not rgba:
        assert visual.find("material") is None
        assert ("keeping child materials" in capsys.readouterr().err) == bool(rgba)
    else:
        assert visual.find("material/color").get("rgba") == outer.rgba
    visual_pose = poses["child_leaf_base_link"] @ urdf_origin_matrix(visual.find("origin"))
    for actual, expected in ((poses["child_base_link"], child_pose),
                             (poses["child_leaf_base_link"], leaf_pose),
                             (visual_pose, leaf_pose)):
        assert 1000 * np.linalg.norm(actual[:3, 3] - expected[:3, 3]) <= 1e-6
        error = Rotation.from_matrix(actual[:3, :3].T @ expected[:3, :3])
        assert np.degrees(error.magnitude()) <= 1e-6
    assert not any(name.endswith((".module.xacro", ".display.xacro")) for name in files)
