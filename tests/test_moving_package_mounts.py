"""Moving package boundaries on the official ROS arm."""
from pathlib import Path

import numpy as np
import pytest
from lxml import etree
from scipy.spatial.transform import Rotation
from xacro import process_file, substitution_args

from sw2robot.exporter.geometry import urdf_origin_matrix
from sw2robot.exporter.model import build_model
from sw2robot.exporter.package_mounts import (
    check_package_loop_closures,
    extract_package_mounts,
)
from sw2robot.exporter.ros_export import build_ros_description
from sw2robot.exporter.state import GraphState
from sw2robot.exporter.urdf_writer import write_urdf


def _install(folder, name, **options):
    for arc, data in build_ros_description(folder, name, ros_version=2, **options):
        path = folder / arc
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)


def _pose(robot, link, name, q):
    incoming = {j.find("child").get("link"): j for j in robot.findall("joint")}
    pose = np.eye(4)
    while link in incoming:
        joint = incoming.pop(link)
        if joint.get("name") == name:
            axis = np.fromstring(joint.find("axis").get("xyz"), sep=" ")
            motion = np.eye(4)
            if joint.get("type") == "revolute":
                motion[:3, :3] = Rotation.from_rotvec(axis * q).as_matrix()
            else:
                motion[:3, 3] = axis * q
            pose = motion @ pose
        pose = urdf_origin_matrix(joint.find("origin")) @ pose
        link = joint.find("parent").get("link")
    return pose


@pytest.mark.parametrize("kind,frame", [
    ("revolute", "plain"), ("prismatic", "plain"),
    ("revolute", "root_pose"), ("prismatic", "root_pose"),
    ("prismatic", "world"), ("prismatic", "world_no_origin"),
])
def test_arm_moving_package(tmp_path, monkeypatch, kind, frame):
    graph = GraphState.load(Path(__file__).parent / "fixtures/ros_examples/ORIGINAL_3_DOF_ARM/graph.json")
    tip = next(c for c in graph.components if c.name == "Arm_link-3")
    mate = next(m for m in graph.limit_joints if tip.name in (m.a, m.b))
    if kind == "prismatic":
        # Synthetic slider on the same occurrence, with an offset anchor.
        mate.type = kind
        mate.lower, mate.upper = -0.04, 0.12
        mate.axis_point = [0.01, -0.03, 0.08]
    for component in graph.components:
        if component is not tip:
            component.mesh_file = None
    graph.save(tmp_path / "graph.json")
    config = {"base": "Arm_base-1", "sw2urdf_config": "off", "no_expand": ["Arm_link"]}
    model = build_model(graph, config=config)
    path = tmp_path / "urdf/parent.urdf"
    write_urdf(model, str(path))
    flat = etree.parse(str(path)).getroot()
    source = next(j for j in flat.findall("joint") if j.find("child").get("link") == tip.link_name)
    assert source.get("type") == kind
    offset = urdf_origin_matrix(flat.find(f"link[@name='{tip.link_name}']/visual/origin"))

    # A child with an off-axis reference frame makes lost rotations visible.
    child = tmp_path / "share"
    (child / "urdf").mkdir(parents=True)
    (child / "urdf/module.urdf").write_text(
        '<robot name="module"><link name="base_link"/><link name="probe"/>'
        '<joint name="tip" type="fixed"><parent link="base_link"/><child link="probe"/>'
        '<origin xyz="0.13 0.02 -0.04"/></joint></robot>', encoding="utf-8")
    has_world = frame in ("world", "world_no_origin")
    if has_world:
        # Default world_link output keeps the base pose below the moving mount.
        tree = etree.parse(str(child / "urdf/module.urdf"))
        etree.SubElement(tree.getroot(), "link", name="world")
        joint = etree.SubElement(tree.getroot(), "joint", name="world_to_base", type="fixed")
        etree.SubElement(joint, "parent", link="world")
        etree.SubElement(joint, "child", link="base_link")
        # An omitted origin must leave the world-to-base transform at identity.
        if frame == "world":
            pose = etree.SubElement(joint, "origin", xyz="0.03 -0.07 0.05", rpy="0.2 0.1 -0.3")
            offset = offset @ urdf_origin_matrix(pose)
        tree.write(str(child / "urdf/module.urdf"))
    _install(child, "module", zero_origins=False)
    if frame == "root_pose":
        # A child base away from the occurrence must follow the moving pivot.
        path = child / "module_description/urdf/module_description.urdf.xacro"
        tree = etree.parse(str(path))
        macro = tree.find("{*}macro")
        pose = etree.Element("origin", xyz="0.03 -0.07 0.05", rpy="0.2 0.1 -0.3")
        etree.SubElement(macro, "{http://ros.org/wiki/xacro}property",
                         name="sw2robot_package_root_pose", value=pose.get("xyz") + " " + pose.get("rpy"))
        tree.write(str(path))
        offset = offset @ urdf_origin_matrix(pose)
    marker = child / "ament_index/resource_index/packages/module_description"
    marker.parent.mkdir(parents=True)
    marker.touch()
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(tmp_path))
    monkeypatch.setattr(substitution_args, "_eval_find", lambda package: str(child / package))
    _install(tmp_path, "parent", packages={tip.name: {"package": "module_description", "prefix": "end_"}})
    entry = tmp_path / "parent_description/urdf/parent_description_control.urdf.xacro"
    robot = etree.fromstring(process_file(str(entry)).toxml())
    name = source.get("name").lower()
    actual = robot.find(f"joint[@name='{name}']")
    assert actual.get("type") == kind
    assert actual.find("axis").attrib == source.find("axis").attrib
    assert actual.find("limit").attrib == source.find("limit").attrib
    assert robot.find(f"ros2_control/joint[@name='{name}']") is not None
    assert robot.find("link[@name='end_probe']") is not None
    assert len(robot.findall("link[@name='end_mount_world']")) == int(has_world)
    probe = np.eye(4)
    probe[:3, 3] = [0.13, 0.02, -0.04]
    lo, hi = (float(source.find("limit").get(key)) for key in ("lower", "upper"))
    assert hi - lo == pytest.approx(mate.upper - mate.lower)
    for q in (lo, lo / 2, 0, hi / 2, hi):
        expected = _pose(flat, tip.link_name, source.get("name"), q) @ offset @ probe
        measured = _pose(robot, "end_probe", name, q)
        delta = np.linalg.solve(expected, measured)
        distance = np.linalg.norm(delta[:3, 3])
        angle = Rotation.from_matrix(delta[:3, :3]).magnitude()
        print(f"{kind} q={q:.8g}: {distance:.4g} m, {angle:.4g} rad")
        assert distance * 1000 < (0.001 if has_world else 0.002)
        assert angle < 2e-6


@pytest.mark.parametrize("authored", [True, False])
def test_moving_pivot_stays_parent_owned(tmp_path, authored):
    graph = GraphState.load(Path(__file__).parent / "fixtures/ros_examples/ORIGINAL_3_DOF_ARM/graph.json")
    graph.save(tmp_path / "graph.json")
    root = etree.fromstring(
        '<robot><link name="support"/><link name="Arm_link_3__base_link">'
        '<visual><origin xyz="0.1 0.2 0.3"/></visual></link>'
        '<joint name="Arm_link_3__mount_joint" type="revolute">'
        '<parent link="support"/><child link="Arm_link_3__base_link"/></joint></robot>')
    if not authored:
        root.find("joint").set("name", "hinge")
    mapping = {"Arm_link-3": {"package": "module_description", "prefix": "Arm_link_3__"}}
    with pytest.raises(ValueError, match="collides with a parent link"):
        extract_package_mounts(root, tmp_path, "parent", mapping)
    mapping["Arm_link-3"]["prefix"] = "end_"
    mounts = extract_package_mounts(root, tmp_path, "parent", mapping)
    # Only a dedicated mount joint already uses the authored datum.
    assert mounts[0].moving_origin == ({} if authored else {"xyz": "0.1 0.2 0.3"})
    check_package_loop_closures({
        "independent": [root.find("joint").get("name")],
        "closures": [{"link_a": "support", "link_b": "Arm_link_3__base_link"}],
    }, mounts)
