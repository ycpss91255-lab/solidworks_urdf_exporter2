"""ROS 2 package mounts driven by captured CAD mate owners."""

from pathlib import Path

import numpy as np
import pytest
from lxml import etree
from xacro import process_file, substitution_args

from sw2robot.exporter.geometry import set_urdf_origin, urdf_origin_matrix
from sw2robot.exporter.ros_export import build_ros_description
from sw2robot.exporter.state import GraphState

EXAMPLE = Path(__file__).resolve().parents[1] / "examples/jefy/graph.json"


def _link(robot, name):
    etree.SubElement(robot, "link", name=name)


def _joint(robot, name, parent, child, transform, kind="fixed"):
    joint = etree.SubElement(robot, "joint", name=name, type=kind)
    etree.SubElement(joint, "parent", link=parent)
    etree.SubElement(joint, "child", link=child)
    etree.SubElement(joint, "origin")
    set_urdf_origin(joint, transform)
    return joint


def _write_urdf(directory, robot):
    path = directory / "urdf" / (robot.get("name") + ".urdf")
    path.parent.mkdir(parents=True)
    path.write_bytes(etree.tostring(robot))


@pytest.mark.parametrize(("folded", "other_name"), [
    (False, "M2x4_lowhead-5"),
    (True, "M2x4_lowhead-5"),
    (False, "body_servo_krs-1"),
])
def test_jefy_package_mate_follows_inner_link(tmp_path, monkeypatch, caplog, folded, other_name):
    graph = GraphState.load(EXAMPLE)
    instance = next(c for c in graph.components if c.name == "leg_right_krs-1")
    other = next(c for c in graph.components if c.name == other_name)
    sub = graph.subassemblies[instance.part_path]
    edge = next(e for e in graph.edges if {e.a, e.b} == {instance.name, other.name})
    owner = next(o for o in edge.mates[0].owners if o.startswith(instance.name + "/"))
    inner = next(c for c in sub.components if c.name == owner.split("/", 1)[1])
    root_pose = sub.components[0].world_matrix()
    instance_pose = instance.world_matrix() @ root_pose
    inner_pose = np.linalg.solve(root_pose, inner.world_matrix())
    other_pose = other.world_matrix()

    child = etree.Element("robot", name="leg")
    _link(child, "base_link")
    _link(child, inner.link_name)
    if folded:
        _link(child, "carrier")
        carrier_pose = np.eye(4)
        carrier_pose[:3, 3] = [0.03, -0.02, 0.01]
        _joint(child, "carrier_hinge", "base_link", "carrier", carrier_pose, "continuous")
        _joint(child, "inner_attachment", "carrier", inner.link_name,
               np.linalg.solve(carrier_pose, inner_pose))
        for link in ("carrier", inner.link_name):
            visual = etree.SubElement(child.find(f"link[@name='{link}']"), "visual")
            etree.SubElement(etree.SubElement(visual, "geometry"), "box", size="0.01 0.02 0.03")
    else:
        _joint(child, "inner_attachment", "base_link", inner.link_name, inner_pose)
    child_source = tmp_path / "child"
    _write_urdf(child_source, child)
    installed = tmp_path / "share"
    for arc, data in build_ros_description(child_source, "leg", ros_version=2,
                                            zero_origins=False, merge_fixed=folded):
        path = installed / arc
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)
    marker = installed / "ament_index/resource_index/packages/leg_description"
    marker.parent.mkdir(parents=True)
    marker.touch()
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(tmp_path))
    monkeypatch.setattr(substitution_args, "_eval_find",
                        lambda package: str(installed / package))

    graph.save(tmp_path / "graph.json")
    parent = etree.Element("robot", name="parent")
    for name in ["body", instance.link_name, other.link_name]:
        _link(parent, name)
    _joint(parent, "leg_attachment", "body", instance.link_name, instance_pose)
    _joint(parent, "outgoing_attachment", instance.link_name, other.link_name,
           np.linalg.solve(instance_pose, other_pose), "continuous")
    _write_urdf(tmp_path, parent)

    flat = etree.Element("robot", name="flat")
    prefix = "imported_" if folded else instance.link_name + "_"
    owner_link = prefix + ("carrier" if folded else inner.link_name)
    for name in ["body", owner_link, other.link_name]:
        _link(flat, name)
    frame = carrier_pose if folded else inner_pose
    _joint(flat, "inner_attachment", "body", owner_link, instance_pose @ frame)
    _joint(flat, "outgoing_attachment", owner_link, other.link_name,
           np.linalg.solve(instance_pose @ frame, other_pose), "continuous")
    flat_source = tmp_path / "flat"
    _write_urdf(flat_source, flat)
    flat_files = dict(build_ros_description(flat_source, "flat", ros_version=2,
                                            zero_origins=False))
    flat_urdf = etree.fromstring(flat_files["flat_description/urdf/flat_description.urdf"])
    expected = flat_urdf.find("joint[@name='outgoing_attachment']")

    for arc, data in build_ros_description(
        tmp_path, "parent", ros_version=2,
        packages={instance.name: {"package": "leg_description", "prefix": prefix}},
    ):
        path = tmp_path / arc
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)
    display = tmp_path / "parent_description/urdf/parent_description.display.xacro"
    composed = etree.fromstring(process_file(str(display)).toxml())
    actual = composed.find("joint[@name='outgoing_attachment']")
    assert actual.find("parent").get("link") == expected.find("parent").get("link")
    np.testing.assert_allclose(urdf_origin_matrix(actual.find("origin")),
                               urdf_origin_matrix(expected.find("origin")), atol=2e-6)
    assert any(inner.name in message and "using" in message
               for message in caplog.messages) == folded

def test_absent_annotated_ancestor_uses_installed_containing_link():
    from sw2robot.exporter.package_mounts import _owning_link

    graph = GraphState.load(EXAMPLE)
    instance = "body_servo_krs-1"
    owner = instance + "/KRS3300-1/small_diameter_hornB-1"
    poses = {"base_link": np.eye(4), "carrier": np.eye(4)}
    folded = {"old_servo": {"carrier"}}
    assignments = {"KRS3300-1": ("old_servo", False)}
    assert _owning_link(graph, owner, instance, "base_link", poses, folded, assignments) == (
        "carrier", True,
    )
