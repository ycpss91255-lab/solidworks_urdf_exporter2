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


@pytest.mark.parametrize("folded", [False, True])
def test_jefy_package_mate_follows_inner_link(tmp_path, monkeypatch, caplog, folded):
    graph = GraphState.load(EXAMPLE)
    instance = next(c for c in graph.components if c.name == "leg_right_krs-1")
    screw = next(c for c in graph.components if c.name == "M2x4_lowhead-5")
    sub = graph.subassemblies[instance.part_path]
    edge = next(e for e in graph.edges if {e.a, e.b} == {instance.name, screw.name})
    owner = next(o for o in edge.mates[0].owners if o.startswith(instance.name + "/"))
    inner = next(c for c in sub.components if c.name == owner.split("/", 1)[1])
    instance_pose = instance.world_matrix()
    inner_pose = inner.world_matrix()
    screw_pose = screw.world_matrix()

    child = etree.Element("robot", name="leg")
    _link(child, "base_link")
    if not folded:
        _link(child, inner.link_name)
        _joint(child, "inner_attachment", "base_link", inner.link_name, inner_pose)
    child_source = tmp_path / "child"
    _write_urdf(child_source, child)
    installed = tmp_path / "share"
    for arc, data in build_ros_description(child_source, "leg", ros_version=2,
                                            zero_origins=False):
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
    for name in ["body", instance.link_name, screw.link_name]:
        _link(parent, name)
    _joint(parent, "leg_attachment", "body", instance.link_name, instance_pose)
    _joint(parent, "screw_attachment", instance.link_name, screw.link_name,
           np.linalg.solve(instance_pose, screw_pose))
    _write_urdf(tmp_path, parent)

    flat = etree.Element("robot", name="flat")
    owner_link = instance.link_name + "_" + ("base_link" if folded else inner.link_name)
    owner_pose = instance_pose if folded else instance_pose @ inner_pose
    expected = _joint(flat, "screw_attachment", owner_link, screw.link_name,
                      np.linalg.solve(owner_pose, screw_pose))

    for arc, data in build_ros_description(
        tmp_path, "parent", ros_version=2, zero_origins=False,
        packages={instance.name: "leg_description"},
    ):
        path = tmp_path / arc
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)
    display = tmp_path / "parent_description/urdf/parent_description.display.xacro"
    composed = etree.fromstring(process_file(str(display)).toxml())
    actual = composed.find("joint[@name='screw_attachment']")
    assert actual.find("parent").get("link") == expected.find("parent").get("link")
    np.testing.assert_allclose(urdf_origin_matrix(actual.find("origin")),
                               urdf_origin_matrix(expected.find("origin")), atol=2e-6)
    assert any(inner.name in message and "using" in message
               for message in caplog.messages) == folded
