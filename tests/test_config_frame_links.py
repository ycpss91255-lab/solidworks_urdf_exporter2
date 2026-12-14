"""Joint config ``frames:``: frame-only links that can be the root or parents.

A frame link is a coordinate system with no component.  Declared under
``frames:`` with its ``name``, the coordinate system it sits at (``frame``)
and an optional ``parent``, it is a link of the tree: a frame without a
parent is the root, and ``joints:`` rows can name it as a parent.
"""
import numpy as np
import pytest

from sw2robot.exporter.model import build_model
from sw2robot.exporter.state import (
    ComponentState,
    CoordinateSystemState,
    GraphState,
)


def _m4(xyz):
    mat = np.eye(4)
    mat[:3, 3] = np.asarray(xyz, float)
    return [float(x) for x in mat.flatten()]


def _comp(name, xyz, part_path=None):
    return ComponentState(name=name, link_name=name.replace("-", "_"),
                          part_path=part_path, world=_m4(xyz))


def _coord(name, xyz):
    return CoordinateSystemState(name=name, document_from_frame=_m4(xyz))


def _graph():
    return GraphState(
        robot_name="assembly", source_assembly="assembly.SLDASM",
        components=[_comp("upright-1", [1.0, 0.0, 0.0], "upright.SLDPRT"),
                    _comp("beam-1", [1.0, 0.0, 0.5], "beam.SLDPRT")],
        edges=[],
        ground=["upright-1"],
        coordinate_systems=[_coord("Origin_global", [0.0, 0.0, 0.0]),
                            _coord("frame_frame", [1.0, 0.0, 0.0])],
        part_coordinate_systems={
            "upright.SLDPRT": [_coord("mount", [0.0, 0.0, 0.2])]},
    )


def _frame_config(**extra):
    return {
        "frames": [
            {"name": "base_link", "frame": "Origin_global"},
            {"name": "frame_01", "parent": "base_link", "frame": "frame_frame",
             "joint_name": "frame_01_joint"},
        ],
        "joints": [
            {"name": "upright_joint", "parent": "frame_01",
             "child": "upright-1", "type": "fixed"},
            {"name": "beam_joint", "parent": "frame_01", "child": "beam-1",
             "type": "fixed"},
        ],
        **extra,
    }


def test_a_frame_without_parent_is_the_root_and_frames_have_children():
    model = build_model(_graph(), config=_frame_config())
    assert model.base_link == "base_link"
    tree = {j.name: (j.parent, j.child, j.jtype) for j in model.joints}
    assert tree == {
        "frame_01_joint": ("base_link", "frame_01", "fixed"),
        "upright_joint": ("frame_01", "upright_1", "fixed"),
        "beam_joint": ("frame_01", "beam_1", "fixed"),
    }
    assert not {"base_link", "frame_01"} & {p.name for p in model.ports}


def test_frame_links_sit_at_their_coordinate_systems():
    model = build_model(_graph(), config=_frame_config(up_axis="y"))
    by_name = {j.name: j for j in model.joints}
    np.testing.assert_allclose(by_name["frame_01_joint"].xyz, [1.0, 0.0, 0.0],
                               atol=1e-9)
    np.testing.assert_allclose(by_name["upright_joint"].xyz, [0.0, 0.0, 0.0],
                               atol=1e-9)
    np.testing.assert_allclose(by_name["beam_joint"].xyz, [0.0, 0.0, 0.5],
                               atol=1e-9)


def test_frame_links_carry_no_geometry():
    model = build_model(_graph(), config=_frame_config())
    frames = [c for c in model.components
              if c.link_name in ("base_link", "frame_01")]
    assert len(frames) == 2
    assert all(c.frame_only and c.mesh_file is None for c in frames)


def test_a_frame_can_sit_at_a_coordinate_system_inside_a_component():
    config = _frame_config(up_axis="y")
    config["frames"].append({"name": "tool", "parent": "upright-1",
                             "frame": "mount <upright-1>"})
    model = build_model(_graph(), config=config)
    joint = next(j for j in model.joints if j.child == "tool")
    assert joint.parent == "upright_1"
    np.testing.assert_allclose(joint.xyz, [0.0, 0.0, 0.2], atol=1e-9)


def test_an_unknown_coordinate_system_is_refused():
    config = _frame_config()
    config["frames"][1]["frame"] = "no_such_frame"
    with pytest.raises(ValueError, match="no_such_frame"):
        build_model(_graph(), config=config)


def test_frames_on_the_official_original_3_dof_arm():
    # official ros/solidworks_urdf_exporter example: "Joint Origin" is drawn
    # in the Arm_link sub-assembly, so each Arm_link instance carries one
    import os

    path = os.path.join(os.path.dirname(__file__), "fixtures", "ros_examples",
                        "ORIGINAL_3_DOF_ARM", "graph.json")
    graph = GraphState.load(path)
    config = {
        "sw2urdf_config": "off",
        "frames": [
            {"name": "base_link", "frame": "Origin_global"},
            {"name": "elbow_frame", "parent": "Arm_link-2",
             "frame": "Joint Origin <Arm_link-2>"},
        ],
        "joints": [{"parent": "base_link", "child": "Arm_base-1",
                    "type": "fixed"}],
    }
    model = build_model(graph, config=config)
    assert model.base_link == "base_link"
    arm_link = next(c for c in graph.components if c.name == "Arm_link-2")
    sub = next(iter(graph.subassemblies.values()))
    local = next(cs for cs in sub.coordinate_systems
                 if cs.name == "Joint Origin")
    expected = arm_link.world_matrix() @ local.document_from_frame_matrix()
    elbow = next(c for c in model.components if c.link_name == "elbow_frame")
    assert elbow.frame_only
    np.testing.assert_allclose(elbow.world, expected, atol=1e-9)
    assert any(j.child == "elbow_frame" for j in model.joints)

@pytest.mark.parametrize("root_option", ["world_link", "frames"])
def test_rotated_coordinate_system_sets_exported_root_pose(tmp_path, root_option):
    import xml.etree.ElementTree as ET

    import yaml

    from sw2robot.exporter.export import build
    from sw2robot.exporter.geometry import urdf_origin_matrix

    frame = np.array([[0, -1, 0, 0.25],
                      [1, 0, 0, 0],
                      [0, 0, 1, 0],
                      [0, 0, 0, 1]], dtype=float)
    graph = GraphState(
        robot_name="root_pose", source_assembly="root_pose.SLDASM",
        components=[_comp("body", [0.75, 0.0, 0.0])],
        edges=[], ground=["body"],
        coordinate_systems=[CoordinateSystemState(
            name="base_link", document_from_frame=frame.flatten().tolist())],
    )
    graph.save(tmp_path / "graph.json")
    config = {"sw2urdf_config": "off", "up_axis": "y"}
    if root_option == "world_link":
        config.update(world_link="base_link", root_link_name="body")
    else:
        config.update(
            frames=[{"name": "base_link", "frame": "base_link"}],
            joints=[{"parent": "base_link", "child": "body", "type": "fixed"}],
        )
    config_path = tmp_path / "root_pose.joints.yaml"
    config_path.write_text(yaml.safe_dump(config), encoding="utf-8")

    urdf = ET.parse(build(str(tmp_path), config_path=str(config_path),
                          check_geometry=False))
    root = urdf.find("link[@name='base_link']")
    assert root is not None
    assert len(root) == 0
    joint = next(j for j in urdf.findall("joint")
                 if j.find("child").get("link") == "body")
    assert joint.find("parent").get("link") == "base_link"
    expected = np.linalg.inv(frame) @ graph.components[0].world_matrix()
    np.testing.assert_allclose(urdf_origin_matrix(joint.find("origin")),
                               expected, atol=1e-8)
