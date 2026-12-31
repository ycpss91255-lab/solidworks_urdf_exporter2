"""The written order of fixed copies stays compatible with existing builds."""

import numpy as np
import pytest

from sw2robot.exporter.model import build_model
from sw2robot.exporter.state import ComponentState, GraphState, MateEdge


@pytest.mark.parametrize("reverse", [False, True])
@pytest.mark.parametrize("path, offset, expected", [
    pytest.param("pad.SLDPRT", 1e-13, ["b", "a"], id="positive-nearer-b"),
    pytest.param("pad.SLDPRT", 0, ["a", "b"], id="exact-tie"),
    pytest.param("pad.SLDPRT", -1e-13, ["a", "b"], id="nearer-a"),
    pytest.param("other.SLDPRT", 1e-13, ["b", "a"], id="unmated-other-part"),
    pytest.param("", 1e-13, ["b", "a"], id="abnormal-missing-part-path"),
])
def test_fixed_copy_order(reverse, path, offset, expected):
    def part(name, x):
        world = np.eye(4)
        world[0, 3] = x
        source = {"base": "base.SLDPRT", "cap": "base.SLDPRT",
                  "pad": "pad.SLDPRT"}.get(name, path)
        return ComponentState(name=name, link_name=name, fixed=name == "base",
                              part_path=source,
                              world=world.flatten().tolist())

    parts = [part("base", 0), part("pad", 2), part("a", -1 - offset), part("b", 1)]
    if path == "pad.SLDPRT":
        # Far enough that both pads choose base, then cap attaches to a.
        parts.append(part("cap", -2.1))
    graph = GraphState(robot_name="pads", source_assembly="pads.SLDASM",
                       components=parts[::-1] if reverse else parts, ground=["base"],
                       edges=[MateEdge(a="base", b="pad", types=["LOCK"])])
    joints = build_model(graph).joints
    if path == "pad.SLDPRT":
        assert (joints[-1].parent, joints[-1].child) == ("a", "cap")
        joints = joints[:-1]
    assert [j.child for j in joints] == ["pad", *expected]
    assert all(j.parent == "base" and j.jtype == "fixed" for j in joints)


@pytest.mark.parametrize("reverse", [False, True])
@pytest.mark.parametrize("interleaved, offset, expected", [
    (True, 1e-13, ["y", "z", "x"]),
    (True, 0, ["x", "y", "z"]),
    (True, -1e-13, ["x", "y", "z"]),
    (False, 1e-13, ["b", "a"]),
    (False, 0, ["a", "b"]),
    (False, -1e-13, ["a", "b"]),
])
def test_interleaved_and_unmated_copies(reverse, interleaved, offset, expected):
    positions = {"base": 0}
    edges = []
    if interleaved:
        positions.update(pad=2, pad2=3, x=-1 - offset, y=-1, z=1)
        sources = {"x": "pad", "y": "pad2", "z": "pad"}
        edges = [MateEdge(a="base", b=n, types=["LOCK"]) for n in ("pad", "pad2")]
        expected = ["pad", "pad2", *expected]
    else:
        positions.update(a=-1 - offset, b=1)
        sources = {"a": "pad", "b": "pad"}

    parts = []
    for name, x in positions.items():
        world = np.eye(4)
        world[0, 3] = x
        parts.append(ComponentState(name=name, link_name=name, fixed=name == "base",
                                    part_path=sources.get(name, name) + ".SLDPRT",
                                    world=world.flatten().tolist()))
    graph = GraphState(robot_name="pads", source_assembly="pads.SLDASM",
                       components=parts[::-1] if reverse else parts, ground=["base"],
                       edges=edges)
    joints = build_model(graph).joints
    assert [j.child for j in joints] == expected
    for joint in joints:
        assert (joint.parent, joint.jtype) == ("base", "fixed")
        np.testing.assert_allclose(joint.xyz, [positions[joint.child], 0, 0],
                                   rtol=0, atol=1e-15)


def test_nearer_island_does_not_precede_mirrored_copy():
    parts = []
    for name, source, x in (("base", "base", 0), ("pad", "pad", 2),
                            ("z", "pad", 1 + 1e-13), ("a", "other", 1)):
        world = np.eye(4)
        world[0, 3] = x
        parts.append(ComponentState(name=name, link_name=name, fixed=name == "base",
                                    part_path=source + ".SLDPRT",
                                    world=world.flatten().tolist()))
    graph = GraphState(robot_name="pads", source_assembly="pads.SLDASM",
                       components=parts, ground=["base"],
                       edges=[MateEdge(a="base", b="pad", types=["LOCK"])])
    assert [j.child for j in build_model(graph).joints] == ["pad", "z", "a"]
