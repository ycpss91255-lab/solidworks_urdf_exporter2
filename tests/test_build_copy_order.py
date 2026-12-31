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
    pytest.param("other.SLDPRT", 1e-13, ["a", "b"], id="negative-unrelated"),
    pytest.param("", 1e-13, ["a", "b"], id="abnormal-missing-part-path"),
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
