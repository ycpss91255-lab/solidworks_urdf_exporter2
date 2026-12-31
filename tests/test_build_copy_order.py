"""The written order of fixed copies stays compatible with existing builds."""

import numpy as np
import pytest

from sw2robot.exporter.model import build_model
from sw2robot.exporter.state import ComponentState, GraphState, MateEdge


@pytest.mark.parametrize("reverse", [False, True])
@pytest.mark.parametrize("offset, expected", [
    (1e-13, ["b", "a"]),
    (0, ["a", "b"]),
    (-1e-13, ["a", "b"]),
])
def test_positive_fixed_copy_order(reverse, offset, expected):
    def part(name, x):
        world = np.eye(4)
        world[0, 3] = x
        return ComponentState(name=name, link_name=name, fixed=name == "base",
                              part_path="base.SLDPRT" if name == "base" else "pad.SLDPRT",
                              world=world.flatten().tolist())

    parts = [part("base", 0), part("pad", 2), part("a", -1 - offset), part("b", 1)]
    graph = GraphState(robot_name="pads", source_assembly="pads.SLDASM",
                       components=parts[::-1] if reverse else parts, ground=["base"],
                       edges=[MateEdge(a="base", b="pad", types=["LOCK"])])
    joints = build_model(graph).joints
    assert [j.child for j in joints] == ["pad", *expected]
    assert all(j.parent == "base" and j.jtype == "fixed" for j in joints)
