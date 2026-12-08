"""Reproduce top-level fastener inference with identical synthetic mates."""

import numpy as np
import pytest

from sw2robot.exporter.model import build_model
from sw2robot.exporter.state import ComponentState, GraphState, MateEdge, MateGeo


def _plate_with_two_screws(screw_name):
    plate = ComponentState(name="plate", link_name="plate", fixed=True,
                           world=np.eye(4).ravel().tolist())
    components = [plate]
    edges = []
    for index, x in enumerate((-0.02, 0.02), start=1):
        name = f"{screw_name}-{index}"
        world = np.eye(4)
        world[0, 3] = x
        components.append(ComponentState(
            name=name, link_name=f"screw_{index}", fixed=False,
            world=world.ravel().tolist(), part_path=f"parts/{screw_name}.SLDPRT",
        ))
        point = [x, 0.0, 0.0]
        axis = [0.0, 0.0, 1.0]
        edges.append(MateEdge(
            a=plate.name, b=name, types=["CONCENTRIC", "COINCIDENT"],
            axis_point=point, axis_dir=axis,
            mates=[
                MateGeo(type="CONCENTRIC", etypes=[4, 4], points=[point, point],
                        dirs=[axis, axis], radii=[0.002, 0.002]),
                MateGeo(type="COINCIDENT", etypes=[3, 3], points=[point, point],
                        dirs=[axis, axis], radii=[None, None]),
            ],
        ))
    return GraphState(robot_name="plate_fixture", source_assembly="plate_fixture.SLDASM",
                      components=components, edges=edges, ground=[plate.name])


@pytest.mark.parametrize(("screw_name", "extra"), [
    pytest.param("hex_screw", [], id="english"),
    pytest.param("六角螺絲", [], id="chinese"),
    pytest.param("六角螺絲", ["六角螺絲"], id="chinese-with-fastener-override"),
])
def test_top_level_hex_screws_are_fixed(screw_name, extra):
    model = build_model(_plate_with_two_screws(screw_name), config={
        "sw2urdf_config": "off",
        "fastener": extra,
    })
    assert {joint.child: (joint.parent, joint.jtype) for joint in model.joints} == {
        "screw_1": ("plate", "fixed"),
        "screw_2": ("plate", "fixed"),
    }
