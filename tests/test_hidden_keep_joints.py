"""Hidden components keep their mates (#47).

A component hidden in SolidWorks (a stowed mechanism state, a reference body)
must not lose its place in the kinematic tree: dropping it also drops every
mate it owns, so a slider anchored on a hidden case or base loses its joint.
Hidden parts stay in the tree as bare frames (``frame_only``) instead.
"""
import numpy as np
from test_expand import make_graph
from test_limit_joints import _graph, _sub_slider_graph

from sw2robot.exporter import urdf_writer
from sw2robot.exporter.model import build_model, from_graph
from sw2robot.exporter.state import GraphState, LimitJoint


def test_hidden_subassembly_ground_still_anchors_limit_slider():
    g = _sub_slider_graph()
    g.hidden = ["module-1/case-1"]
    model = build_model(GraphState.model_validate_json(g.model_dump_json()),
                        config={"keep_hidden": True})
    j = next(j for j in model.joints if j.child == "module_1__slider_1")
    assert j.jtype == "prismatic"
    np.testing.assert_allclose([round(x) for x in j.axis], [-1, 0, 0])
    assert abs(j.lower + 0.05) < 1e-9 and abs(j.upper - 0.15) < 1e-9
    case = next(c for c in model.components if c.name == "module-1/case-1")
    assert case.frame_only
    xml = urdf_writer._link_xml(case)
    assert "<visual" not in xml
    assert "<collision" not in xml
    assert "<inertial" not in xml


def test_hidden_top_level_part_still_anchors_limit_slider():
    lj = LimitJoint(a="slider", b="base", type="prismatic",
                    axis_point=[0, 0, 0], axis_dir=[0, 1, 0],
                    lower=-0.05, upper=0.15)
    g = _graph(lj)
    g.hidden = ["base"]
    model = build_model(g, config={"keep_hidden": True})
    j = next(j for j in model.joints if j.child == "slider")
    assert j.jtype == "prismatic"
    base = next(c for c in model.components if c.name == "base")
    assert base.frame_only


def test_hidden_subassembly_instance_children_inherit_frame_only():
    g = make_graph()
    g.hidden = ["servo-1"]
    comps, _, _ = from_graph(g, keep_hidden=True)
    by_name = {c.name: c for c in comps}
    assert {"servo-1/case-1", "servo-1/horn-1"} <= set(by_name)
    assert by_name["servo-1/case-1"].frame_only
    assert by_name["servo-1/horn-1"].frame_only
    assert not getattr(by_name["plate-1"], "frame_only", False)
