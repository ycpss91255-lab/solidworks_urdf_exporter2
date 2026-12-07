"""Mate-derived limits follow the components into the joint the user built (#72).

A cart slides in a slot part that is rigidly mated to the rack, and the travel
is read from the cart <-> slot mate.  When the slot is excluded, or folded into
the rack's link, and the joint config builds ``rack -> cart``, the travel must
land on that joint: same type, axis parallel to the mate's, sign flipped for
a reversed axis.  Without this the cart fell back to the default range.
"""
import numpy as np
import pytest

from sw2robot.exporter.model import build_model
from sw2robot.exporter.state import (
    ComponentState,
    GraphState,
    LimitJoint,
    MateEdge,
)

TRAVEL = 2.217008376


def _comp(name, xyz=(0, 0, 0)):
    w = np.eye(4)
    w[:3, 3] = xyz
    return ComponentState(name=name, link_name=name,
                          world=[float(x) for x in w.flatten()], fixed=False)


def _graph(limit_type="prismatic"):
    rack = _comp("rack")
    rack.fixed = True
    slot = _comp("slot", (0, 0.2, 0))
    cart = _comp("cart", (0, 0.2, 0.1))
    edges = [MateEdge(a="rack", b="slot", types=["LOCK"]),
             MateEdge(a="cart", b="slot", types=["DISTANCE"])]
    lj = LimitJoint(a="cart", b="slot", type=limit_type,
                    axis_point=[0, 0.2, 0.1], axis_dir=[1, 0, 0],
                    lower=0.0, upper=TRAVEL)
    return GraphState(robot_name="t", source_assembly="t.SLDASM",
                      components=[rack, slot, cart], edges=edges,
                      ground=["rack"], limit_joints=[lj])


def _config(axis_dir=(1, 0, 0), exclude=True, jtype="prismatic", **row):
    joint = {"parent": "rack", "child": "cart", "type": jtype}
    if axis_dir is not None:
        joint["axis_dir"] = list(axis_dir)
    joint.update(row)
    cfg = {"base": "rack", "joints": [joint]}
    if exclude:
        cfg["exclude"] = ["slot"]
    return cfg


def _cart_joint(config):
    model = build_model(_graph(), config=config)
    return next(j for j in model.joints if j.child == "cart")


def test_excluded_slot_travel_reaches_rack_to_cart_joint():
    j = _cart_joint(_config())
    assert j.jtype == "prismatic"
    assert j.lower == pytest.approx(0.0, abs=1e-12)
    assert j.upper == pytest.approx(TRAVEL, abs=1e-12)


def test_excluded_slot_travel_in_written_urdf(tmp_path):
    import xml.etree.ElementTree as ET

    from sw2robot.exporter import urdf_writer as uw
    frag = ET.fromstring("<robot>" + uw._joint_xml(_cart_joint(_config()))
                         + "</robot>")[0]
    lim = frag.find("limit")
    assert float(lim.get("lower")) == pytest.approx(0.0, abs=1e-9)
    assert float(lim.get("upper")) == pytest.approx(TRAVEL, abs=1e-5)


def test_reversed_axis_flips_the_carried_travel():
    j = _cart_joint(_config(axis_dir=(-1, 0, 0)))
    assert j.lower == pytest.approx(-TRAVEL, abs=1e-12)
    assert j.upper == pytest.approx(0.0, abs=1e-12)


def test_slot_folded_into_rack_link_carries_travel():
    # slot kept, unlisted: it rides the rack through its rigid mate, so it is
    # part of the rack's link and the cart <-> slot travel belongs to rack->cart
    j = _cart_joint(_config(exclude=False))
    assert j.lower == pytest.approx(0.0, abs=1e-12)
    assert j.upper == pytest.approx(TRAVEL, abs=1e-12)


def test_no_axis_in_config_takes_the_mate_axis_and_travel():
    j = _cart_joint(_config(axis_dir=None))
    np.testing.assert_allclose(j.sw_axis_dir, [1, 0, 0], atol=1e-9)
    assert j.upper == pytest.approx(TRAVEL, abs=1e-12)


def test_skewed_axis_does_not_take_the_travel():
    j = _cart_joint(_config(axis_dir=(0, 1, 0)))
    assert j.upper != pytest.approx(TRAVEL)


def test_other_joint_type_does_not_take_the_travel():
    j = _cart_joint(_config(jtype="revolute"))
    assert j.upper != pytest.approx(TRAVEL)


def test_limits_in_the_config_still_win():
    j = _cart_joint(_config(lower=0.0, upper=1.0))
    assert j.upper == pytest.approx(1.0)


def test_two_carts_on_locked_slots_each_reach_the_rack():
    # a cart module: two carts, each sliding in its own slot; the slots are
    # locked to each other and only slot-1 is mated to the rack.  Before its
    # limit is attached a cart <-> slot edge reads as fixed, so the host walk
    # must not hand slot-2 to cart-1 (or slot-1 to cart-2).
    rack = _comp("rack")
    rack.fixed = True
    comps = [rack, _comp("slot-1", (0, 0.2, 0)), _comp("slot-2", (0, 0.4, 0)),
             _comp("cart-1", (0, 0.2, 0.1)), _comp("cart-2", (0, 0.4, 0.1))]
    edges = [MateEdge(a="rack", b="slot-1", types=["LOCK"]),
             MateEdge(a="slot-1", b="slot-2", types=["LOCK"]),
             MateEdge(a="cart-1", b="slot-1", types=["LOCK"]),
             MateEdge(a="cart-2", b="slot-2", types=["LOCK"])]
    lims = [LimitJoint(a=f"cart-{i}", b=f"slot-{i}", type="prismatic",
                       axis_point=[0, 0.2 * i, 0.1], axis_dir=[1, 0, 0],
                       lower=0.0, upper=TRAVEL) for i in (2, 1)]
    g = GraphState(robot_name="t", source_assembly="t.SLDASM",
                   components=comps, edges=edges, ground=["rack"],
                   limit_joints=lims)
    cfg = {"base": "rack", "exclude": ["slot"],
           "joints": [{"parent": "rack", "child": f"cart-{i}",
                       "type": "prismatic", "axis_dir": [1, 0, 0]}
                      for i in (1, 2)]}
    model = build_model(g, config=cfg)
    for i in (1, 2):
        j = next(j for j in model.joints if j.child == f"cart_{i}"
                 or j.child == f"cart-{i}")
        assert j.lower == pytest.approx(0.0, abs=1e-12)
        assert j.upper == pytest.approx(TRAVEL, abs=1e-12)


def test_slot_held_by_no_mate_carries_travel_to_the_base():
    # a pattern copy of the cart module has no mate to the rack at all: the
    # slot stays where it was placed, i.e. with the base, so rack->cart (the
    # rack is the base) takes the travel
    rack = _comp("rack")
    rack.fixed = True
    comps = [rack, _comp("slot", (0, 0.2, 0)), _comp("cart", (0, 0.2, 0.1))]
    lj = LimitJoint(a="cart", b="slot", type="prismatic",
                    axis_point=[0, 0.2, 0.1], axis_dir=[1, 0, 0],
                    lower=0.0, upper=TRAVEL)
    g = GraphState(robot_name="t", source_assembly="t.SLDASM",
                   components=comps,
                   edges=[MateEdge(a="cart", b="slot", types=["DISTANCE"])],
                   ground=["rack"], limit_joints=[lj])
    model = build_model(g, config=_config(axis_dir=(-1, 0, 0)))
    j = next(j for j in model.joints if j.child == "cart")
    assert j.lower == pytest.approx(-TRAVEL, abs=1e-12)
    assert j.upper == pytest.approx(0.0, abs=1e-12)


def test_carried_limit_source_is_logged(capsys):
    _cart_joint(_config())
    out = capsys.readouterr().out
    assert "rack->cart" in out
    assert "cart <-> slot" in out
