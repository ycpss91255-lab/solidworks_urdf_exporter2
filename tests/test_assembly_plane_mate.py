"""Exercise assembly-owned mate geometry through extraction and model building."""

from types import SimpleNamespace

import numpy as np
import pytest
from test_classify_geo import CYL, LINE, PLANE, POINT, O, X, Y, Z

from sw2robot.exporter.model import (
    Component,
    build_mate_graph,
    build_model,
    to_graph_state,
)
from sw2robot.exporter.state import GraphState


def _coincident_plane(left, right, normal):
    return _mate(0, left, right, PLANE, PLANE, normal)


def _mate(kind, left, right, left_type, right_type, direction, point=O):
    entities = [
        SimpleNamespace(
            ReferenceComponent=owner,
            ReferenceType=entity_type,
            EntityParams=[*point, *direction, 0.01, 0.0],
        )
        for owner, entity_type in [(left, left_type), (right, right_type)]
    ]
    return SimpleNamespace(
        Type=kind, GetMateEntityCount=lambda: len(entities), MateEntity=entities.__getitem__,
    )


@pytest.mark.parametrize(("assembly_normal", "expected"), [
    pytest.param(None, "prismatic", id="part-faces-only"),
    pytest.param(X, "prismatic", id="redundant-assembly-plane"),
    pytest.param(Y, "fixed", id="blocking-assembly-plane"),
])
def test_assembly_plane_blocks_remaining_slide(monkeypatch, assembly_normal, expected):
    monkeypatch.setattr("sw2robot.exporter.modelparts.com_parts.as_iface", lambda obj, _: obj)
    a = SimpleNamespace(Name2="a-1")
    b = SimpleNamespace(Name2="b-1")
    part_mates = [_coincident_plane(a, b, normal) for normal in (X, Z)]
    # Represent the assembly datum with no owning component instance.
    b_mates = [*part_mates]
    if assembly_normal is not None:
        b_mates.append(_coincident_plane(b, None, assembly_normal))
    a.GetMates = lambda: part_mates
    b.GetMates = lambda: b_mates
    doc = SimpleNamespace(GetComponents=lambda _: [a, b])
    components = [
        Component(part.Name2, link, None, False, np.eye(4), fixed, 0)
        for part, link, fixed in [(a, "a", True), (b, "b", False)]
    ]

    adjacency, ground = build_mate_graph(doc, components)
    graph = to_graph_state(components, adjacency, ground, "test", "test.SLDASM")
    model = build_model(graph, base_hint=a.Name2)

    joint, = model.joints
    assert (joint.parent, joint.child) == ("a", "b")
    assert joint.jtype == expected, f"{joint.name}: {joint.jtype}, axis={joint.axis}"
    if expected == "prismatic":
        assert np.abs(joint.axis) == pytest.approx(Y)


def _two_parts():
    a = SimpleNamespace(Name2="a-1")
    b = SimpleNamespace(Name2="b-1")
    comps = [
        Component("a-1", "a", None, False, np.eye(4), True, 0),
        Component("b-1", "b", None, False, np.eye(4), False, 0),
    ]
    return a, b, comps


def _extract(monkeypatch, comps, a, b, part_mates, assembly_mates, a_datums=()):
    monkeypatch.setattr("sw2robot.exporter.modelparts.com_parts.as_iface", lambda obj, _, **kwargs: obj)
    a.GetMates = lambda: [*part_mates, *a_datums]
    b.GetMates = lambda: [*part_mates, *assembly_mates]
    doc = SimpleNamespace(GetComponents=lambda _: [a, b])
    return build_mate_graph(doc, comps)


@pytest.mark.parametrize(("kind", "types", "direction", "expected"), [
    pytest.param(5, (PLANE, PLANE), Y, "fixed", id="plane-distance"),
    pytest.param(3, (PLANE, PLANE), Y, "prismatic", id="plane-parallel"),
    pytest.param(1, (CYL, LINE), X, "fixed", id="concentric-axis-blocks-slide"),
    pytest.param(1, (CYL, LINE), Y, "prismatic", id="concentric-axis-allows-slide"),
    pytest.param(0, (LINE, LINE), X, "fixed", id="coincident-axis"),
    pytest.param(0, (POINT, POINT), O, "fixed", id="coincident-point"),
])
def test_assembly_datum_geometry_round_trip(monkeypatch, tmp_path, kind, types, direction, expected):
    a, b, comps = _two_parts()
    mates = [_coincident_plane(a, b, normal) for normal in (X, Z)]
    datum = _mate(kind, b, None, *types, direction)
    datum.MateEntity(1).ReferenceType = 13
    datum.MateEntity(1).ReferenceType2 = {PLANE: 4, LINE: 5, POINT: 6}[types[1]]
    adjacency, ground = _extract(monkeypatch, comps, a, b, mates, [datum])
    path = tmp_path / "graph.json"
    to_graph_state(comps, adjacency, ground, "test", "test.SLDASM").save(path)
    graph = GraphState.load(path)
    assert graph.ground == [b.Name2]
    record, = graph.assembly_mates[b.Name2]
    assert record.etypes == list(types)
    assert record.owners == [b.Name2, ""]
    joint, = build_model(graph, base_hint=a.Name2).joints
    assert joint.jtype == expected


@pytest.mark.parametrize(("point", "expected"), [(O, "revolute"), (X, "fixed")])
def test_assembly_point_keeps_rotation_only_at_pivot(monkeypatch, point, expected):
    a, b, comps = _two_parts()
    hinge = [_mate(1, a, b, CYL, CYL, Z), _coincident_plane(a, b, Z)]
    datum = _mate(0, b, None, POINT, POINT, O, point)
    adjacency, ground = _extract(monkeypatch, comps, a, b, hinge, [datum])
    graph = to_graph_state(comps, adjacency, ground, "test", "test.SLDASM")
    joint, = build_model(graph, base_hint=a.Name2).joints
    assert joint.jtype == expected


@pytest.mark.parametrize("complete_guide", [True, False])
def test_assembly_limit_distance_keeps_travel(monkeypatch, complete_guide):
    a, b, comps = _two_parts()
    mates = [_coincident_plane(a, b, normal) for normal in ((X, Z) if complete_guide else (X,))]
    datum = _mate(5, b, None, PLANE, PLANE, Y)
    datum.GetDefinition = lambda: SimpleNamespace(
        MinimumDistance=0.1, MaximumDistance=0.4, Distance=0.2,
    )
    datums = [datum] if complete_guide else [datum, _coincident_plane(b, None, Z)]
    adjacency, ground = _extract(monkeypatch, comps, a, b, mates, datums)
    graph = to_graph_state(comps, adjacency, ground, "test", "test.SLDASM")
    joint, = build_model(graph, base_hint=a.Name2).joints
    assert joint.jtype == "prismatic"
    limits = (joint.lower, joint.upper)
    assert limits == pytest.approx((-0.1, 0.2) if joint.axis[1] > 0 else (-0.2, 0.1))


@pytest.mark.parametrize("reverse", [False, True])
@pytest.mark.parametrize("bounds", [
    {}, {"lower": -0.05}, {"lower": -0.3}, {"upper": 0.3},
    {"lower": -0.3, "upper": 0.3},
])
def test_configured_joint_carries_assembly_limit(monkeypatch, reverse, bounds):
    a, b, comps = _two_parts()
    datum = _mate(5, b, None, PLANE, PLANE, Y)
    datum.GetDefinition = lambda: SimpleNamespace(
        MinimumDistance=0.1, MaximumDistance=0.4, Distance=0.2,
    )
    adjacency, ground = _extract(
        monkeypatch, comps, a, b, [_coincident_plane(a, b, X)],
        [datum, _coincident_plane(b, None, Z)],
    )
    comps.append(Component("c-1", "c", None, False, np.eye(4), False, 0))
    graph = to_graph_state(comps, adjacency, ground, "test", "test.SLDASM")
    if reverse:
        config = {"base": "b", "joints": [{"parent": "b", "child": "a",
                                           "type": "prismatic", "axis_dir": Y}]}
    else:
        config = {"base": "a", "joints": [{"parent": "a", "child": "c", "type": "fixed"},
                                          {"parent": "c", "child": "b",
                                           "type": "prismatic", "axis_dir": Y}]}
    # A configured end can extend beyond the datum. Only fill missing ends.
    config["joints"][-1].update(bounds)
    joint, = (j for j in build_model(graph, config=config).joints if j.jtype == "prismatic")
    assert joint.axis == pytest.approx(Y)
    lower, upper = (-0.2, 0.1) if reverse else (-0.1, 0.2)
    assert (joint.lower, joint.upper) == pytest.approx(
        (bounds.get("lower", lower), bounds.get("upper", upper)))


def test_assembly_plane_completes_prismatic_guide(monkeypatch):
    a, b, comps = _two_parts()
    adjacency, ground = _extract(monkeypatch, comps, a, b,
                                 [_coincident_plane(a, b, X)], [_coincident_plane(b, None, Z)])
    graph = to_graph_state(comps, adjacency, ground, "test", "test.SLDASM")
    joint, = build_model(graph, base_hint=a.Name2).joints
    assert joint.jtype == "prismatic"
    assert np.abs(joint.axis) == pytest.approx(Y)


def test_assembly_plane_does_not_pin_a_free_counterpart(monkeypatch):
    a, b, comps = _two_parts()
    comps[0].fixed = False
    adjacency, ground = _extract(
        monkeypatch, comps, a, b, [_coincident_plane(a, b, n) for n in (X, Z)],
        [_coincident_plane(b, None, Y)],
    )
    graph = to_graph_state(comps, adjacency, ground, "test", "test.SLDASM")
    joint, = build_model(graph, base_hint=a.Name2).joints
    assert joint.jtype == "prismatic"
    assert np.abs(joint.axis) == pytest.approx(Y)


def test_recovered_part_mate_is_not_also_an_assembly_mate(monkeypatch):
    a, b, comps = _two_parts()
    assembly = SimpleNamespace(Name2="assembly", GetPathName=lambda: "test.SLDASM")
    mate = _coincident_plane(assembly, b, Y)
    mate.Name = "Coincident1"
    a.GetMates = b.GetMates = lambda: [mate]
    doc = SimpleNamespace(GetComponents=lambda _: [a, b], GetPathName=assembly.GetPathName)
    monkeypatch.setattr("sw2robot.exporter.modelparts.com_parts.as_iface", lambda obj, _, **kwargs: obj)
    adjacency, ground = build_mate_graph(doc, comps)
    graph = to_graph_state(comps, adjacency, ground, "test", "test.SLDASM")
    assert len(graph.edges) == 1
    assert graph.ground == [b.Name2]
    assert graph.assembly_mates == {}


@pytest.mark.parametrize("fixed_carrier", [True, False])
def test_datum_follows_rotated_moving_subassembly(monkeypatch, tmp_path, fixed_carrier):
    carrier, moving, children = _two_parts()
    children[0].fixed = fixed_carrier
    carrier_datums = [] if fixed_carrier else [
        _coincident_plane(carrier, None, n) for n in (X, Y, Z)
    ]
    internal_mates = [_coincident_plane(carrier, moving, n) for n in (X, Z)]
    datum = _coincident_plane(moving, None, Y)
    sub_edges, sub_ground = _extract(
        monkeypatch, children, carrier, moving, internal_mates, [datum], a_datums=carrier_datums,
    )
    base, unit, comps = _two_parts()
    comps[1].is_subassembly = True
    comps[1].part_path = "unit.SLDASM"
    comps[1].world[:3, :3] = [[0, -1, 0], [1, 0, 0], [0, 0, 1]]
    top_edges, ground = _extract(
        monkeypatch, comps, base, unit,
        [_coincident_plane(base, unit, n) for n in (Y, Z)], [],
    )
    graph = to_graph_state(comps, top_edges, ground, "test", "test.SLDASM",
                           subassemblies={"unit.SLDASM": (children, sub_edges, sub_ground)})
    path = tmp_path / "graph.json"
    graph.save(path)
    model = build_model(GraphState.load(path), base_hint=base.Name2)
    outer, inner = model.joints
    assert (outer.parent, outer.child, outer.jtype) == ("a", "b__a", "prismatic")
    assert np.abs(outer.axis) == pytest.approx(X)
    assert (inner.parent, inner.child, inner.jtype) == ("b__a", "b__b", "fixed")


def test_outer_datum_holds_nested_part_without_pinning_instance(monkeypatch):
    carrier, moving, children = _two_parts()
    sub_edges, sub_ground = _extract(
        monkeypatch, children, carrier, moving,
        [_coincident_plane(carrier, moving, n) for n in (X, Z)], [],
    )
    base, unit, comps = _two_parts()
    comps[1].is_subassembly = True
    comps[1].part_path = "unit.SLDASM"
    nested = SimpleNamespace(Name2=f"{unit.Name2}/{moving.Name2}")
    top_edges, ground = _extract(
        monkeypatch, comps, base, unit, [], [_coincident_plane(nested, None, n) for n in (X, Y, Z)],
    )
    graph = to_graph_state(comps, top_edges, ground, "test", "test.SLDASM",
                           subassemblies={"unit.SLDASM": (children, sub_edges, sub_ground)})
    model = build_model(graph, base_hint=base.Name2)
    outer, inner = model.joints
    assert (outer.parent, outer.child, outer.jtype) == ("a", "b__b", "fixed")
    assert (inner.parent, inner.child, inner.jtype) == ("b__b", "b__a", "prismatic")
    assert np.abs(inner.axis) == pytest.approx(Y)
