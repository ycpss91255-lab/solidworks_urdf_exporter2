"""Exercise joint types produced by assembly datum constraints."""
from types import SimpleNamespace

import pytest
from test_assembly_plane_mate import _coincident_plane, _extract, _mate, _two_parts
from test_classify_geo import CYL, LINE, PLANE, POINT, O, X, Y, Z

from sw2robot.exporter.model import build_model, to_graph_state


@pytest.mark.parametrize(("kind", "types", "direction", "expected"), [
    pytest.param(0, (PLANE, PLANE), Y, "fixed", id="plane-blocks"),
    pytest.param(1, (CYL, LINE), X, "fixed", id="axis-blocks"),
    pytest.param(0, (POINT, POINT), O, "fixed", id="point-blocks"),
    pytest.param(0, (PLANE, PLANE), X, "prismatic", id="redundant-plane-control"),
])
def test_assembly_datum_changes_joint_type(monkeypatch, kind, types, direction, expected):
    a, b, comps = _two_parts()
    mates = [_coincident_plane(a, b, n) for n in (X, Z)]
    adj, ground = _extract(monkeypatch, comps, a, b, mates,
                           [_mate(kind, b, None, *types, direction)])
    joint, = build_model(to_graph_state(comps, adj, ground, "t", "t.SLDASM"),
                         base_hint=a.Name2).joints
    assert joint.jtype == expected


def _orient(kind, part):
    """PERPENDICULAR/ANGLE between a part face (normal X) and an assembly plane (normal Y)."""
    ents = [SimpleNamespace(ReferenceComponent=owner, ReferenceType=PLANE,
                            EntityParams=[*O, *n, 0.01, 0.0])
            for owner, n in ((part, X), (None, Y))]
    return SimpleNamespace(Type=kind, GetMateEntityCount=lambda: 2,
                           MateEntity=ents.__getitem__)


@pytest.mark.parametrize("kind", [2, 6], ids=["perpendicular", "angle"])
def test_toplevel_orientation_datum_locks_hinge(monkeypatch, kind):
    a, b, comps = _two_parts()
    hinge = [_mate(1, a, b, CYL, CYL, Z), _coincident_plane(a, b, Z)]
    adj, ground = _extract(monkeypatch, comps, a, b, hinge, [_orient(kind, b)])
    joint, = build_model(to_graph_state(comps, adj, ground, "t", "t.SLDASM"),
                         base_hint=a.Name2).joints
    assert joint.jtype == "fixed"


def test_assembly_limit_angle_preserves_hinge_travel(monkeypatch):
    a, b, comps = _two_parts()
    hinge = [_mate(1, a, b, CYL, CYL, Z), _coincident_plane(a, b, Z)]
    datum = _orient(6, b)
    datum.GetDefinition = lambda: SimpleNamespace(
        MinimumAngle=1.0, MaximumAngle=2.0, Angle=1.5,
    )
    adj, ground = _extract(monkeypatch, comps, a, b, hinge, [datum])
    joint, = build_model(to_graph_state(comps, adj, ground, "t", "t.SLDASM"),
                         base_hint=a.Name2).joints
    assert joint.jtype == "revolute"
    assert (joint.lower, joint.upper) == pytest.approx((-0.5, 0.5))


@pytest.mark.parametrize("redundant", [False, True], ids=["orient-only", "orient-plus-plane"])
@pytest.mark.parametrize("kind", [2, 6], ids=["perpendicular", "angle"])
def test_subassembly_orientation_datum_stays_locked(monkeypatch, kind, redundant):
    carrier, moving, children = _two_parts()
    hinge = [_mate(1, carrier, moving, CYL, CYL, Z), _coincident_plane(carrier, moving, Z)]
    datums = [_orient(kind, moving)]
    if redundant:
        datums.append(_coincident_plane(moving, None, Z))
    sub_edges, sub_ground = _extract(monkeypatch, children, carrier, moving, hinge, datums)
    base, unit, comps = _two_parts()
    comps[1].is_subassembly = True
    comps[1].part_path = "unit.SLDASM"
    top, ground = _extract(monkeypatch, comps, base, unit,
                           [_coincident_plane(base, unit, n) for n in (X, Y, Z)], [])
    graph = to_graph_state(comps, top, ground, "t", "t.SLDASM",
                           subassemblies={"unit.SLDASM": (children, sub_edges, sub_ground)})
    joints = build_model(graph, base_hint=base.Name2).joints
    assert [j.jtype for j in joints] == ["fixed", "fixed"]

