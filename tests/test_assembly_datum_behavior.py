"""Exercise joint types produced by assembly datum constraints."""
from types import SimpleNamespace

import numpy as np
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


@pytest.mark.parametrize(("kind", "moving_type", "normal"), [
    pytest.param(2, LINE, X, id="line-perpendicular-to-plane"),
    pytest.param(6, PLANE, X, id="zero-angle"),
    pytest.param(6, PLANE, [-1.0, 0.0, 0.0], id="straight-angle"),
])
def test_aligned_assembly_orientation_datum_locks_hinge(monkeypatch, kind, moving_type, normal):
    a, b, comps = _two_parts()
    hinge = [_mate(1, a, b, CYL, CYL, Z), _coincident_plane(a, b, Z)]
    datum = _orient(kind, b)
    datum.MateEntity(0).ReferenceType = moving_type
    datum.MateEntity(1).EntityParams[3:6] = normal
    adj, ground = _extract(monkeypatch, comps, a, b, hinge, [datum])
    joint, = build_model(to_graph_state(comps, adj, ground, "t", "t.SLDASM"),
                         base_hint=a.Name2).joints
    assert joint.jtype == "fixed"


@pytest.mark.parametrize(("normal", "bounds", "expected"), [
    pytest.param(Y, (1.0, 2.0, np.pi / 2), (1.0 - np.pi / 2, 2.0 - np.pi / 2),
                 id="unsigned-angle"),
    pytest.param(X, (0.0, 1.0, 0.0), (-1.0, 1.0), id="parallel-normals"),
    pytest.param((-0.5, np.sqrt(3) / 2, 0), (0.0, 1.6, np.pi / 3),
                 (np.pi / 3 - 1.6, np.pi / 3), id="supplementary-normals"),
])
def test_assembly_limit_angle_preserves_hinge_travel(monkeypatch, normal, bounds, expected):
    a, b, comps = _two_parts()
    hinge = [_mate(1, a, b, CYL, CYL, Z), _coincident_plane(a, b, Z)]
    datum = _orient(6, b)
    datum.MateEntity(1).EntityParams[3:6] = normal
    datum.GetDefinition = lambda: SimpleNamespace(
        MinimumAngle=bounds[0], MaximumAngle=bounds[1], Angle=bounds[2],
    )
    adj, ground = _extract(monkeypatch, comps, a, b, hinge, [datum])
    joint, = build_model(to_graph_state(comps, adj, ground, "t", "t.SLDASM"),
                         base_hint=a.Name2).joints
    assert joint.jtype == "revolute"
    expected = expected if joint.axis[2] < 0 else (-expected[1], -expected[0])
    assert (joint.lower, joint.upper) == pytest.approx(expected)


@pytest.mark.parametrize(("part_type", "assembly_type"), [
    pytest.param(LINE, PLANE, id="part-edge-asm-plane"),
    pytest.param(PLANE, LINE, id="part-face-asm-axis"),
])
def test_assembly_line_plane_limit_angle_leaves_hinge_unlimited(
    monkeypatch, part_type, assembly_type,
):
    a, b, comps = _two_parts()
    hinge = [_mate(1, a, b, CYL, CYL, Z), _coincident_plane(a, b, Z)]
    datum = _orient(6, b)
    datum.MateEntity(0).ReferenceType = part_type
    datum.MateEntity(1).ReferenceType = assembly_type
    # The line and plane normal are 60 degrees apart.
    datum.MateEntity(1).EntityParams[3:6] = [0.5, np.sqrt(3) / 2, 0.0]
    datum.GetDefinition = lambda: SimpleNamespace(
        MinimumAngle=np.radians(10), MaximumAngle=np.radians(80), Angle=np.radians(30),
    )
    adj, ground = _extract(monkeypatch, comps, a, b, hinge, [datum])
    graph = to_graph_state(comps, adj, ground, "t", "t.SLDASM")
    joint, = build_model(graph, base_hint=a.Name2).joints
    assert joint.jtype == "revolute"
    assert (joint.lower, joint.upper) == pytest.approx((-np.pi, np.pi))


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
