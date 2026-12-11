"""Exercise assembly-owned mate geometry through extraction and model building."""

from types import SimpleNamespace

import numpy as np
import pytest
from test_classify_geo import PLANE, O, X, Y, Z

from sw2robot.exporter.model import (
    Component,
    build_mate_graph,
    build_model,
    to_graph_state,
)


def _coincident_plane(left, right, normal):
    entities = [
        SimpleNamespace(
            ReferenceComponent=owner,
            ReferenceType=PLANE,
            EntityParams=[*O, *normal, 0.0, 0.0],
        )
        for owner in (left, right)
    ]
    return SimpleNamespace(
        Type=0, GetMateEntityCount=lambda: len(entities), MateEntity=entities.__getitem__,
    )


@pytest.mark.parametrize(("assembly_normal", "expected"), [
    pytest.param(None, "prismatic", id="part-faces-only"),
    pytest.param(X, "prismatic", id="redundant-assembly-plane"),
    pytest.param(Y, "fixed", id="blocking-assembly-plane"),
])
def test_assembly_plane_blocks_remaining_slide(monkeypatch, assembly_normal, expected):
    monkeypatch.setattr("sw2robot.exporter.model.as_iface", lambda obj, _: obj)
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
