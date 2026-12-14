import json
from types import SimpleNamespace

import numpy as np
import pytest
from test_golden_cad_pipeline import _fresh_pkg
from test_representation_policy import _graph, _hinge

from sw2robot.exporter.export import build
from sw2robot.exporter.mate_relation import mate_relation
from sw2robot.exporter.model import (
    _attach_limit_joint,
    build_mate_graph,
    build_model,
    to_graph_state,
)
from sw2robot.exporter.state import GraphState


@pytest.mark.parametrize("locked", [True, False, None])
def test_extraction_records_concentric_lock(monkeypatch, locked):
    parts = [SimpleNamespace(Name2=name, name=name) for name in ("base", "horn")]
    entities = [SimpleNamespace(ReferenceComponent=part, ReferenceType=4,
                                EntityParams=[0, 0, 0, 0, 0, 1, 0.01])
                for part in parts]
    mate = SimpleNamespace(Type=1, GetMateEntityCount=lambda: 2,
                           MateEntity=entities.__getitem__)
    definition = SimpleNamespace(LockRotation=locked)
    feature = SimpleNamespace(GetDefinition=lambda: definition)

    def as_iface(obj, iface, *, query=False):
        if iface == "IFeature":
            assert obj is mate and query
            return feature
        return obj

    monkeypatch.setattr("sw2robot.exporter.model.as_iface", as_iface)
    for part in parts:
        part.GetMates = lambda: [mate]
    doc = SimpleNamespace(GetComponents=lambda _: parts)
    adjacency, ground = build_mate_graph(doc, parts)
    graph = to_graph_state([], adjacency, ground, "test", "test.SLDASM")
    edge, = GraphState.model_validate_json(graph.model_dump_json()).edges
    assert [mate.lock_rotation for mate in edge.mates] == [locked, locked]


def test_concentric_rotation_lock_requires_opt_in():
    edge = _hinge("case", "horn", 0.01)
    mates = [mate.model_dump() for mate in edge.mates]
    mates[0]["lock_rotation"] = True
    rec = {"types": edge.types, "mates": mates}

    assert mate_relation(rec).jtype == "revolute"
    assert mate_relation({**rec, "respect_cad_lock_rotation": True}).jtype == "fixed"


def test_concentric_rotation_lock_fully_constrains_pair():
    edge = _hinge("case", "shaft", 0.01, face=False)
    mate = {**edge.mates[0].model_dump(), "lock_rotation": True}
    rec = {"types": edge.types, "mates": [mate], "respect_cad_lock_rotation": True}
    assert mate_relation(rec).dof == "rigid"


def test_build_respects_locks_in_auto_and_expanded_subassemblies():
    data = _graph().model_dump()
    data["subassemblies"]["servo.SLDASM"]["edges"][0]["mates"][0]["lock_rotation"] = True
    graph = GraphState.model_validate(data)
    assert any(joint.jtype == "revolute" for joint in build_model(graph).joints)
    config = {"respect_cad_lock_rotation": True}
    assert any(c.link_name == "servo_1" for c in build_model(graph, config=config).components)
    config["expand"] = ["servo-1"]
    assert all(joint.jtype == "fixed" for joint in build_model(graph, config=config).joints)


def test_limit_angle_prefers_unlocked_concentric_pivot():
    unlocked = _hinge("case", "horn", 0.01).mates[0].model_dump()
    locked = {**unlocked, "points": [[1, 0, 0]] * 2, "lock_rotation": True}
    rec = {"types": ["CONCENTRIC"] * 2, "mates": [locked, unlocked],
           "respect_cad_lock_rotation": True}
    adjacency = {frozenset(("case", "horn")): rec}
    _attach_limit_joint(adjacency, "case", "horn", "revolute",
                        np.array([0, 1, 0]), np.array([0, 0, 1]), -0.5, 0.5)
    assert mate_relation(rec).jtype == "revolute"
    np.testing.assert_allclose(mate_relation(rec).joint[1][0], [0, 0, 0])


def test_default_package_bytes_ignore_cad_flag(tmp_path):
    pkg = _fresh_pkg(tmp_path)
    graph_path = pkg / "graph.json"
    build(str(pkg))

    def package_bytes():
        return {path.relative_to(pkg): path.read_bytes()
                for path in pkg.rglob("*") if path.is_file() and path != graph_path}

    before = package_bytes()
    data = json.loads(graph_path.read_text(encoding="utf-8"))
    flagged = 0
    for edge in data["edges"]:
        for mate in edge.get("mates") or []:
            if mate["type"] == "CONCENTRIC":
                mate["lock_rotation"] = True
                flagged += 1
    assert flagged
    graph_path.write_text(json.dumps(data), encoding="utf-8")
    build(str(pkg))
    after = package_bytes()
    assert after == before
    print(f"fingertip: {len(after)} files, {sum(map(len, after.values()))} identical bytes")

