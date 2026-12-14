import json
import shutil
from pathlib import Path
from types import SimpleNamespace

from test_representation_policy import _comp, _graph

from sw2robot.exporter.export import build
from sw2robot.exporter.model import build_model, capture_deep_worlds
from sw2robot.exporter.representation import RepresentationPolicy
from sw2robot.exporter.state import GraphState, SubGraph


def test_rigid_solving_requires_opt_in():
    data = _graph().model_dump()
    data["components"][1]["solving"] = "rigid"
    graph = GraphState.model_validate(data)

    assert RepresentationPolicy.from_config(graph, {}).decide("servo-1").expand
    config = {"respect_cad_solving": True}
    assert RepresentationPolicy.from_config(graph, config).decide("servo-1").whole
    assert RepresentationPolicy.for_variant(
        graph, config, {}, "auto").decide("servo-1").whole
    config["expand"] = ["servo-1"]
    assert RepresentationPolicy.from_config(graph, config).decide("servo-1").expand
    model = build_model(graph, config=config)
    assert all(joint.jtype == "fixed" for joint in model.joints)


def test_legacy_graph_uses_motion_inference_with_opt_in():
    policy = RepresentationPolicy.from_config(_graph(), {"respect_cad_solving": True})
    assert policy.decide("servo-1").expand


def test_root_context_solving_is_per_occurrence(monkeypatch):
    monkeypatch.setattr("sw2robot.exporter.model.as_iface", lambda obj, _: obj)
    graph = _graph()
    servo = graph.components.pop(1)
    wrapper = "wrapper.SLDASM"
    graph.subassemblies[wrapper] = SubGraph(components=[servo], edges=[], ground=[])
    graph.components.extend([_comp("first", part_path=wrapper),
                             _comp("second", part_path=wrapper)])
    flat = [
        SimpleNamespace(Name2=f"{name}/servo-1", GetPathName=servo.part_path,
                        Solving=mode, Visible=True)
        for name, mode in (("first", 0), ("second", 1))
    ]
    doc = SimpleNamespace(GetComponents=lambda _: flat)
    capture_deep_worlds(doc, solving_out=graph.deep_solving)
    graph = GraphState.model_validate_json(graph.model_dump_json())
    assert graph.deep_solving == {"first/servo-1": "rigid", "second/servo-1": "flexible"}
    policy = RepresentationPolicy.from_config(graph, {"respect_cad_solving": True})
    assert policy.decide("first").whole
    assert policy.decide("second").expand


def test_default_package_bytes_ignore_cad_flag(tmp_path):
    fixture = Path(__file__).resolve().parents[1] / "examples" / "jefy"
    pkg = tmp_path / "jefy"
    shutil.copytree(fixture / "meshes", pkg / "meshes")
    shutil.copy2(fixture / "graph.json", pkg)
    graph_path = pkg / "graph.json"
    build(str(pkg))

    def package_bytes():
        return {path.relative_to(pkg): path.read_bytes()
                for path in pkg.rglob("*") if path.is_file() and path != graph_path}

    before = package_bytes()
    data = json.loads(graph_path.read_text(encoding="utf-8"))
    for component in data["components"]:
        if component.get("is_subassembly"):
            component["solving"] = "rigid"
    graph_path.write_text(json.dumps(data), encoding="utf-8")
    assert any(component.get("solving") == "rigid" for component in data["components"])
    build(str(pkg))
    after = package_bytes()
    assert after == before
    print(f"jefy: {len(after)} files, {sum(map(len, after.values()))} identical bytes")

