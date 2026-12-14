from sw2robot.exporter.representation import RepresentationPolicy
from sw2robot.exporter.model import build_model
from sw2robot.exporter.state import GraphState

from test_representation_policy import _graph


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

def test_default_package_bytes_ignore_cad_flag(tmp_path):
    import json
    from pathlib import Path

    from sw2robot.exporter.export import build

    from test_golden_cad_pipeline import _fresh_pkg

    pkg = _fresh_pkg(tmp_path)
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
    assert Path(build(str(pkg))).is_file()
    assert package_bytes() == before

