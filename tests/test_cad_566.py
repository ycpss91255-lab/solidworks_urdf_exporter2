from sw2robot.exporter.mate_relation import mate_relation

from test_representation_policy import _hinge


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
    for edge in data["edges"]:
        for mate in edge.get("mates") or []:
            if mate["type"] == "CONCENTRIC":
                mate["lock_rotation"] = True
    graph_path.write_text(json.dumps(data), encoding="utf-8")
    assert Path(build(str(pkg))).is_file()
    assert package_bytes() == before

