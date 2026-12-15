"""One CAD run must leave every assembly configuration usable offline."""
import contextlib
import json
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

from sw2robot.exporter import export


@pytest.mark.parametrize("names", [["Default", "三輪"], ["三輪", "Default"]])
def test_extract_indexes_each_configuration(tmp_path, monkeypatch, names):
    sw = SimpleNamespace(api_batch=contextlib.nullcontext,
                         app=SimpleNamespace(GetConfigurationNames=lambda path: names))
    monkeypatch.setattr(export, "solidworks_job_lock", 
                        lambda **kw: contextlib.nullcontext())
    calls = []

    def capture(sw, source, pkg, meshes, robot, *args, configuration=None, **kw):
        active = configuration or "Default"
        calls.append(active)
        Path(pkg, "graph.json").write_text(json.dumps({
            "configuration": active, "configurations": names, "robot_name": robot,
        }), encoding="utf-8")
        Path(meshes, "wheel").write_bytes(active.encode())

    monkeypatch.setattr(export, "_extract_into", capture)
    out = tmp_path / "demo"
    out.mkdir()
    overrides = out / "demo.joints.yaml"
    original = "configurations:\r\n  三輪: {}  # keep\r\n".encode()
    overrides.write_bytes(original)
    export.extract("demo.SLDASM", tmp_path, sw=sw)
    assert sorted(calls) == sorted(names)
    index = yaml.safe_load((out / "configurations.yaml").read_bytes())
    assert index["active"] == "Default"
    assert list(index["snapshots"]) == names
    for name, rel in index["snapshots"].items():
        assert (out / rel / "meshes/wheel").read_bytes() == name.encode()
    assert overrides.read_bytes() == original
