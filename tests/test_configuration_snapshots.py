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

    from sw2robot.exporter import snapshots

    before = (out / "configurations.yaml").read_bytes()
    (out / "meshes/wheel").write_bytes(b"existing")
    monkeypatch.setattr(snapshots, "write", lambda *_: pytest.fail("index write"))
    with pytest.raises(pytest.fail.Exception, match="index write"):
        export.extract("demo.SLDASM", tmp_path, sw=sw, configuration="三輪")
    assert (out / "configurations.yaml").read_bytes() == before
    assert (out / "meshes/wheel").read_bytes() == b"existing"
    assert (out / index["snapshots"]["Default"] / "meshes/wheel").read_bytes() == b"Default"


@pytest.mark.parametrize("names", [["A", "a"], ["動", "動"], ["", "A"], ["A", "  "], [None]])
def test_bad_names_never_capture(tmp_path, names):
    from sw2robot.exporter import snapshots

    with pytest.raises(ValueError, match="empty or duplicate"):
        snapshots.capture(tmp_path, names, None, pytest.fail, print)
    assert not list(tmp_path.iterdir())


def test_failed_rebuild_closes_copy_without_publishing(tmp_path, monkeypatch):
    active = SimpleNamespace(Name="Default")

    def switch(name):
        active.Name = name
        return True

    doc = SimpleNamespace(GetConfigurationNames=lambda: ["Default", "三輪"],
                          ConfigurationManager=SimpleNamespace(ActiveConfiguration=active),
                          ShowConfiguration2=switch, EditRebuild3=lambda: False)
    closed = []
    sw = SimpleNamespace(open_copy=lambda _: doc, close_doc=closed.append)
    monkeypatch.setattr(export, "as_iface", lambda d, _: d)
    with pytest.raises(ValueError, match=r"rebuild.*三輪"):
        export._extract_into(sw, "demo.SLDASM", tmp_path, tmp_path / "meshes",
                             "demo", print, configuration="三輪")
    assert closed == [doc]
    assert not list(tmp_path.iterdir())


def test_single_configuration_keeps_original_layout(monkeypatch, tmp_path):
    sw = SimpleNamespace(api_batch=contextlib.nullcontext,
                         app=SimpleNamespace(GetConfigurationNames=lambda path: ["Default"]))
    monkeypatch.setattr(export, "solidworks_job_lock", lambda **kw: contextlib.nullcontext())
    calls = []
    monkeypatch.setattr(export, "_extract_into", lambda *args, **kw: calls.append(args[2:4]))
    pkg = Path(export.extract("demo.SLDASM", tmp_path, sw=sw))
    assert calls == [(str(pkg), str(pkg / "meshes"))]
    assert list(pkg.iterdir()) == [pkg / "meshes"]


def test_offline_selection_rebuilds_geometry_and_keeps_layers(tmp_path):
    import shutil
    import xml.etree.ElementTree as ET

    from sw2robot.exporter import snapshots

    fixture = Path(__file__).parent / "fixtures/ros_examples/4_WHEELER"
    graph = json.loads((fixture / "graph.json").read_bytes())
    names = ["Default", "三輪"]

    def capture(dest, name):
        shutil.copytree(fixture / "meshes", dest / "meshes", dirs_exist_ok=True)
        state = dict(graph, configuration=name or "Default", configurations=names)
        if name == "三輪":
            state["components"] = graph["components"][:-1]
            state["edges"] = []
            state["sw2urdf_config_xml"] = None
        (dest / "graph.json").write_text(json.dumps(state), encoding="utf-8")

    snapshots.capture(tmp_path, names, None, capture, print)
    robot = graph["robot_name"]
    cfg = tmp_path / (robot + ".joints.yaml")
    cfg.write_bytes("configurations:\r\n  三輪: {root_link_name: tripod} # keep\r\n".encode())
    original = cfg.read_bytes()
    for name, count in (("Default", 5), ("三輪", 4), ("Default", 5)):
        caches = [Path(str(mesh) + ".glb") for mesh in (tmp_path / "meshes").glob("*.3dxml")]
        if name == "三輪":
            assert caches
            for cache in caches:
                cache.write_bytes(b"stale")
        snapshots.write(tmp_path, {**snapshots.read(tmp_path), "active": name})
        export.build(str(tmp_path), check_geometry=False)
        tree = ET.parse(tmp_path / "urdf" / (robot + ".urdf"))
        assert len(tree.findall("link/visual")) == count
        assert (tree.find("link[@name='tripod']") is not None) == (name == "三輪")
        assert cfg.read_bytes() == original
        assert not any(cache.exists() for cache in caches)
