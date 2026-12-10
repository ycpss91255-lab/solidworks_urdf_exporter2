"""CAD provenance checks using an official export and synthetic source files."""
import hashlib
import json
from pathlib import Path

from test_expand import _get_json, _server, make_graph

from sw2robot.exporter.cad_source import (
    MANIFEST_FILE,
    check_manifest,
    make_manifest,
    manifest_bytes,
    operation_report,
    public_manifest,
    save_manifest,
)
from sw2robot.exporter.check import main
from sw2robot.exporter.package_revision import REVISION_FILE
from sw2robot.exporter.ros_export import write_ros_description_package
from sw2robot.exporter.state import GraphState


def test_cad_source_detects_one_changed_part(tmp_path, capsys):
    official = Path(__file__).parents[1] / "examples" / "fingertip"
    graph = GraphState.load(official / "graph.json")
    server = _server(tmp_path, graph, "")
    work = server.pkg
    source = tmp_path / "cad"
    source.mkdir()
    assembly = source / "fingertip.SLDASM"
    part = source / "finger.SLDPRT"
    for file in (assembly, part):
        file.write_bytes(b"CAD")
    references = [(part, "Machined"), (part, "Default"), (part, "Machined")]
    manifest = make_manifest(work, assembly, "Default", references, "34.0", "0.1")
    digest = hashlib.sha256(b"CAD").hexdigest()
    assert [(file["path"], file["configurations"], file["sha256"])
            for file in manifest["files"]] == [
        ("finger.SLDPRT", ["Default", "Machined"], digest),
        ("fingertip.SLDASM", ["Default"], digest),
    ]
    assert check_manifest(manifest, work)["status"] == "unchanged"
    save_manifest(work, manifest)
    assert operation_report(work, "t")["status"] == "unchanged"
    part.write_bytes(b"CaD")
    changed = [{"path": "finger.SLDPRT", "status": "changed",
                "configurations": ["Default", "Machined"]}]
    assert main([str(work), "--cad-source", "--json"]) == 1
    report = json.loads(capsys.readouterr().out)
    assert report["changes"] == changed
    with server as (base, _):
        assert _get_json(base, "/api/info")[1]["cad_source"] == report
        assert _get_json(base, "/api/cad_source?last=1") == (200, report)
        assert _get_json(base, "/api/cad_source") == (200, report)

    name = "cad_example"
    destination = tmp_path / "output"
    kwargs = {"ros_version": 2, "package_revision": True, "pkg_name": name}
    package = Path(write_ros_description_package(work, "t", destination, **kwargs))
    exported = package / "urdf" / MANIFEST_FILE
    assert (exported.parent / REVISION_FILE).is_file()
    baseline = exported.read_bytes()
    assert baseline == manifest_bytes(public_manifest(manifest))
    assert b"\r" not in baseline
    assert str(tmp_path).encode() not in baseline
    assert check_manifest(json.loads(baseline), work, source_root=source)["changes"] == changed
    write_ros_description_package(work, "t", destination, **kwargs)
    assert exported.read_bytes() == baseline

    next_manifest = make_manifest(work, assembly, "Default", reversed(references), "34.0", "0.1")
    save_manifest(work, next_manifest)
    write_ros_description_package(work, "t", destination, **kwargs)
    next_files = json.loads(exported.read_bytes())["files"]
    assert next_files[0]["sha256"] == hashlib.sha256(b"CaD").hexdigest()
    assert next_files[1] == json.loads(baseline)["files"][1]

    part.unlink()
    (source / "new.SLDPRT").touch()
    assert [(item["path"], item["status"])
            for item in check_manifest(next_manifest, work)["changes"]] == [
        ("finger.SLDPRT", "missing"), ("new.SLDPRT", "new"),
    ]


def test_installed_mount_reports_its_own_changed_cad(tmp_path, monkeypatch):
    parent_cad = tmp_path / "parent"
    parent_cad.mkdir()
    assembly = parent_cad / "parent.SLDASM"
    assembly.write_bytes(b"parent")
    child_cad = parent_cad / "child"
    child_cad.mkdir()
    child = child_cad / "servo_unit.SLDASM"
    child.write_bytes(b"child")
    part = child_cad / "horn.SLDPRT"
    part.write_bytes(b"horn")

    graph = make_graph()
    component = graph.components[1]
    graph.subassemblies[str(child)] = graph.subassemblies.pop(component.part_path)
    component.part_path = str(child)
    server = _server(tmp_path, graph, "packages: {servo-1: servo_description}\n")
    save_manifest(server.pkg, make_manifest(
        server.pkg, assembly, "Default", [(child, "Closed")], "34.0", "0.1"
    ))
    install = tmp_path / "install"
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(install))
    share = install / "share"
    marker = share / "ament_index/resource_index/packages/servo_description"
    marker.parent.mkdir(parents=True)
    marker.touch()
    urdf = share / "servo_description/urdf"
    urdf.mkdir(parents=True)
    child_manifest = make_manifest(urdf, child, "Closed", [(part, "Short")], "34.0", "0.1")
    (urdf / MANIFEST_FILE).write_bytes(manifest_bytes(public_manifest(child_manifest)))
    part.write_bytes(b"Horn")
    with server as (base, _):
        code, report = _get_json(base, "/api/cad_source")
    assert code == 200
    assert report["status"] == "unchanged"
    assert report["changes"] == []
    assert report["mounts"] == {"servo-1": {
        "package": "servo_description",
        "status": "changed",
        "changes": [{"path": "horn.SLDPRT", "status": "changed", "configurations": ["Short"]}],
    }}

def test_extract_records_loaded_cad_sources(tmp_path, monkeypatch):
    from contextlib import nullcontext
    from types import SimpleNamespace

    from sw2robot.exporter import export, model
    from sw2robot.exporter.cad_source import load_manifest
    from sw2robot.exporter.swcom import SolidWorks

    sources = tmp_path / "cad"
    copies = tmp_path / "copies"
    sources.mkdir()
    copies.mkdir()
    docs = {}
    originals = {}

    def document(filename, config):
        original = sources / filename
        original.write_text(f"original {filename}", encoding="utf-8")
        copied = copies / filename
        copied.write_text(f"loaded {filename}", encoding="utf-8")
        active = SimpleNamespace(Name=config)
        doc = SimpleNamespace(
            GetPathName=lambda: str(copied),
            ConfigurationManager=SimpleNamespace(ActiveConfiguration=active),
            ShowConfiguration2=lambda name: setattr(active, "Name", name) is None,
            GetComponents=lambda _top_only: [],
        )
        docs[original] = doc
        originals[str(copied)] = str(original)
        return original, doc

    def component(name, doc, config):
        return SimpleNamespace(
            Name2=name, GetModelDoc2=lambda: doc, GetPathName=doc.GetPathName,
            ReferencedConfiguration=config, GetSuppression=lambda: 2, Visible=True,
        )

    assembly, root = document("fingertip.SLDASM", "Default")
    _, module = document("hinge.SLDASM", "Idle")
    part, finger = document("finger.SLDPRT", "Saved")
    _, base = document("base.SLDPRT", "Default")
    module_instance = component("hinge-1", module, "Active")
    top_components = [module_instance, component("base-1", base, "Cast")]
    root.GetComponents = lambda top_only: top_components if top_only else [
        *top_components, component("hinge-1/finger-2", finger, "Polished"),
    ]
    module.GetComponents = lambda _top_only: [component("finger-1", finger, "Machined")]

    sw = SolidWorks.__new__(SolidWorks)
    sw._source_copies = originals
    sw.app = SimpleNamespace(RevisionNumber=lambda: "34.0")
    sw.open_copy = lambda path: docs[Path(path)]
    sw.close_doc = lambda _doc: None
    for namespace in (export, model):
        monkeypatch.setattr(namespace, "as_iface", lambda obj, _iface: obj)
    for name in ("export_meshes", "export_subgraph_meshes"):
        monkeypatch.setattr(export, name, lambda *args, **kwargs: 0)
    monkeypatch.setattr(export, "export_part_mesh", lambda *args: None)
    monkeypatch.setattr(export, "solidworks_job_lock", lambda **kwargs: nullcontext())

    for source, expected in [
        (assembly, {"base.SLDPRT": ["Cast"], "finger.SLDPRT": ["Machined", "Polished"],
                    "fingertip.SLDASM": ["Default"], "hinge.SLDASM": ["Active"]}),
        (part, {"finger.SLDPRT": ["Saved"]}),
    ]:
        # The part extractor opens a fresh document with its saved configuration.
        finger.ConfigurationManager.ActiveConfiguration.Name = "Saved"
        out = tmp_path / (source.stem + "-output")
        export.extract(str(source), out_dir=str(out), sw=sw)
        work = out / source.stem
        manifest = load_manifest(work / MANIFEST_FILE)
        assert manifest["header"]["cad_version"] == "34.0"
        assert {item["path"]: item["configurations"] for item in manifest["files"]} == expected
        for item in manifest["files"]:
            loaded_bytes = (copies / item["path"]).read_bytes()
            assert item["sha256"] == hashlib.sha256(loaded_bytes).hexdigest()
            assert "external" not in item
