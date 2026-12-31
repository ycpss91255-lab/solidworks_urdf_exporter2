"""CAD provenance checks using an official export and synthetic source files."""
import hashlib
import json
import shutil
from collections import Counter
from pathlib import Path

import pytest
from test_expand import _get_json, _server, make_graph

from sw2robot.exporter.cad_source import (
    MANIFEST_FILE,
    check_manifest,
    check_package,
    make_manifest,
    manifest_bytes,
    operation_report,
    public_manifest,
    save_manifest,
)
from sw2robot.exporter.check import main
from sw2robot.exporter.package_mounts import package_instances
from sw2robot.exporter.package_revision import (
    REVISION_FILE,
    package_revision_diagnostic,
    revision_metadata,
)
from sw2robot.exporter.ros_export import (
    save_ros_package_destination,
    write_ros_description_package,
)
from sw2robot.exporter.state import GraphState, SubGraph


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
    assert not list(package.rglob("sw2robot_*.json"))
    exported = work / MANIFEST_FILE
    assert (exported.parent / REVISION_FILE).is_file()
    baseline = exported.read_bytes()
    assert baseline == manifest_bytes(manifest)
    assert b"\r" not in baseline
    assert str(tmp_path).encode() not in baseline
    assert check_manifest(json.loads(baseline), work, source_root=source)["changes"] == changed
    (package / "urdf" / MANIFEST_FILE).write_bytes(baseline)
    (package / "urdf" / REVISION_FILE).write_bytes((work / REVISION_FILE).read_bytes())
    write_ros_description_package(work, "t", destination, **kwargs)
    assert not list(package.rglob("sw2robot_*.json"))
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


@pytest.mark.parametrize("legacy", [False, True])
def test_installed_mount_reports_its_own_changed_cad(tmp_path, monkeypatch, legacy):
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
    other_part = parent_cad / "horn.SLDPRT"
    other_part.write_bytes(b"other horn")

    official = Path(__file__).parents[1] / "examples" / "fingertip"
    child_graph = GraphState.load(official / "graph.json")
    graph = make_graph()
    component = graph.components[1]
    graph.subassemblies.pop(component.part_path)
    graph.subassemblies[str(child)] = SubGraph.model_validate(child_graph.model_dump())
    component.part_path = str(child)
    config = ("packages: {servo-1: servo_description}\n" if legacy else
              "packages: {servo-1: {package: servo_description, work_dir: ../child-work}}\n")
    server = _server(tmp_path, graph, config)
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
    work = server.pkg.parent / "child-work"
    work.mkdir()
    (work / "graph.json").write_text(child_graph.model_dump_json(), encoding="utf-8")
    metadata_dir = urdf if legacy else work
    child_manifest = make_manifest(metadata_dir, child, "Closed", [(part, "Short")], "34.0", "0.1")
    save_manifest(metadata_dir, public_manifest(child_manifest) if legacy else child_manifest)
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
    save_manifest(server.pkg, make_manifest(
        server.pkg, assembly, "Default", [(part, "Short"), (other_part, "Default")],
        "34.0", "0.1"
    ))
    part.write_bytes(b"changed child horn")
    other_part.write_bytes(b"changed parent horn")
    overlapping = check_package(server.pkg, "t")
    assert [change["path"] for change in overlapping["changes"]] == [
        "child/horn.SLDPRT", "horn.SLDPRT",
    ]
    assert overlapping["mounts"]["servo-1"]["changes"] == [{
        "path": "horn.SLDPRT", "status": "changed", "configurations": ["Short"],
        "parent_paths": ["child/horn.SLDPRT"],
    }]
    save_manifest(server.pkg, make_manifest(
        server.pkg, assembly, "Default", [(child, "Closed")], "34.0", "0.1"
    ))
    part.write_bytes(b"Horn")
    if not legacy:
        relocated = tmp_path / "relocated"
        shutil.copytree(parent_cad, relocated)
        part.write_bytes(b"horn")
        assert check_package(server.pkg, "t", source_root=relocated)["mounts"] == report["mounts"]
        (server.pkg / MANIFEST_FILE).unlink()
        assert check_package(server.pkg, "t", source_root=relocated)["mounts"]["servo-1"] == {
            "package": "servo_description", "status": "source_unavailable", "changes": [],
        }
    else:
        other_child = parent_cad / "other" / child.name
        other_child.parent.mkdir()
        other_child.write_bytes(b"child")
        other_horn = other_child.with_name(part.name)
        other_horn.write_bytes(b"different horn")
        graph.components.append(component.model_copy(
            update={"name": "servo-2", "part_path": str(other_child)},
        ))
        graph.subassemblies[str(other_child)] = graph.subassemblies[str(child)]
        graph.save(server.pkg / "graph.json")
        mounted = check_package(server.pkg, config={"packages": {
            "servo-1": "servo_description", "servo-2": "servo_description",
        }})["mounts"]
        assert [mount["changes"][0]["path"] for mount in mounted.values()] == [part.name] * 2
        assert [mount["changes"][0]["source_index"] for mount in mounted.values()] == [0, 1]


@pytest.mark.parametrize("legacy", [False, True])
def test_revision_follows_official_child_working_graph(tmp_path, monkeypatch, legacy):
    official = Path(__file__).parents[1] / "examples" / "fingertip"
    child = GraphState.load(official / "graph.json")
    parent = make_graph()
    path = parent.components[1].part_path
    parent.subassemblies[path] = SubGraph.model_validate(child.model_dump())
    work = tmp_path / "child"
    work.mkdir()
    install = tmp_path / "install"
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(install))
    marker = install / "share/ament_index/resource_index/packages/fingertip"
    marker.parent.mkdir(parents=True)
    marker.touch()
    urdf = install / "share/fingertip/urdf"
    urdf.mkdir(parents=True)
    (urdf / "fingertip.urdf.xacro").write_text(
        '<robot xmlns:xacro="http://ros.org/wiki/xacro">'
        '<xacro:macro name="fingertip" params="mount_joint:=0"/></robot>', encoding="utf-8")
    metadata_dir = urdf if legacy else work
    kwargs = {} if legacy else {"work_dir": work}
    graph_file = work / "graph.json"
    graph_file.write_text(child.model_dump_json(), encoding="utf-8")
    revision = metadata_dir / REVISION_FILE
    revision.write_bytes(revision_metadata(work))
    if not legacy:
        (urdf / REVISION_FILE).write_bytes(b"{}")
    else:
        diagnostic = package_revision_diagnostic(parent, path, "servo-1", "fingertip")
        assert diagnostic.count("CAD-source check was skipped") == 1
        assembly = tmp_path / "fingertip.SLDASM"
        assembly.write_bytes(b"CAD")
        save_manifest(urdf, public_manifest(make_manifest(
            urdf, assembly, "Default", [], "34.0", "0.1",
        )))
    assert package_revision_diagnostic(parent, path, "servo-1", "fingertip", **kwargs) is None
    child.sw2urdf_config_xml = "<changed/>"
    graph_file.write_text(child.model_dump_json(), encoding="utf-8")
    revision.write_bytes(revision_metadata(work))
    assert "does not match" in package_revision_diagnostic(
        parent, path, "servo-1", "fingertip", **kwargs)

def test_parent_warns_when_official_child_was_reexported_without_reinstall(tmp_path, monkeypatch):
    official = Path(__file__).parents[1] / "examples" / "fingertip"
    work = tmp_path / "child"
    shutil.copytree(official, work)
    child = GraphState.load(work / "graph.json")
    parent = make_graph()
    path = parent.components[1].part_path
    parent.subassemblies[path] = SubGraph.model_validate(child.model_dump())
    urdf = '<robot name="fingertip"><link name="base_link">{}</link></robot>'
    options = {"ros_version": 2, "package_revision": True, "pkg_name": "fingertip"}
    destination = tmp_path / "src"
    save_ros_package_destination(work, destination)
    exported = Path(write_ros_description_package(
        work, "fingertip", destination, urdf_text=urdf.format(""), **options))
    prefix = tmp_path / "install"
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(prefix))
    marker = prefix / "share/ament_index/resource_index/packages/fingertip"
    marker.parent.mkdir(parents=True)
    marker.touch()
    installed = prefix / "share/fingertip"
    shutil.copytree(exported, installed)

    def diagnostic():
        return package_revision_diagnostic(parent, path, "servo-1", "fingertip", work_dir=work)

    server = _server(tmp_path, parent, """\
packages: {servo-1: {package: fingertip, work_dir: ../child}}
""")

    def editor_warning(base):
        code, data = _get_json(base, "/api/subassembly_packages")
        assert code == 200
        mount = next(item["mount"] for item in data["instances"] if item["name"] == "servo-1")
        return mount["installed_export_differs"]

    assert diagnostic() is None
    visual = '<visual><geometry><sphere radius="0.02"/></geometry></visual>'
    write_ros_description_package(
        work, "fingertip", destination, urdf_text=urdf.format(visual), **options)
    entry = "urdf/fingertip.urdf.xacro"
    assert (installed / entry).read_bytes() != (exported / entry).read_bytes()
    assert "reinstall the child" in (diagnostic() or "")
    with server as (base, _):
        assert editor_warning(base) is True
        shutil.copytree(exported, installed, dirs_exist_ok=True)
        assert diagnostic() is None
        assert editor_warning(base) is False


@pytest.mark.parametrize(
    "location", ["sibling", "destination", "work-dir", "nested", "external", "installed-first"]
)
def test_unsourced_jefy_child_cad_check(tmp_path, monkeypatch, location):
    monkeypatch.delenv("AMENT_PREFIX_PATH", raising=False)
    example = Path(__file__).parents[1] / "examples" / "jefy"
    graph = GraphState.load(example / "graph.json")
    instance = next(c for c in graph.components if c.name == "leg_right_krs-1")
    workspace = tmp_path / "workspace" / "src"
    child_work = tmp_path / "leg-working"
    parent_work = tmp_path / "parent-working"
    child_work.mkdir()
    parent_work.mkdir()
    graph.save(parent_work / "graph.json")
    urdf = '<robot name="example"><link name="base_link"/></robot>'
    child = Path(write_ros_description_package(
        child_work, "leg_right_krs", workspace, ros_version=2, urdf_text=urdf))
    parent = Path(write_ros_description_package(
        parent_work, "jefy", workspace, ros_version=2, urdf_text=urdf))
    if location in {"destination", "nested", "external"}:
        save_ros_package_destination(parent_work, workspace)
        parent = parent_work
    mapped = location == "work-dir"
    source = tmp_path / "cad"
    source.mkdir()
    assembly = source / "leg_right_krs.SLDASM"
    shutil.copyfile(example / "cad" / assembly.name, assembly)
    metadata_dir = child_work if mapped else child / "urdf"
    manifest = make_manifest(metadata_dir, assembly, "Default", [], "34.0", "0.1")
    save_manifest(metadata_dir, manifest if mapped else public_manifest(manifest))
    parent_leg = parent / assembly.name
    shutil.copyfile(assembly, parent_leg)
    if location in {"destination", "nested", "external"}:
        parent_assembly = parent / "jefy.SLDASM"
        shutil.copyfile(example / "cad" / parent_assembly.name, parent_assembly)
        if location in {"nested", "external"}:
            child_folder = (parent if location == "nested" else tmp_path) / "child-cad"
            child_folder.mkdir()
            parent_leg = parent_leg.rename(child_folder / parent_leg.name)
        save_manifest(parent, make_manifest(
            parent, parent_assembly, "Default", [(parent_leg, "Default")], "34.0", "0.1"))
    spec = {"package": child.name, "work_dir": "../../../leg-working"} if mapped else child.name
    if mapped:
        shutil.rmtree(child)
    report = check_package(parent, source_root=parent, config={"packages": {instance.name: spec}})
    assert report["mounts"][instance.name] == {
        "package": child.name, "status": "unchanged", "changes": [],
    }
    if location == "installed-first":
        overlay = tmp_path / "install"
        share = overlay / "share"
        shutil.copytree(child, share / child.name)
        marker = share / "ament_index/resource_index/packages" / child.name
        marker.parent.mkdir(parents=True)
        marker.touch()

        workspace_assembly = source / "workspace" / assembly.name
        workspace_assembly.parent.mkdir()
        shutil.copyfile(example / "cad" / "leg_left_krs.SLDASM", workspace_assembly)
        save_manifest(metadata_dir, public_manifest(
            make_manifest(metadata_dir, workspace_assembly, "Default", [], "34.0", "0.1")
        ))
        config = {"packages": {instance.name: spec}}
        workspace_row = check_package(parent, source_root=parent, config=config)["mounts"][
            instance.name
        ]
        assert workspace_row["status"] == "changed"
        assert len(workspace_row["changes"]) == 1
        monkeypatch.setenv("AMENT_PREFIX_PATH", str(overlay))
        installed_row = check_package(parent, source_root=parent, config=config)["mounts"][
            instance.name
        ]
        assert installed_row == {"package": child.name, "status": "unchanged", "changes": []}
        return
    if location in {"destination", "nested", "external"}:
        added = parent_leg.with_name("added.SLDPRT")
        shutil.copyfile(example / "cad" / "body_krs.SLDPRT", added)
        (added.parent / "~$lock.SLDPRT").touch()
        (added.parent / "notes.txt").touch()
        report = check_package(parent, source_root=parent,
                               config={"packages": {instance.name: spec}})
        change = {"path": added.name, "status": "new", "configurations": []}
        if location != "external":
            change["parent_paths"] = [added.relative_to(parent).as_posix()]
        assert report["mounts"][instance.name] == {
            "package": child.name, "status": "changed", "changes": [change],
        }
        updated = make_manifest(
            metadata_dir, parent_leg, "Default", [(added, "Default")], "34.0", "0.1"
        )
        save_manifest(metadata_dir, public_manifest(updated))
        report = check_package(parent, source_root=parent,
                               config={"packages": {instance.name: spec}})
        assert report["mounts"][instance.name] == {
            "package": child.name, "status": "unchanged", "changes": [],
        }
    if mapped:
        (metadata_dir / MANIFEST_FILE).unlink()
    else:
        shutil.rmtree(child)
    overlay = tmp_path / "overlay"
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(overlay))
    report = check_package(parent, config={"packages": {instance.name: spec}})
    row = report["mounts"][instance.name]
    assert row["status"] == "package_unavailable"
    assert str(child / "package.xml") in row["searched"]
    assert str(overlay / "share/ament_index/resource_index/packages" / child.name) in row["searched"]
    if mapped:
        assert str(metadata_dir / MANIFEST_FILE) in row["searched"]


@pytest.mark.parametrize(
    ("layout", "expected_changed"), [("nested", 4), ("external", 4), ("shared", 13)]
)
def test_jefy_new_file_reports_only_mounts_sharing_its_folder(
    tmp_path, monkeypatch, layout, expected_changed
):
    example = Path(__file__).resolve().parents[1] / "examples" / "jefy"
    graph = GraphState.load(example / "graph.json")
    parent = tmp_path / "parent"
    parent.mkdir()
    graph.save(parent / "graph.json")
    workspace = tmp_path / "workspace"
    save_ros_package_destination(parent, workspace)
    monkeypatch.delenv("AMENT_PREFIX_PATH", raising=False)
    urdf = '<robot name="example"><link name="base_link"/></robot>'
    assemblies = {}
    packages = {}
    mounts = {}
    for instance, source in package_instances(graph).items():
        name = Path(source.replace("\\", "/")).name
        if name not in packages:
            stem = Path(name).stem.lower() + "_pkg"
            directory = parent
            if layout != "shared":
                directory = (parent if layout == "nested" else tmp_path / "outside") / stem
            directory.mkdir(parents=True, exist_ok=True)
            assembly = directory / name
            shutil.copyfile(example / "cad" / name, assembly)
            assemblies[name] = assembly
            work = tmp_path / stem
            work.mkdir()
            child = Path(write_ros_description_package(
                work, stem, workspace, ros_version=2, urdf_text=urdf
            ))
            metadata = child / "urdf"
            save_manifest(metadata, public_manifest(
                make_manifest(metadata, assembly, "Default", [], "34.0", "0.1")
            ))
            packages[name] = child.name
        mounts[instance] = packages[name]
    top = parent / "jefy.SLDASM"
    shutil.copyfile(example / "cad" / top.name, top)
    refs = [(assembly, "Default") for assembly in assemblies.values()]
    save_manifest(parent, make_manifest(parent, top, "Default", refs, "34.0", "0.1"))

    config = {"packages": mounts}
    before = check_package(parent, source_root=parent, config=config)["mounts"]
    assert Counter(row["status"] for row in before.values()) == {"unchanged": 13}
    assert all(not row["changes"] for row in before.values())

    target = "KRS3300.SLDASM"
    added = assemblies[target].with_name("added.SLDPRT")
    shutil.copyfile(example / "cad" / "body_krs.SLDPRT", added)
    after = check_package(parent, source_root=parent, config=config)["mounts"]
    assert Counter(row["status"] for row in after.values()) == Counter(
        changed=expected_changed, unchanged=13 - expected_changed
    )
    for instance, row in after.items():
        affected = layout == "shared" or mounts[instance] == packages[target]
        assert row["status"] == ("changed" if affected else "unchanged")
        assert [(change["path"], change["status"]) for change in row["changes"]] == (
            [(added.name, "new")] if affected else []
        )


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
    from sw2robot.exporter.modelparts import com_document, com_parts

    for namespace in (export, model, com_document, com_parts):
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
