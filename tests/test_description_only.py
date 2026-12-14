"""Description-only updates against the committed fingertip example."""

import io
import json
import os
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path

import pytest

from sw2robot.exporter.export import build
from sw2robot.exporter.ros_export import write_ros_description_package

FINGERTIP = Path(__file__).resolve().parents[1] / "examples" / "fingertip"


@pytest.fixture
def exported(tmp_path):
    source = tmp_path / "source"
    shutil.copytree(FINGERTIP, source)
    build(str(source))
    dest = Path(write_ros_description_package(str(source), "fingertip", tmp_path))
    return source, dest


def test_description_only_preserves_meshes(exported):
    source, dest = exported
    before = {p: (p.stat().st_mtime_ns, p.read_bytes())
              for p in (dest / "meshes").iterdir() if p.is_file()}
    assert before
    write_ros_description_package(
        str(source), "fingertip", dest.parent, description_only=True,
        robot_tag="updated_fingertip")
    assert 'name="updated_fingertip"' in next((dest / "urdf").glob("*.urdf")).read_text()
    assert before == {p: (p.stat().st_mtime_ns, p.read_bytes())
                      for p in (dest / "meshes").iterdir() if p.is_file()}


def test_description_only_keeps_install_rule_for_meshes_restored_later(exported):
    source, dest = exported
    (dest / "meshes").rename(dest.parent / "saved_meshes")
    write_ros_description_package(
        str(source), "fingertip", dest.parent, description_only=True,
        allow_incomplete_meshes=True)
    assert not (dest / "meshes").exists()
    assert "install(DIRECTORY urdf meshes" in (dest / "CMakeLists.txt").read_text()


@pytest.mark.parametrize(("mesh_dir", "has_layout"), [
    ("assets/robot", True), ("other/robot", True), ("other/robot", False),
])
def test_ros2_description_only_preserves_mesh_files_and_ownership(exported, mesh_dir, has_layout):
    source, dest = exported
    options = {"ros_version": 2, "mesh_dir": "assets/robot", "ctx_fmt": (
        ("visual", "obj"), ("collision", "stl"))}
    write_ros_description_package(str(source), "fingertip", dest.parent, **options)
    layout = dest / "sw2robot-mesh-layout.json"
    manifest = dest / ".sw2robot-generated.json"
    assets = list((dest / "assets/robot").iterdir())
    if has_layout:
        assets.append(layout)
    else:
        layout.unlink()
    assert any(path.suffix == ".mtl" for path in assets)
    before = {path: (path.stat().st_mtime_ns, path.read_bytes()) for path in assets}
    ownership = json.loads(manifest.read_text())
    paths = []

    update_options = {**options, "mesh_dir": mesh_dir}
    write_ros_description_package(
        str(source), "fingertip", dest.parent, description_only=True,
        allow_incomplete_meshes=mesh_dir != options["mesh_dir"],
        robot_tag="updated_fingertip", generated_paths=paths, **update_options)

    assert all(path.is_file() for path in before)
    assert before == {path: (path.stat().st_mtime_ns, path.read_bytes()) for path in before}
    updated = json.loads(manifest.read_text())
    for path in before:
        relative = path.relative_to(dest).as_posix()
        assert updated[relative] == ownership[relative]
        assert path.relative_to(dest.parent).as_posix() in paths
    assert 'name="updated_fingertip"' in (dest / "urdf/fingertip_description.urdf").read_text()
    if mesh_dir != options["mesh_dir"]:
        assert not (dest / mesh_dir).exists()
        write_ros_description_package(str(source), "fingertip", dest.parent, **update_options)
        assert all(not path.exists() for path in before if path != layout)
        assert any((dest / mesh_dir).glob("*.obj"))


def test_description_only_reports_all_problems_and_requires_override(exported):
    source, dest = exported
    missing = next((dest / "meshes").glob("*.dae"))
    stale = next((dest / "meshes").glob("*.stl"))
    missing.unlink()
    os.utime(stale, (1, 1))
    for mesh in (source / "meshes").iterdir():
        if mesh.is_file():
            os.utime(mesh, (2, 2))
    urdf = next((dest / "urdf").glob("*.urdf"))
    before = urdf.read_bytes()
    with pytest.raises(ValueError) as error:
        write_ros_description_package(
            str(source), "fingertip", dest.parent, description_only=True,
            robot_tag="updated_fingertip")
    assert missing.name in str(error.value)
    assert stale.name in str(error.value)
    assert urdf.read_bytes() == before
    write_ros_description_package(
        str(source), "fingertip", dest.parent, description_only=True,
        allow_incomplete_meshes=True, robot_tag="updated_fingertip")
    assert 'name="updated_fingertip"' in urdf.read_text()
    assert not missing.exists()
    assert stale.stat().st_mtime == 1


@pytest.mark.parametrize(("locale", "wording"), [
    ("en_US", "Update the model description (URDF/xacro)"),
    ("ja_JP", "モデル記述 (URDF/xacro)"),
    ("zh_TW", "沿用現有網格來更新模型描述 (URDF/xacro)"),
    ("zh_CN", "使用现有网格更新模型描述 (URDF/xacro)"),
])
def test_build_cli_model_description_help(exported, monkeypatch, capsys, locale, wording):
    from sw2robot.exporter.build import main

    source, _ = exported
    monkeypatch.setenv("LC_ALL", f"{locale}.UTF-8")
    monkeypatch.setattr(sys, "argv", ["build", str(source), "--help"])
    with pytest.raises(SystemExit) as error:
        main()
    assert error.value.code == 0
    help_text = capsys.readouterr().out
    assert "--description-only" in help_text
    assert wording in " ".join(help_text.split())


def test_build_cli_help_on_legacy_stdout(exported):
    source, _ = exported
    result = subprocess.run(
        [sys.executable, "-m", "sw2robot.exporter.build", str(source), "--help"],
        env={**os.environ, "LC_ALL": "ja_JP.UTF-8", "PYTHONIOENCODING": "cp1252"},
        capture_output=True, text=True, check=True,
    )
    assert "Update the model description (URDF/xacro)" in " ".join(result.stdout.split())


def test_build_cli_preflights_description_only(exported, monkeypatch, capsys):
    from sw2robot.exporter.build import main

    source, dest = exported
    missing = next((dest / "meshes").glob("*.dae"))
    missing.unlink()
    args = ["build", str(source), "--description-only", "--ros-robot-name", "cli_updated"]
    monkeypatch.setattr(sys, "argv", args)
    with pytest.raises(SystemExit) as error:
        main()
    assert error.value.code == 1
    assert missing.name in capsys.readouterr().err

    monkeypatch.setattr(sys, "argv", [*args, "--allow-incomplete-meshes"])
    main()
    assert 'name="cli_updated"' in next((dest / "urdf").glob("*.urdf")).read_text()
    assert not missing.exists()


def test_description_only_zip_keeps_ros2_description_and_configs(exported):
    from sw2robot.editor.webserver import _export_zip

    source, dest = exported
    _, data = _export_zip(str(source), "fingertip", ros_version=2,
                          description_only=True)
    with zipfile.ZipFile(io.BytesIO(data)) as archive:
        names = archive.namelist()
        assert any(name.endswith(".xacro") for name in names)
        assert any("/config/" in name for name in names)
        assert all("/meshes/" not in name for name in names)
        urdf = next(name for name in names if name.endswith(".urdf"))
        assert f"package://{dest.name}/meshes/".encode() in archive.read(urdf)


def test_description_only_flags_mesh_bake_changes(exported):
    from sw2robot.exporter.ros_export import MeshPreflightError

    source, dest = exported
    urdf = source / "urdf" / "fingertip.urdf"
    root = ET.parse(urdf).getroot()
    origin = root.find("link/visual/origin")
    if origin is None:
        origin = ET.SubElement(root.find("link/visual"), "origin")
    origin.set("xyz", "0.123 0 0")

    with pytest.raises(MeshPreflightError) as error:
        write_ros_description_package(
            str(source), "fingertip", dest.parent, description_only=True,
            urdf_text=ET.tostring(root, encoding="unicode"))
    assert any(issue["reason"] == "stale" and issue["filename"].endswith(".dae")
               for issue in error.value.issues)


def test_description_only_blocks_reuse_when_source_placement_is_unknown(exported):
    from sw2robot.exporter.ros_export import MeshPreflightError

    source, dest = exported
    for mesh in (source / "meshes").iterdir():
        if mesh.is_file():
            mesh.unlink()
    missing = next((dest / "meshes").glob("*.dae"))
    missing.unlink()
    urdf = next((dest / "urdf").glob("*.urdf"))
    before = urdf.read_bytes()
    with pytest.raises(MeshPreflightError) as error:
        write_ros_description_package(
            str(source), "fingertip", dest.parent, robot_tag="updated_fingertip",
            description_only=True, allow_incomplete_meshes=True)
    assert not error.value.can_continue
    assert {issue["reason"] for issue in error.value.issues
            if issue["filename"] == f"meshes/{missing.name}"} == {"missing", "missing source"}
    assert urdf.read_bytes() == before


@pytest.mark.parametrize("collision", ["primitive", "box", "cylinder", "sphere"])
@pytest.mark.parametrize("allow_incomplete", [False, True])
def test_description_only_preflights_missing_primitive_source(
        exported, collision, allow_incomplete):
    from sw2robot.exporter.ros_export import MeshPreflightError

    source, dest = exported
    write_ros_description_package(str(source), "fingertip", dest.parent, collision=collision)
    source_urdf = ET.parse(source / "urdf" / "fingertip.urdf")
    collision_ref = next(
        mesh.attrib["filename"] for mesh in source_urdf.findall(".//collision/geometry/mesh")
        if Path(mesh.attrib["filename"]).stem == "fingertip_back_1"
    )
    source_meshes = list((source / "meshes").glob("fingertip_back_1.*"))
    assert source_meshes
    for mesh in source_meshes:
        mesh.unlink()
    missing = dest / "meshes" / "fingertip_front_2.dae"
    missing.unlink()
    urdf = next((dest / "urdf").glob("*.urdf"))
    before = urdf.read_bytes()

    with pytest.raises(MeshPreflightError) as error:
        write_ros_description_package(
            str(source), "fingertip", dest.parent, collision=collision,
            description_only=True, allow_incomplete_meshes=allow_incomplete)

    assert not error.value.can_continue
    assert {"filename": f"meshes/{missing.name}", "reason": "missing"} in error.value.issues
    assert {"filename": collision_ref, "reason": "missing source"} in error.value.issues
    assert urdf.read_bytes() == before


def test_description_only_reuses_recorded_coacd_layout(exported, monkeypatch):
    from sw2robot.exporter import ros_export

    source, dest = exported
    monkeypatch.setattr(ros_export, "is_coacd_available", lambda: True)
    monkeypatch.setattr(ros_export, "_parallel_cancellable", lambda *args: None)
    monkeypatch.setattr(ros_export, "_collision_part_stls",
                        lambda src, *_: ros_export._hull_part_stls(src))
    write_ros_description_package(str(source), "fingertip", dest.parent, collision="coacd")
    missing = next((dest / "meshes").glob("*_collision_0.stl"))
    missing.unlink()

    def fail_if_converted(*args, **kwargs):
        pytest.fail("description-only export tried to regenerate a mesh")

    monkeypatch.setattr(ros_export, "_collision_part_stls", fail_if_converted)
    monkeypatch.setattr(ros_export, "_coacd_part_stls", fail_if_converted)
    with pytest.raises(ros_export.MeshPreflightError) as error:
        write_ros_description_package(
            str(source), "fingertip", dest.parent, collision="coacd",
            description_only=True)
    assert {"filename": f"meshes/{missing.name}", "reason": "missing"} in error.value.issues
    write_ros_description_package(
        str(source), "fingertip", dest.parent, collision="coacd",
        description_only=True, allow_incomplete_meshes=True)
    assert not missing.exists()


def test_description_only_preserves_combined_link_meshes(exported):
    source, dest = exported
    options = {"merge_fixed": True, "combine_link_meshes": True, "pkg_name": "combined"}
    combined = Path(write_ros_description_package(
        str(source), "fingertip", dest.parent, **options))
    before = {p: (p.stat().st_mtime_ns, p.read_bytes())
              for p in (combined / "meshes").iterdir() if p.is_file()}
    assert before

    write_ros_description_package(
        str(source), "fingertip", dest.parent, description_only=True,
        robot_tag="updated_combined", **options)

    assert 'name="updated_combined"' in (combined / "urdf" / "combined.urdf").read_text()
    assert before == {p: (p.stat().st_mtime_ns, p.read_bytes()) for p in before}
