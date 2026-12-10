"""Description-only updates against the committed fingertip example."""

import io
import os
import shutil
import sys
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
