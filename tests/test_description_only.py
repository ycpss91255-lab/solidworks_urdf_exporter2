"""Description-only updates against the committed fingertip example."""

import os
import shutil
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
