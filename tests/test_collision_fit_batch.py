import subprocess
import sys

import numpy as np
import pytest
import trimesh
import yaml

from sw2robot.exporter.collision import parse_collision_config
from sw2robot.exporter.ros_export import skrobot_primitive_available

pytestmark = pytest.mark.skipif(
    not skrobot_primitive_available(), reason="needs scikit-robot primitive fitting"
)


@pytest.fixture
def package(tmp_path):
    trimesh.creation.box(extents=[0.1, 0.2, 0.3]).export(tmp_path / "box.stl")
    (tmp_path / "urdf").mkdir()
    (tmp_path / "urdf" / "demo.urdf").write_text(
        """<robot name="demo">
          <link name="first"><visual><origin xyz="1 0 0"/>
            <geometry><mesh filename="../box.stl"/></geometry></visual></link>
          <link name="missing"><visual>
            <geometry><mesh filename="../absent.stl"/></geometry></visual></link>
          <link name="second"><visual>
            <geometry><mesh filename="../box.stl"/></geometry></visual></link>
          <link name="frame"/>
          <link name="disabled"><visual>
            <geometry><mesh filename="../box.stl"/></geometry></visual></link>
        </robot>""",
        encoding="utf-8",
    )
    (tmp_path / "demo.joints.yaml").write_text(
        "# joint settings\nup_axis: y\nlink_names: {original: first, saved: disabled}\n"
        "collision:\n  original: {mode: hull}\n  frame: {mode: none}\n"
        "  missing: {mode: hull}\n  saved: {mode: none}\n",
        encoding="utf-8",
    )
    return tmp_path


def test_batch_cli_writes_fits_and_reports_partial_failure(package):
    result = subprocess.run(
        [sys.executable, "-m", "sw2robot.exporter.collision_fit",
         "--package", str(package), "--method", "auto"],
        capture_output=True, text=True, check=False,
    )
    assert result.returncode == 1, result.stderr
    assert "Fitted: first" in result.stdout
    assert "Fitted: second" in result.stdout
    assert "Skipped: frame" in result.stdout
    assert "Skipped: disabled" in result.stdout
    assert "Failed: missing" in result.stderr
    assert "absent.stl" in result.stderr
    config = (package / "demo.joints.yaml").read_text(encoding="utf-8")
    assert config.startswith(
        "# joint settings\nup_axis: y\nlink_names: {original: first, saved: disabled}\n"
    )
    specs = parse_collision_config(yaml.safe_load(config)["collision"])
    assert set(specs) == {"original", "second", "missing", "frame", "saved"}
    assert specs["original"].primitives[0].xyz == pytest.approx([1, 0, 0])
    assert len(specs["second"].primitives) == 1
    assert specs["frame"].mode == "none"
    assert specs["saved"].mode == "none"
    assert specs["missing"].mode == "hull"


def test_batch_api_is_repeatable(package, monkeypatch):
    monkeypatch.setitem(sys.modules, "sw2robot.editor.webserver", None)
    from sw2robot.exporter.collision_fit import fit_package_collisions

    config = package / "demo.joints.yaml"
    config.write_bytes(config.read_text(encoding="utf-8").replace("\n", "\r\n").encode())
    report = fit_package_collisions(package, method="box")
    assert report.fitted == ("first", "second")
    assert set(report.skipped) == {"frame", "disabled"}
    assert set(report.failed) == {"missing"}
    first_write = config.read_bytes()
    assert b"\n" not in first_write.replace(b"\r\n", b"")
    assert fit_package_collisions(package, method="box") == report
    assert config.read_bytes() == first_write


def test_batch_preserves_disabled_cad_component_name(package):
    from sw2robot.exporter.collision_fit import fit_package_collisions
    from sw2robot.exporter.state import ComponentState, GraphState

    GraphState(
        robot_name="demo",
        source_assembly="demo.SLDASM",
        components=[
            ComponentState(name="Box-1", link_name="second", world=np.eye(4).ravel().tolist())
        ],
    ).save(package / "graph.json")
    config = package / "demo.joints.yaml"
    with config.open("a", encoding="utf-8") as stream:
        stream.write("  Box-1: {mode: none}\n")

    report = fit_package_collisions(package, method="box")

    assert report.fitted == ("first",)
    assert report.skipped["second"] == "collision mode is none"
    collision = yaml.safe_load(config.read_text(encoding="utf-8"))["collision"]
    assert collision["Box-1"] == {"mode": "none"}
    assert "second" not in collision
