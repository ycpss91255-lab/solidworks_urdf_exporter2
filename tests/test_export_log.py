import shutil
import sys
from pathlib import Path

import pytest

from sw2robot.exporter import build
from sw2robot.exporter.ros_export import read_ros_package_destination
from sw2robot.exporter.variant import VariantError


@pytest.fixture
def fingertip(tmp_path):
    source = Path(__file__).resolve().parents[1] / "examples" / "fingertip"
    package = tmp_path / "fingertip"
    shutil.copytree(source, package)
    return package


def test_cli_writes_export_log_outside_package(fingertip, tmp_path, monkeypatch):
    log = tmp_path / "requested.log"
    monkeypatch.setattr(sys, "argv", ["build", str(fingertip), "--export-log", str(log)])

    build.main()

    assert (fingertip / "urdf" / "fingertip.urdf").is_file()
    assert "fingertip.urdf" in log.read_text(encoding="utf-8")
    assert not list(fingertip.rglob("*.log"))


@pytest.mark.parametrize("package_name", ["fingertip", "fingertip_description"])
def test_cli_rejects_log_inside_package(fingertip, tmp_path, monkeypatch, package_name):
    log = tmp_path / package_name / "export.log"
    log.parent.mkdir(exist_ok=True)
    monkeypatch.setattr(sys, "argv", [
        "build", str(fingertip), "--ros2", "--visual-format", "stl", "--export-log", str(log),
    ])

    with pytest.raises(SystemExit, match="2"):
        build.main()

    assert not log.exists()
    assert not (log.parent / "package.xml").exists()


def test_cli_rejects_log_inside_custom_ros_destination(fingertip, tmp_path, monkeypatch, capsys):
    destination = tmp_path / "custom packages"
    package = destination / "fingertip_description"
    package.mkdir(parents=True)
    log = package / "export.log"
    monkeypatch.setattr(sys, "argv", [
        "build", str(fingertip), "--ros2", "--ros-pkg-dir", str(destination),
        "--visual-format", "stl", "--export-log", str(log),
    ])

    with pytest.raises(SystemExit, match="2"):
        build.main()

    assert "--export-log must be outside the export packages" in capsys.readouterr().err
    assert not log.exists()
    assert not (package / "package.xml").exists()
    assert not read_ros_package_destination(fingertip)


@pytest.mark.parametrize(("options", "package_name", "marker"), [
    ({"ros_pkg": True, "ros_version": 2, "visual_format": "stl"},
     "fingertip_description", "package.xml"),
    ({"mujoco": True}, "fingertip_mjcf", "mjcf/fingertip.xml"),
    ({"isaac": True}, "fingertip_isaac", "README.md"),
])
def test_log_into_an_earlier_package_is_rejected(
        fingertip, tmp_path, monkeypatch, capsys, options, package_name, marker):
    build.build(str(fingertip), **options)
    package = tmp_path / package_name
    assert (package / marker).is_file()
    nested = package / "diagnostics"
    nested.mkdir()
    log = nested / "export.log"
    monkeypatch.setattr(sys, "argv", ["build", str(fingertip), "--export-log", str(log)])

    with pytest.raises(SystemExit, match="2"):
        build.main()

    assert "--export-log must be outside the export packages" in capsys.readouterr().err
    assert not log.exists()


def test_cli_records_the_error_on_failure(fingertip, tmp_path, monkeypatch):
    log = tmp_path / "failed.log"
    monkeypatch.setattr(sys, "argv", [
        "build", str(fingertip), "--variant", "missing", "--export-log", str(log),
    ])

    with pytest.raises(VariantError, match="missing"):
        build.main()

    assert "VariantError: no variant 'missing'" in log.read_text(encoding="utf-8")


def test_cli_warns_and_builds_without_ros_package(fingertip, monkeypatch, capsys):
    monkeypatch.setattr(sys, 'argv', ['build', str(fingertip), '--visual-format', 'stl'])

    build.main()

    assert "warning: --visual-format only affects the ROS package" in capsys.readouterr().err
    assert (fingertip / "urdf" / "fingertip.urdf").is_file()
