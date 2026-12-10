"""Exercise ROS 2 asset placement on the bundled fingertip example."""

import io
import json
import os
import shutil
import sys
import urllib.error
import urllib.parse
import urllib.request
import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path

import pytest
from test_expand import _server, make_coordinate_frame_graph
from test_variant_editor_export import CONFIG

from sw2robot.exporter import build, export
from sw2robot.exporter.ros_export import (
    read_ros_package_destination,
    save_ros_package_destination,
)
from sw2robot.exporter.state import GraphState

EXAMPLE = Path(__file__).resolve().parents[1] / "examples" / "fingertip"
LAYOUT_HEADER = {"X-Sw2robot-Export-Layout": "1"}


def _export_layout(base, query):
    request = urllib.request.Request(
        base + "/api/export/zip?" + query, headers=LAYOUT_HEADER)
    with urllib.request.urlopen(request) as response:
        return zipfile.ZipFile(io.BytesIO(response.read()))


def test_build_cli_places_description_in_workspace(tmp_path, monkeypatch):
    working = tmp_path / "src" / "asset" / "fingertip"
    shutil.copytree(EXAMPLE, working)
    destination = working.parent / "ros"
    monkeypatch.setattr(sys, "argv", [
        "build", str(working), "--ros2", "--ros-pkg-dir", str(destination),
        "--colcon-ignore", "--package-revision",
    ])
    build.main()

    description = destination / "fingertip_description"
    assert (description / "urdf" / "sw2robot_revision.json").is_file()
    assert (working / "COLCON_IGNORE").is_file()
    assert (working / "package.xml").is_file()
    assert not (working.parent / description.name).exists()
    meshes = {p: p.stat().st_mtime_ns for p in (description / "meshes").iterdir()}
    assert meshes
    monkeypatch.setattr(sys, "argv", [
        "build", str(working), "--ros2", "--description-only", "--ros-robot-name", "updated",
    ])
    build.main()
    assert 'name="updated"' in (description / "urdf/fingertip_description.urdf").read_text()
    assert meshes == {p: p.stat().st_mtime_ns for p in meshes}

    manifest = description / "package.xml"
    manifest.unlink()
    monkeypatch.setattr(sys, "argv", ["build", str(working), "--ros2", "--package-revision"])
    build.main()
    assert manifest.is_file()
    colcon = shutil.which("colcon")
    if colcon:
        import subprocess

        output = subprocess.check_output(
            [colcon, "list", "--base-paths", str(tmp_path / "src"), "--names-only"],
            text=True)
        assert output.split() == [description.name]
    else:
        manifests = (tmp_path / "src").rglob("package.xml")
        assert {ET.parse(p).findtext("./name") for p in manifests
                if not any((d / "COLCON_IGNORE").exists() for d in p.parents)
                } == {description.name}


def test_http_export_writes_description_and_marker(tmp_path):
    graph = GraphState.load(EXAMPLE / "graph.json")
    with _server(tmp_path, graph, "package_revision: true\n") as (base, config):
        destination = tmp_path / "ros packages"
        query = urllib.parse.urlencode({
            "ros": 2, "ack": 1, "ros_pkg_dir": destination, "colcon_ignore": 1,
        })
        zip_only = urllib.request.Request(
            base + "/api/export/zip?ros=2&ack=1", headers={"Host": "editor.example"})
        with urllib.request.urlopen(zip_only) as response:
            assert response.headers["Content-Type"] == "application/zip"
        assert not destination.exists()

        archive = _export_layout(base, query)
        relative = "t_description/urdf/sw2robot_revision.json"
        assert (destination / relative).read_bytes() == archive.read(relative)
        assert (config.parent / "COLCON_IGNORE").is_file()
        with urllib.request.urlopen(base + "/api/info") as info:
            assert json.load(info)["ros_pkg_dir"] == os.path.relpath(destination, config.parent)

        rejected = urllib.request.Request(
            base + "/api/export/zip?" + query,
            headers={**LAYOUT_HEADER, "Sec-Fetch-Site": "cross-site"})
        with pytest.raises(urllib.error.HTTPError) as error:
            urllib.request.urlopen(rejected)
        assert error.value.code == 403

        with pytest.raises(urllib.error.HTTPError) as missing_header:
            urllib.request.urlopen(base + "/api/export/zip?" + query)
        assert missing_header.value.code == 403

        _export_layout(base, "ros=2&ack=1&ros_pkg_dir=")
        with urllib.request.urlopen(base + "/api/info") as info:
            assert json.load(info)["ros_pkg_dir"] == ""



def test_variant_export_keeps_mount_axis_in_zip_and_custom_destination(tmp_path):
    destination = tmp_path / "ros"
    with _server(tmp_path, make_coordinate_frame_graph(), CONFIG) as (base, config):
        query = urllib.parse.urlencode({
            "ros": 2, "ack": 1, "variant": "servo",
            "ros_pkg_dir": destination, "colcon_ignore": 1,
        })
        with _export_layout(base, query) as archive:
            relative = "t_servo_description/urdf/t_servo_description.module.xacro"
            module = archive.read(relative)
            assert (destination / relative).read_bytes() == module
            macro = ET.fromstring(module).find("{http://ros.org/wiki/xacro}macro")
            assert "sw2robot_mount_up_axis:=^|native" in macro.get("params").split()
        assert (config.parent / "COLCON_IGNORE").is_file()



@pytest.mark.parametrize("explicit", [False, True])
def test_description_only_http_reuses_custom_destination(tmp_path, explicit):
    graph = GraphState.load(EXAMPLE / "graph.json")
    graph.robot_name = "t"
    with _server(tmp_path, graph, "") as (base, config):
        shutil.copytree(EXAMPLE / "meshes", config.parent / "meshes")
        build.build(str(config.parent), config_path=str(config))
        destination = tmp_path / "custom"
        initial = {"ros": 2, "ack": 1, "ros_pkg_dir": destination}
        with _export_layout(base, urllib.parse.urlencode(initial)):
            pass
        output = destination / "t_description"
        meshes = {p: p.stat().st_mtime_ns for p in (output / "meshes").iterdir()}
        assert meshes
        query = {"ros": 2, "ack": 1, "description_only": 1,
                 "robotname": "description_updated"}
        if explicit:
            query["ros_pkg_dir"] = destination
        with _export_layout(base, urllib.parse.urlencode(query)) as archive:
            assert not any("/meshes/" in name for name in archive.namelist())
            relative = "t_description/urdf/t_description.urdf"
            urdf = archive.read(relative)
            assert b'name="description_updated"' in urdf
            if explicit:
                assert (destination / relative).read_bytes() == urdf
        assert meshes == {p: p.stat().st_mtime_ns for p in meshes}
        assert not (config.parent.parent / "t_description").exists()


def test_full_export_cli_uses_extracted_working_folder(tmp_path, monkeypatch):
    working = tmp_path / "fingertip"
    shutil.copytree(EXAMPLE, working)
    monkeypatch.setattr(export, "extract", lambda *args, **kwargs: working)
    destination = tmp_path / "output"
    monkeypatch.setattr(sys, "argv", [
        "export", "fingertip.SLDASM", "--ros2", "--ros-pkg-dir", str(destination),
        "--colcon-ignore",
    ])
    export.main()
    assert (destination / "fingertip_description/package.xml").is_file()
    assert (working / "COLCON_IGNORE").is_file()


def test_destination_is_relative_to_physical_working_folder(tmp_path):
    working = tmp_path / "asset" / "fingertip"
    working.mkdir(parents=True)
    alias = tmp_path / "linked-fingertip"
    try:
        alias.symlink_to(working, target_is_directory=True)
    except OSError as error:
        pytest.skip(f"directory symlinks unavailable: {error}")
    save_ros_package_destination(alias, working.parent)
    assert read_ros_package_destination(alias) == ".."
