"""Exercise ROS 2 asset placement on the bundled fingertip example."""

import json
import shutil
import sys
import urllib.error
import urllib.parse
import urllib.request
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
from test_expand import _server
from test_variant_editor_export import _zip

from sw2robot.exporter import build, export
from sw2robot.exporter.state import GraphState

EXAMPLE = Path(__file__).resolve().parents[1] / "examples" / "fingertip"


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
        archive = _zip(base, query)
        relative = "t_description/urdf/sw2robot_revision.json"
        assert (destination / relative).read_bytes() == archive.read(relative)
        assert (config.parent / "COLCON_IGNORE").is_file()
        with urllib.request.urlopen(base + "/api/info") as info:
            assert json.load(info)["ros_pkg_dir"] == str(destination)

        rejected = urllib.request.Request(
            base + "/api/export/zip?" + query,
            headers={"Sec-Fetch-Site": "cross-site"})
        with pytest.raises(urllib.error.HTTPError) as error:
            urllib.request.urlopen(rejected)
        assert error.value.code == 403

        _zip(base, "ros=2&ack=1&ros_pkg_dir=")
        with urllib.request.urlopen(base + "/api/info") as info:
            assert json.load(info)["ros_pkg_dir"] == ""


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

