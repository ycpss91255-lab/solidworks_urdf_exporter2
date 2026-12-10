"""Exercise ROS 2 asset placement on the bundled fingertip example."""

import shutil
import sys
import urllib.parse
import xml.etree.ElementTree as ET
from pathlib import Path

from test_expand import _server
from test_variant_editor_export import _zip

from sw2robot.exporter import build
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
    with _server(tmp_path, graph, "package_revision: true\n") as (base, working):
        destination = tmp_path / "ros packages"
        query = urllib.parse.urlencode({
            "ros": 2, "ack": 1, "ros_pkg_dir": destination, "colcon_ignore": 1,
        })
        archive = _zip(base, query)
        relative = "fingertip_description/urdf/sw2robot_revision.json"
        assert (destination / relative).read_bytes() == archive.read(relative)
        assert (working / "COLCON_IGNORE").is_file()
