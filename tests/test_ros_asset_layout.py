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
from unittest.mock import Mock

import pytest
from test_expand import _post_json, _server, make_coordinate_frame_graph
from test_variant_editor_export import CONFIG

from sw2robot.exporter import build, export, ros2_package_state
from sw2robot.exporter.ros_export import (
    read_ros_package_destination,
    save_ros_package_destination,
)
from sw2robot.exporter.state import GraphState

EXAMPLE = Path(__file__).resolve().parents[1] / "examples" / "fingertip"
JEFY = EXAMPLE.parent / "jefy"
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
    assert (working / "sw2robot_revision.json").is_file()
    assert not list(description.rglob("sw2robot_*.json"))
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
    build.build(str(working), ros_pkg=True)
    assert ros2_package_state.package_status(working, "fingertip") == {
        "enabled": True, "up_to_date": True}
    assert (working.parent / "fingertip_description/package.xml").is_file()
    shutil.rmtree(working.parent / "fingertip_description")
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


def test_positive_forwarded_loopback_export(tmp_path, monkeypatch):
    from sw2robot.editor import webserver

    # A port forward preserves the browser's Host while the accepted socket
    # sees the container address. Keep the real listener on loopback.
    setup = webserver._Handler.setup

    def forwarded_setup(handler):
        setup(handler)
        port = handler.connection.getsockname()[1]
        handler.connection = Mock(wraps=handler.connection)
        handler.connection.getsockname.return_value = ("192.0.2.10", port)

    monkeypatch.setattr(webserver._Handler, "setup", forwarded_setup)
    graph = GraphState.load(EXAMPLE / "graph.json")
    with _server(tmp_path, graph, "") as (base, config):
        shutil.copytree(EXAMPLE / "meshes", config.parent / "meshes")
        destination = tmp_path / "ros"
        query = urllib.parse.urlencode({
            "ros": 2, "ack": 1, "ros_pkg_dir": destination, "colcon_ignore": 1,
        })
        url = f"{base}/api/export/zip?{query}"
        for endpoint in ("zip", "zip/start"):
            rejected = urllib.request.Request(
                f"{base}/api/export/{endpoint}?{query}",
                headers={**LAYOUT_HEADER, "Host": "127.0.0.1.example:8090"})
            with pytest.raises(urllib.error.HTTPError) as error:
                urllib.request.urlopen(rejected)
            assert error.value.code == 403
        assert not destination.exists()
        assert not (config.parent / "COLCON_IGNORE").exists()

        request = urllib.request.Request(
            url, headers={**LAYOUT_HEADER, "Host": "127.0.0.1:8090"})
        with urllib.request.urlopen(request) as response:
            assert response.status == 200
            assert zipfile.is_zipfile(io.BytesIO(response.read()))
        assert (destination / "t_description/package.xml").is_file()
        assert (config.parent / "COLCON_IGNORE").is_file()


def test_http_export_writes_description_and_marker(tmp_path):
    graph = GraphState.load(EXAMPLE / "graph.json")
    with _server(tmp_path, graph, "package_revision: true\n") as (base, config):
        shutil.copytree(EXAMPLE / "meshes", config.parent / "meshes")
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
        assert relative not in archive.namelist()
        assert not (destination / relative).exists()
        assert (config.parent / "sw2robot_revision.json").is_file()
        assert (config.parent / "COLCON_IGNORE").is_file()
        with urllib.request.urlopen(base + "/api/info") as info:
            metadata = json.load(info)
        assert metadata["ros_pkg_dir"] == os.path.relpath(destination, config.parent)
        assert metadata["ros2_package"] == {"enabled": True, "up_to_date": True}

        (config.parent / "COLCON_IGNORE").unlink()
        manifest = destination / "t_description/package.xml"
        manifest.unlink()
        assert _post_json(base, "/api/ros2_package", {}) == (
            200, {"enabled": True, "up_to_date": True})
        assert manifest.is_file()
        assert not (config.parent / "COLCON_IGNORE").exists()
        assert not (config.parent.parent / "t_description").exists()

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
            metadata = json.load(info)
        assert metadata["ros_pkg_dir"] == ""
        assert metadata["ros2_package"] == {"enabled": True, "up_to_date": False}
        assert _post_json(base, "/api/ros2_package", {}) == (
            200, {"enabled": True, "up_to_date": True})
        assert (config.parent.parent / "t_description/package.xml").is_file()
        assert not (config.parent / "COLCON_IGNORE").exists()



def test_variant_export_keeps_mount_axis_in_zip_and_custom_destination(tmp_path):
    destination = tmp_path / "ros"
    with _server(tmp_path, make_coordinate_frame_graph(), CONFIG) as (base, config):
        query = urllib.parse.urlencode({
            "ros": 2, "ack": 1, "variant": "servo",
            "ros_pkg_dir": destination, "colcon_ignore": 1,
        })
        with _export_layout(base, query) as archive:
            relative = "t_servo_description/urdf/t_servo_description.urdf.xacro"
            module = archive.read(relative)
            assert (destination / relative).read_bytes() == module
            macro = ET.fromstring(module).find("{http://ros.org/wiki/xacro}macro")
            assert "up_axis:=native" in macro.get("params").split()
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


@pytest.mark.parametrize("cli", [build, export])
@pytest.mark.parametrize("nested", [".", "output"])
def test_cli_refuses_ignored_destination(tmp_path, monkeypatch, capsys, cli, nested):
    working = tmp_path / "fingertip"
    shutil.copytree(EXAMPLE, working)
    monkeypatch.setattr(export, "extract", lambda *args, **kwargs: working)
    source = str(working) if cli is build else "fingertip.SLDASM"
    destination = working / nested
    monkeypatch.setattr(sys, "argv", [
        cli.__name__, source, "--ros2", "--ros-pkg-dir", str(destination),
        "--colcon-ignore",
    ])
    with pytest.raises(SystemExit) as error:
        cli.main()
    assert error.value.code
    assert "COLCON_IGNORE" in capsys.readouterr().err
    assert not (working / "COLCON_IGNORE").exists()
    assert not (destination / "fingertip_description").exists()


@pytest.mark.parametrize("endpoint", ["zip", "zip/start"])
@pytest.mark.parametrize("destination", [".", "output"])
def test_http_refuses_ignored_destination(tmp_path, endpoint, destination):
    graph = GraphState.load(EXAMPLE / "graph.json")
    with _server(tmp_path, graph, "") as (base, config):
        shutil.copytree(EXAMPLE / "meshes", config.parent / "meshes")
        query = urllib.parse.urlencode({
            "ros": 2, "ack": 1, "ros_pkg_dir": destination, "colcon_ignore": 1,
        })
        request = urllib.request.Request(
            f"{base}/api/export/{endpoint}?{query}", headers=LAYOUT_HEADER)
        with pytest.raises(urllib.error.HTTPError) as error:
            urllib.request.urlopen(request)
        assert error.value.code == 400
        assert "COLCON_IGNORE" in json.load(error.value)["error"]
        assert not (config.parent / "COLCON_IGNORE").exists()
        assert not (config.parent / destination / "t_description").exists()


def test_opt_in_after_saving_an_internal_destination_is_refused(tmp_path):
    graph = GraphState.load(EXAMPLE / "graph.json")
    with _server(tmp_path, graph, "") as (base, config):
        shutil.copytree(EXAMPLE / "meshes", config.parent / "meshes")
        _export_layout(base, "ros=2&ack=1&ros_pkg_dir=internal")
        working = config.parent
        assert (working / "internal/t_description/package.xml").is_file()
        assert not (working / "COLCON_IGNORE").exists()
        with pytest.raises(urllib.error.HTTPError) as error:
            _export_layout(base, "ros=2&ack=1&ros_pkg_dir=&colcon_ignore=1")
        assert error.value.code == 400
        assert "COLCON_IGNORE" in json.load(error.value)["error"]
        assert not (working / "COLCON_IGNORE").exists()
        assert read_ros_package_destination(working) == "internal"

        with pytest.raises(urllib.error.HTTPError) as error:
            _export_layout(base, "ros=2&ack=1&ros_pkg_dir=../external&colcon_ignore=1")
        assert error.value.code == 400
        assert not (working / "COLCON_IGNORE").exists()
        assert not (working.parent / "external").exists()

        _export_layout(base, "ros=2&ack=1&ros_pkg_dir=")
        assert read_ros_package_destination(working) == ""
        with pytest.raises(urllib.error.HTTPError) as error:
            _export_layout(base, "ros=2&ack=1&ros_pkg_dir=../external&colcon_ignore=1")
        assert error.value.code == 400
        assert not (working / "COLCON_IGNORE").exists()

        shutil.move(working / "internal/t_description", tmp_path / "relocated")
        save_ros_package_destination(working, working / "internal")
        with pytest.raises(urllib.error.HTTPError) as error:
            _export_layout(base, "ros=2&ack=1&colcon_ignore=1")
        assert error.value.code == 400
        assert not (working / "COLCON_IGNORE").exists()
        _export_layout(base, "ros=2&ack=1&ros_pkg_dir=../external&colcon_ignore=1")
        assert (working.parent / "external/t_description/package.xml").is_file()
        assert (working / "COLCON_IGNORE").is_file()


def test_regeneration_refuses_destination_hidden_by_an_existing_marker(tmp_path):
    graph = GraphState.load(EXAMPLE / "graph.json")
    with _server(tmp_path, graph, "") as (base, config):
        shutil.copytree(EXAMPLE / "meshes", config.parent / "meshes")
        _export_layout(base, "ros=2&ack=1&ros_pkg_dir=internal")
        working = config.parent
        manifest = working / "internal/t_description/package.xml"
        original = manifest.stat().st_mtime_ns
        marker = working / "COLCON_IGNORE"
        marker.touch()

        code, response = _post_json(base, "/api/ros2_package", {})

        assert code == 400
        assert "COLCON_IGNORE" in response["error"]
        assert manifest.stat().st_mtime_ns == original
        assert marker.is_file()


def test_ignored_jefy_subassembly_can_still_be_mounted_or_expanded(tmp_path, monkeypatch):
    graph = GraphState.load(JEFY / "graph.json")
    instance = next(c for c in graph.components if c.name == "leg_right_krs-1")
    sub = graph.subassemblies[instance.part_path]
    asset = tmp_path / "asset"
    working = asset / "leg"
    working.mkdir(parents=True)
    shutil.copytree(JEFY / "meshes", working / "meshes")
    GraphState(robot_name="leg", source_assembly=instance.part_path,
               **sub.model_dump()).save(working / "graph.json")
    share = asset / "share"
    build.build(str(working), ros_pkg=True, ros_version=2, ros_pkg_dir=share,
                package_revision=True)
    marker = working / "COLCON_IGNORE"
    assert not marker.exists()
    assert (working / "sw2robot_revision.json").is_file()
    index = share / "ament_index/resource_index/packages"
    index.mkdir(parents=True)
    (index / "leg_description").touch()
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(asset))

    parent = tmp_path / "jefy"
    shutil.copytree(JEFY, parent)
    config = parent / "reuse.yaml"

    def export_parent(settings, output):
        config.write_text(settings, encoding="utf-8")
        build.build(str(parent), config_path=str(config), ros_pkg=True,
                    ros_version=2, ros_pkg_dir=output)
        urdf_dir = output / "jefy_description/urdf"
        return {file.name: file.read_bytes() for file in urdf_dir.glob("*.xacro")} | {
            "package.xml": (urdf_dir.parent / "package.xml").read_bytes(),
        }

    mounted = (f"no_expand: [{instance.name}]\npackages:\n"
               f"  {instance.name}: {{package: leg_description, work_dir: ../asset/leg}}\n")
    expanded = f"expand: [{instance.name}]\n"
    before_mount = export_parent(mounted, tmp_path / "mount-before")
    before_expand = export_parent(expanded, tmp_path / "expand-before")
    assert b"leg_description" in before_mount["package.xml"]
    assert any(b"$(find leg_description)" in data for data in before_mount.values())
    assert b"leg_description" not in before_expand["package.xml"]
    assert any(f'{instance.link_name}_'.encode() in data for data in before_expand.values())

    build.build(str(working), ros_pkg=True, ros_version=2, ros_pkg_dir=share,
                package_revision=True, colcon_ignore=True)
    assert marker.is_file()
    assert export_parent(mounted, tmp_path / "mount-after") == before_mount
    assert export_parent(expanded, tmp_path / "expand-after") == before_expand


def test_regeneration_retries_a_failed_custom_destination(tmp_path, monkeypatch):
    working = tmp_path / "fingertip"
    shutil.copytree(EXAMPLE, working)
    destination = tmp_path / "ros"
    with monkeypatch.context() as patch:
        def fail_write(*args, **kwargs):
            raise OSError("test write failure")

        patch.setattr(ros2_package_state, "write_ros_description_package", fail_write)
        with pytest.raises(OSError, match="test write failure"):
            build.build(str(working), ros_pkg=True, ros_version=2, ros_pkg_dir=destination,
                        colcon_ignore=True)
    assert not (working / "COLCON_IGNORE").exists()
    ros2_package_state.regenerate_package(working, "fingertip")
    assert (destination / "fingertip_description/package.xml").is_file()
    assert not (tmp_path / "fingertip_description").exists()
    assert not (working / "COLCON_IGNORE").exists()
    assert ros2_package_state.package_status(working, "fingertip") == {
        "enabled": True, "up_to_date": True}
