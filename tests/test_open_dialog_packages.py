import json
import os
import shutil
import threading
import urllib.request
from pathlib import Path
from urllib.parse import urlencode

from sw2robot.editor import webserver
from sw2robot.exporter.export import build

EXAMPLES = Path(__file__).resolve().parents[1] / "examples"


def test_open_dialog_lists_official_packages_two_levels_down(tmp_path, monkeypatch):
    root = tmp_path / "src"
    group = root / "group"
    expected = []
    for name in ("fingertip", "quadruped"):
        package = group / name
        shutil.copytree(EXAMPLES / name, package)
        build(str(package))
        expected.append({"name": name, "path": str(package), "relative_path": f"group/{name}"})

    description = group / "fingertip_description"
    (description / "urdf").mkdir(parents=True)
    (description / "urdf" / "fingertip.urdf.xacro").touch()
    direct_description = root / "description"
    shutil.copytree(description, direct_description)
    (group / "shared.xacro").touch()
    beyond_limit = group / "extra" / "level"
    beyond_limit.mkdir(parents=True)
    shutil.copyfile(group / "fingertip" / "urdf" / "fingertip.urdf",
                    beyond_limit / "fingertip.urdf")

    monkeypatch.setattr(webserver._Handler, "root_dir", str(root))
    server, _ = webserver._bind_free_port(webserver._Handler, 0)
    thread = threading.Thread(target=server.serve_forever, kwargs={"poll_interval": 0.01})
    thread.start()
    base = f"http://127.0.0.1:{server.server_address[1]}"
    try:
        with urllib.request.urlopen(base + "/api/list", timeout=5) as response:
            assert json.load(response) == expected
        unavailable = {"name": description.name, "path": str(description), "reason": "xacro_only"}
        with urllib.request.urlopen(base + "/api/list?include_unavailable=1", timeout=5) as response:
            assert json.load(response) == [
                {"name": direct_description.name, "path": str(direct_description),
                 "reason": "xacro_only"},
                expected[0], {**unavailable, "relative_path": "group/fingertip_description"}, expected[1],
            ]
        # Browsing package rows should not deserialize their CAD graphs.
        graph_reads = []
        cad_robot_name = webserver._cad_robot_name

        def read_graph(path):
            graph_reads.append(path)
            return cad_robot_name(path)

        monkeypatch.setattr(webserver, "_cad_robot_name", read_graph)
        with urllib.request.urlopen(base + "/api/fs?" + urlencode({"path": group}),
                                    timeout=5) as response:
            assert {**unavailable, "package": False} in json.load(response)["dirs"]
        assert graph_reads == []
        with urllib.request.urlopen(base + "/api/fs?" + urlencode({"path": root}),
                                    timeout=5) as response:
            assert {"name": group.name, "path": str(group), "package": False} in (
                json.load(response)["dirs"]
            )
    finally:
        server.shutdown()
        thread.join()
        server.server_close()


def _package(path):
    (path / "urdf").mkdir(parents=True)
    (path / "urdf" / "robot.urdf").touch()


def test_same_name_packages_have_distinct_relative_paths(tmp_path):
    for group in ("left", "right"):
        _package(tmp_path / group / "robot_description")
    assert [row["relative_path"] for row in webserver._list_packages(tmp_path)] == [
        "left/robot_description", "right/robot_description",
    ]


def test_open_dialog_skips_generated_subtrees_but_lists_packages(tmp_path):
    for folder in ("build", "install", "log", "node_modules"):
        _package(tmp_path / folder / "nested")
    _package(tmp_path / "build")
    _package(tmp_path / "group" / "install")
    rows = webserver._list_packages(tmp_path, include_unavailable=True)
    assert [Path(row["path"]).relative_to(tmp_path).as_posix() for row in rows] == [
        "build", "group/install",
    ]


def test_open_dialog_bounds_directory_reads(tmp_path, monkeypatch):
    tree = tmp_path / "tree"
    nodes = tmp_path / "nodes"
    for group in range(10):
        for child in range(10):
            (tree / str(group) / str(child) / "deeper" / "deepest").mkdir(parents=True)
    excluded = nodes / "node_modules"
    for child in range(30):
        (excluded / str(child)).mkdir(parents=True)

    reads = []

    def count(original):
        def read(path):
            reads.append(Path(path))
            return original(path)
        return read

    monkeypatch.setattr(os, "listdir", count(os.listdir))
    monkeypatch.setattr(os, "scandir", count(os.scandir))
    assert webserver._list_packages(tree, include_unavailable=True) == []
    assert len(reads) <= 111
    assert all(len(path.relative_to(tree).parts) <= 2 for path in reads)

    reads.clear()
    assert webserver._list_packages(nodes, include_unavailable=True) == []
    assert len(reads) <= 2
    assert all(excluded not in path.parents for path in reads)
