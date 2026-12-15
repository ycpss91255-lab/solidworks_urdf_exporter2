import json
import os
import shutil
import threading
import urllib.request
from contextlib import contextmanager
from pathlib import Path
from urllib.parse import urlencode

import pytest

from sw2robot.editor import webserver
from sw2robot.exporter.export import build

EXAMPLES = Path(__file__).resolve().parents[1] / "examples"


@contextmanager
def _open_dialog_server(root, monkeypatch):
    monkeypatch.setattr(webserver._Handler, "root_dir", str(root))
    server, _ = webserver._bind_free_port(webserver._Handler, 0)
    thread = threading.Thread(target=server.serve_forever, kwargs={"poll_interval": 0.01})
    thread.start()
    try:
        yield f"http://127.0.0.1:{server.server_address[1]}"
    finally:
        server.shutdown()
        thread.join()
        server.server_close()


def _browse(base, path):
    with urllib.request.urlopen(base + "/api/fs?" + urlencode({"path": path}),
                                timeout=5) as response:
        assert response.status == 200
        return json.load(response)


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

    with _open_dialog_server(root, monkeypatch) as base:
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
            folder = json.load(response)
            assert {"name": group.name, "path": str(group), "package": False} in folder["dirs"]
            assert folder["packages"] == [
                {"relative_path": row["relative_path"], "path": row["path"]} for row in expected
            ]
        assert graph_reads == []


def _package(path):
    (path / "urdf").mkdir(parents=True)
    (path / "urdf" / "robot.urdf").touch()


@pytest.mark.parametrize("target_kind", ["dangling", "loop", "denied"])
def test_open_dialog_fs_skips_broken_symlinks(tmp_path, monkeypatch, target_kind):
    root = tmp_path / "workspace"
    _package(root / "good")
    locked = tmp_path / "locked"
    target = locked / "target"
    target.mkdir(parents=True)
    link = root / "broken.urdf"
    targets = {"dangling": tmp_path / "missing", "loop": link, "denied": target}
    try:
        link.symlink_to(targets[target_kind], target_is_directory=True)
    except (NotImplementedError, OSError) as error:
        pytest.skip(f"directory symlinks unavailable: {error}")

    if target_kind == "denied":
        locked.chmod(0)
    try:
        if target_kind == "denied":
            try:
                link.stat()
            except PermissionError:
                pass
            else:
                pytest.skip("directory permissions do not block traversal")
        with _open_dialog_server(root, monkeypatch) as base:
            result = _browse(base, root)
        assert [row["name"] for row in result["dirs"]] == ["good"]
        assert result["files"] == []
    finally:
        locked.chmod(0o700)


def test_open_dialog_does_not_descend_into_invalid_cad_package(tmp_path, monkeypatch):
    _package(tmp_path / "bad")
    (tmp_path / "bad" / "graph.json").write_text("{invalid", encoding="utf-8")
    _package(tmp_path / "good")
    with _open_dialog_server(tmp_path, monkeypatch) as base:
        for query in ("", "?include_unavailable=1"):
            with urllib.request.urlopen(base + "/api/list" + query, timeout=5) as response:
                assert [row["name"] for row in json.load(response)] == ["good"]


def test_open_dialog_fs_bounds_directory_reads(tmp_path, monkeypatch):
    folders = [tmp_path / f"folder-{index:03}" for index in range(450)]
    for folder in folders:
        folder.mkdir()
    (tmp_path / "late.urdf").touch()

    reads = []

    def count(original):
        def read(path):
            reads.append(Path(path))
            return original(path)
        return read

    monkeypatch.setattr(os, "listdir", count(os.listdir))
    monkeypatch.setattr(os, "scandir", count(os.scandir))
    with _open_dialog_server(tmp_path, monkeypatch) as base:
        result = _browse(base, tmp_path)
    assert [row["name"] for row in result["dirs"]] == [folder.name for folder in folders[:400]]
    assert [row["name"] for row in result["files"]] == ["late.urdf"]
    assert len(reads) <= 401
    assert set(reads) <= {tmp_path, *folders[:400]}


def test_folder_limits_nested_probes_across_groups(tmp_path, monkeypatch):
    for group in ("a", "b"):
        for index in range(201):
            (tmp_path / group / f"folder-{index:03}").mkdir(parents=True)
    (tmp_path / "description").mkdir()
    (tmp_path / "description" / "robot.xacro").touch()
    reads = []
    probe = webserver._open_dialog_probe

    def count(path, **kwargs):
        reads.append(Path(path))
        return probe(path, **kwargs)

    monkeypatch.setattr(webserver, "_open_dialog_probe", count)
    with _open_dialog_server(tmp_path, monkeypatch) as base:
        folder = _browse(base, tmp_path)
    assert folder["packages_truncated"]
    assert len(reads) == 403  # three direct folders and 400 nested probes
    assert reads[-2] == tmp_path / "b" / "folder-198"
    assert folder["dirs"][-1]["reason"] == "xacro_only"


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
