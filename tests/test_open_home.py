from sw2robot.editor.webserver import _list_packages


def test_open_home_lists_only_direct_packages(tmp_path):
    for folder in ("direct", "group/nested"):
        urdf = tmp_path / folder / "urdf"
        urdf.mkdir(parents=True)
        (urdf / "robot.urdf").write_text('<robot name="robot"><link name="base"/></robot>')

    assert _list_packages(str(tmp_path)) == [{"name": "direct", "path": str(tmp_path / "direct")}]


def test_open_home_missing_or_empty_root(tmp_path):
    assert _list_packages(str(tmp_path / "missing")) == []
    assert _list_packages(str(tmp_path)) == []


def test_open_home_keeps_unicode_package_beside_incomplete_folders(tmp_path):
    (tmp_path / "empty" / "urdf").mkdir(parents=True)
    (tmp_path / "unbuilt").mkdir()
    (tmp_path / "unbuilt" / "graph.json").write_text("{}")
    package = tmp_path / "機器人"
    package.mkdir()
    (package / "robot.urdf").write_text('<robot name="robot"><link name="base"/></robot>')

    # A graph is listed even before the first build. Opening it checks its contents.
    assert _list_packages(str(tmp_path)) == [
        {"name": p.name, "path": str(p)} for p in (tmp_path / "unbuilt", package)
    ]
