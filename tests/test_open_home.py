from sw2robot.editor.webserver import _list_packages


def test_open_home_lists_only_direct_packages(tmp_path):
    for folder in ("direct", "group/nested"):
        urdf = tmp_path / folder / "urdf"
        urdf.mkdir(parents=True)
        (urdf / "robot.urdf").write_text('<robot name="robot"><link name="base"/></robot>')

    assert _list_packages(str(tmp_path)) == [{"name": "direct", "path": str(tmp_path / "direct")}]
