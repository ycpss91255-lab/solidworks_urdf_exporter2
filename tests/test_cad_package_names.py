from pathlib import Path

import pytest

from sw2robot.exporter.export import _pkg_paths


@pytest.mark.parametrize(
    ("filename", "override", "expected"),
    [
        ("\u9752\u5c71.SLDASM", None, "qingshan"),
        ("\u9752\u5c71.SLDASM", "MyRobot", "MyRobot"),
        ("MyRobot.SLDASM", None, "MyRobot"),
    ],
)
def test_cad_working_package_name(tmp_path, filename, override, expected):
    name, directory = _pkg_paths(filename, tmp_path, override)

    assert name == expected
    assert Path(directory) == tmp_path / expected


def test_cad_working_package_reuses_legacy_name(tmp_path):
    existing = tmp_path / "QingShan"
    existing.mkdir()
    config = existing / "QingShan.joints.yaml"
    config.write_text("# authored settings\n", encoding="utf-8")

    name, directory = _pkg_paths("\u9752\u5c71.SLDASM", tmp_path, None)

    assert (name, Path(directory)) == ("QingShan", existing)
    assert config.read_text(encoding="utf-8") == "# authored settings\n"


@pytest.mark.parametrize("legacy", [False, True])
def test_cad_export_and_editor_open(tmp_path, monkeypatch, legacy):
    from xml.etree import ElementTree

    import trimesh

    from sw2robot.editor.core import import_module
    from sw2robot.exporter import export as exporter
    from sw2robot.exporter.graph_builder import GraphBuilder

    filename = "\u9752\u5c71.SLDASM"
    name = "QingShan" if legacy else "qingshan"
    package = tmp_path / name
    config = package / f"{name}.joints.yaml"
    authored = b"# authored settings\ndensity: 1234\n"
    if legacy:
        package.mkdir()
        config.write_bytes(authored)

    def extract_graph(assembly_path, out_dir, robot_name, *args, **kwargs):
        selected, directory = _pkg_paths(assembly_path, out_dir, robot_name)
        builder = GraphBuilder(selected)
        builder.add_part("base", trimesh.creation.box(), fixed=True)
        assert Path(builder.write(out_dir)) == Path(directory)
        return directory

    monkeypatch.setattr(exporter, "extract", extract_graph)
    urdf = Path(exporter.export(filename, tmp_path, ros_pkg=True, ros_version=2))
    assert urdf == package / "urdf" / f"{name}.urdf"
    assert ElementTree.parse(urdf).getroot().get("name") == name
    assert config.is_file()
    if legacy:
        assert config.read_bytes() == authored
    manifest = tmp_path / "qingshan_description" / "package.xml"
    assert ElementTree.parse(manifest).findtext("name") == "qingshan_description"

    assert import_module(package, config_path=config).robot_name == name
