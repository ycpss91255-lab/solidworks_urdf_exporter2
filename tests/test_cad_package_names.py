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
