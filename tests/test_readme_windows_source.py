from pathlib import Path

import pytest


@pytest.mark.parametrize(
    "command",
    [
        "py -0p",
        'py -3 -m pip install -e ".[ui]"',
        "py -3 -m sw2robot.editor.webserver examples/fingertip",
    ],
)
def test_readme_windows_source_quick_start(command):
    readme = (Path(__file__).resolve().parents[1] / "README.md").read_text(
        encoding="utf-8"
    )
    assert f"`{command}`" in readme or command in readme.splitlines()
