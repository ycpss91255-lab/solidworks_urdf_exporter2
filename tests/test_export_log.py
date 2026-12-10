import shutil
import sys
from pathlib import Path

from sw2robot.exporter import build


def test_cli_writes_export_log_outside_package(tmp_path, monkeypatch):
    source = Path(__file__).resolve().parents[1] / "examples" / "fingertip"
    package = tmp_path / "fingertip"
    shutil.copytree(source, package)
    log = tmp_path / "requested.log"
    monkeypatch.setattr(sys, "argv", ["build", str(package), "--export-log", str(log)])

    build.main()

    assert (package / "urdf" / "fingertip.urdf").is_file()
    assert "fingertip.urdf" in log.read_text(encoding="utf-8")
    assert not list(package.rglob("*.log"))
