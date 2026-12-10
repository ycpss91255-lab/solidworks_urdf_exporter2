"""Prepare the disposable fingertip CAD source report fixture."""

import sys
from pathlib import Path
from shutil import copytree

from sw2robot.exporter.cad_source import make_manifest, save_manifest
from sw2robot.exporter.export import build


if __name__ == "__main__":
    fixture = Path(__file__).resolve().parents[2] / "examples" / "fingertip"
    work, part = map(Path, sys.argv[1:])
    copytree(fixture, work)
    root = part.with_name("fingertip.SLDASM")
    root.write_bytes(b"CAD")
    part.write_bytes(b"CAD")
    build(work, check_geometry=False)
    save_manifest(work, make_manifest(
        work, root, "Default", [(part, "Machined")], "34.0", "0.1",
    ))
