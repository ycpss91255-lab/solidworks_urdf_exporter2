"""CAD provenance checks using the official fingertip example as the export."""
import hashlib
import shutil
from pathlib import Path

from sw2robot.exporter.cad_source import check_manifest, make_manifest, public_manifest


def test_cad_source_detects_one_changed_part(tmp_path):
    work = tmp_path / "work"
    shutil.copytree(Path(__file__).parents[1] / "examples" / "fingertip", work)
    source = tmp_path / "cad"
    source.mkdir()
    assembly = source / "fingertip.SLDASM"
    part = source / "finger.SLDPRT"
    for file in (assembly, part):
        file.write_bytes(b"CAD")
    manifest = make_manifest(
        work, assembly, "Default", [(part, "Machined")], "34.0", "0.1"
    )
    assert [(file["path"], file["configuration"], file["sha256"]) for file in manifest["files"]] == [
        ("fingertip.SLDASM", "Default", hashlib.sha256(b"CAD").hexdigest()),
        ("finger.SLDPRT", "Machined", hashlib.sha256(b"CAD").hexdigest()),
    ]
    assert check_manifest(manifest, work)["status"] == "unchanged"
    part.write_bytes(b"CaD")
    assert check_manifest(manifest, work)["changes"] == [
        {"path": "finger.SLDPRT", "status": "changed"}
    ]
    exported = public_manifest(manifest)
    assert "source_root" not in exported
    assert check_manifest(exported, source)["changes"] == [
        {"path": "finger.SLDPRT", "status": "changed"}
    ]
