"""Default fingertip exports retain the fork main geometry and config."""

import hashlib
import json
import shutil
from pathlib import Path

import pytest
from test_golden_cad_pipeline import without_link_key_stamps

from sw2robot.exporter.export import build

FINGERTIP = Path(__file__).resolve().parents[1] / "examples" / "fingertip"

# SHA-256 of unmodified output bytes from fork main eefee9f2302d.
MAIN_CONFIG_SHA = "dae996716ac30d410bc3e596ea6563bbfa2e855321dafccbd9d3fd5c56efd337"


@pytest.mark.parametrize(("with_cad_frame", "urdf_sha"), [
    pytest.param(False, "b6d350318d6a255c2ede2b36cc3d6008fbb45f093c55dd24f733fea5996ffde6",
                 id="official-fingertip"),
    pytest.param(True, "00b9870795334a32dfcb5ee7c76d1a8a7ee5ef54d5b2afa3e359f462203f89bc",
                 id="default-auto-frame"),
])
def test_default_frame_link_export_matches_main(tmp_path, with_cad_frame, urdf_sha):
    pkg = tmp_path / "fingertip"
    shutil.copytree(FINGERTIP, pkg)
    if with_cad_frame:
        graph = pkg / "graph.json"
        data = json.loads(graph.read_bytes())
        data["coordinate_systems"] = [{
            "name": "FixtureMount",
            "document_from_frame": [
                1, 0, 0, 0.02, 0, 1, 0, 0.01, 0, 0, 1, 0.02, 0, 0, 0, 1],
        }]
        graph.write_text(json.dumps(data), encoding="utf-8")

    config = pkg / "fingertip.joints.yaml"
    # Older worktrees can retain CRLF from before .gitattributes pinned LF.
    # Feed both revisions the committed LF input and compare raw output bytes.
    config.write_bytes(config.read_bytes().replace(b"\r\n", b"\n"))
    build(pkg, config_path=config)
    urdf = without_link_key_stamps((pkg / "urdf/fingertip.urdf").read_bytes())
    if with_cad_frame:
        markers = json.loads((pkg / "cad_axes.fingertip.json").read_bytes())
        assert markers["frames"] == {"FixtureMount": "FixtureMount"}
        assert b"sw2robot-cad-frame:" not in urdf
        # Restore only the moved comment to compare all other output bytes.
        urdf = urdf.replace(
            b'<link name="FixtureMount"/>',
            b'<link name="FixtureMount"><!-- sw2robot-cad-frame: "FixtureMount" --></link>',
        )
    assert hashlib.sha256(urdf).hexdigest() == urdf_sha
    assert hashlib.sha256(config.read_bytes()).hexdigest() == MAIN_CONFIG_SHA
