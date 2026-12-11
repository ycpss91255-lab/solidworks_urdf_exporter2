#!/bin/sh
set -eu
work=$(mktemp -d)
trap 'if [ -n "${server:-}" ]; then kill "$server" 2>/dev/null || true; fi; rm -rf "$work"' EXIT
artifacts=${E2E_ARTIFACTS:-"$work"}
mkdir -p "$artifacts"
screenshot=${1:-"$artifacts/cad-frames.png"}
port=${E2E_PORT:-8090}
url="http://localhost:$port"
cp -a examples/fingertip "$work"
pkg="$work/fingertip"
python - "$pkg" <<'PY'
import json
import sys
from pathlib import Path

import yaml

path = Path(sys.argv[1]) / "graph.json"
graph = json.loads(path.read_text())
graph["coordinate_systems"] = [{
    "name": "InspectionMount",
    "document_from_frame": [1, 0, 0, 0.02, 0, 1, 0, 0.01, 0, 0, 1, 0.02, 0, 0, 0, 1],
}]
graph["reference_axes"] = [{
    "name": "HingeGuide",
    "document_point": [0.005, 0, 0.025],
    "document_direction": [0, 1, 0],
}]
path.write_text(json.dumps(graph))
config = path.with_name("fingertip.joints.yaml")
settings = yaml.safe_load(config.read_text())
settings.pop("joints")
settings["axis_joints"] = [
    {"axis": "HingeGuide", "parent": "fingertip_front_2", "child": "fingertip_back_1"},
]
config.write_text(yaml.safe_dump(settings))
PY
input="$pkg"
if [ "${E2E_EXPORTED_PACKAGE:-0}" = 1 ]; then
    python -m sw2robot.exporter.build "$pkg" --config "$pkg/fingertip.joints.yaml" --ros2
    input="$work/fingertip_description/urdf/fingertip_description.urdf"
else
    python -m sw2robot.exporter.build "$pkg" --config "$pkg/fingertip.joints.yaml"
fi
if [ "${E2E_LEGACY_CAD_AXES:-0}" = 1 ]; then
    python - "$pkg" <<'PY'
import sys
from pathlib import Path

from sw2robot.exporter.urdf_writer import cad_axes_path, with_cad_axis_markers

urdf = Path(sys.argv[1]) / "urdf" / "fingertip.urdf"
sidecar = cad_axes_path(urdf)
text = with_cad_axis_markers(urdf.read_text(encoding="utf-8"), urdf)
urdf.write_text(text, encoding="utf-8")
sidecar.unlink()
PY
fi
python -m sw2robot.editor.webserver "$input" --port "$port" --no-browser > "$artifacts/cad-frames-editor.log" 2>&1 &
server=$!
for attempt in $(seq 1 60); do
    if curl -fsS "$url/api/info" >/dev/null 2>&1; then break; fi
    kill -0 "$server" 2>/dev/null || break
    sleep 1
done
curl -fsS "$url/api/info" >/dev/null || { cat "$artifacts/cad-frames-editor.log"; exit 1; }
if [ ! -e tests/e2e/node_modules ] && [ -n "${E2E_NODE_MODULES:-}" ]; then
    ln -s "$E2E_NODE_MODULES" tests/e2e/node_modules
fi
node tests/e2e/verify_cad_frames.mjs "$url" "$screenshot"
