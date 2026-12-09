#!/bin/sh
set -eu
work=$(mktemp -d)
trap 'if [ -n "${server:-}" ]; then kill "$server" 2>/dev/null || true; fi; rm -rf "$work"' EXIT
cp -a examples/fingertip "$work"
pkg="$work/fingertip"
python - "$pkg" <<'PY'
import json
import sys
from pathlib import Path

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
with path.with_name("fingertip.joints.yaml").open("a") as config:
    config.write("\naxis_joints:\n  - {axis: HingeGuide, parent: fingertip_front_2, child: fingertip_back_1}\n")
PY
python -m sw2robot.exporter.build "$pkg" --config "$pkg/fingertip.joints.yaml"
mkdir -p /slot/artifacts
python -m sw2robot.editor.webserver "$pkg" --port 8090 --no-browser > /slot/artifacts/cad-frames-editor.log 2>&1 &
server=$!
for attempt in $(seq 1 60); do
    if curl -fsS http://localhost:8090/api/info >/dev/null 2>&1; then break; fi
    kill -0 "$server" 2>/dev/null || break
    sleep 1
done
curl -fsS http://localhost:8090/api/info >/dev/null || { cat /slot/artifacts/cad-frames-editor.log; exit 1; }
cd tests/e2e
test -e node_modules || ln -s /opt/sw2robot-e2e/node_modules node_modules
node verify_cad_frames.mjs http://localhost:8090 "$1"
