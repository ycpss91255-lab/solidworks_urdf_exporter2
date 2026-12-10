#!/bin/sh
set -eu
work=$(mktemp -d)
trap 'if [ -n "${server:-}" ]; then kill "$server" 2>/dev/null || true; fi; rm -rf "$work"' EXIT
port=${E2E_PORT:-8090}
url="http://127.0.0.1:$port"
cp -a examples/fingertip "$work"
pkg="$work/fingertip"
if [ "${E2E_ROOT_WITHOUT_FRAMES:-0}" != 1 ]; then
python - "$pkg" <<'PY'
import json
import sys
from pathlib import Path

path = Path(sys.argv[1]) / "graph.json"
graph = json.loads(path.read_text(encoding="utf-8"))
graph["coordinate_systems"] = [{
    "name": "PanelMount",
    "document_from_frame": [0, -1, 0, 0.02, 1, 0, 0, 0.01, 0, 0, 1, 0.03, 0, 0, 0, 1],
}]
part = graph["components"][0]
graph["part_coordinate_systems"] = {part["part_path"]: [{
    "name": "InspectionMount",
    "document_from_frame": [1, 0, 0, 0.02, 0, 1, 0, 0.01, 0, 0, 1, 0.02, 0, 0, 0, 1],
}]}
path.write_text(json.dumps(graph), encoding="utf-8")
PY
fi
python -m sw2robot.exporter.build "$pkg" --config "$pkg/fingertip.joints.yaml"
python -m sw2robot.editor.webserver "$pkg" --port "$port" --no-browser > "$work/editor.log" 2>&1 &
server=$!
for attempt in $(seq 1 60); do
    kill -0 "$server" 2>/dev/null || break
    if curl -fsS "$url/api/info" >/dev/null 2>&1; then break; fi
    sleep 1
done
if ! kill -0 "$server" 2>/dev/null || ! curl -fsS "$url/api/info" >/dev/null; then
    cat "$work/editor.log"
    exit 1
fi
node tests/e2e/verify_root_cad_frame.mjs "$url" "$@"
