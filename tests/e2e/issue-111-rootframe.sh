#!/bin/sh
set -eu
phase=$1
fixture=examples/fingertip
work=$(mktemp -d)
trap 'if [ -n "${server:-}" ]; then kill "$server" 2>/dev/null || true; fi; rm -rf "$work"' EXIT
model="$work/fingertip"
mkdir -p /slot/artifacts "$model"
cp -r "$fixture/graph.json" "$fixture/meshes" "$model/"
cp "$fixture/fingertip.joints.yaml" "$work/config.yaml"
printf '\ncoordinate_system_links: off\n' >> "$work/config.yaml"
python - "$model" "$work/config.yaml" <<'PY'
import sys
from unittest.mock import patch
from sw2robot.exporter import export

package, config = sys.argv[1:]
sys.argv = ["export", "fingertip.SLDASM", "--config", config, "--ros2"]
# Replay the official extracted graph and meshes in Linux without SolidWorks.
with patch.object(export, "extract", return_value=package):
    export.main()
PY
python -m sw2robot.editor.webserver "$model" --port 8090 --no-browser > "/slot/artifacts/issue-111-$phase-editor.log" 2>&1 &
server=$!
for attempt in $(seq 1 60); do
    curl -fsS http://localhost:8090/api/info >/dev/null 2>&1 && break
    kill -0 "$server" 2>/dev/null || break
    sleep 1
done
curl -fsS http://localhost:8090/api/info >/dev/null || { cat "/slot/artifacts/issue-111-$phase-editor.log"; exit 1; }
cd tests/e2e
test -e node_modules || ln -s /opt/sw2robot-e2e/node_modules node_modules
node issue-111-rootframe.mjs http://localhost:8090 "$model" "$work/config.yaml" "$phase"
