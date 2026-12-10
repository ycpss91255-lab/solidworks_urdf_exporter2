#!/bin/sh
# Run from the repository root with tests/e2e dependencies and Chromium installed.
set -eu
work=$(mktemp -d)
trap 'if [ -n "${server:-}" ]; then kill "$server" 2>/dev/null || true; wait "$server" 2>/dev/null || true; fi; rm -rf "$work"' EXIT
port=${E2E_PORT:-8096}
model="$work/fingertip"
cp -a examples/fingertip "$model"
python -m sw2robot.exporter.build "$model" --ros2 --config "$model/fingertip.joints.yaml"
python -m sw2robot.editor.webserver "$model" --port "$port" --no-browser >"$work/editor.log" 2>&1 &
server=$!
url="http://127.0.0.1:$port"
for i in $(seq 1 60); do
    if curl -fsS "$url/api/info" >/dev/null 2>&1; then
        node tests/e2e/verify_ros2_package.mjs "$url" \
            "$work/fingertip_description/urdf/fingertip_description.urdf" "$@"
        exit
    fi
    kill -0 "$server" 2>/dev/null || break
    sleep 1
done
cat "$work/editor.log"
exit 1
