#!/bin/sh
# Run from the repository root with tests/e2e dependencies and Chromium installed.
set -eu
work=$(mktemp -d)
trap 'if [ -n "${server:-}" ]; then kill "$server" 2>/dev/null || true; wait "$server" 2>/dev/null || true; fi; rm -rf "$work"' EXIT
screenshots=${1:-}
if [ -n "${E2E_PORT:-}" ]; then set -- --port "$E2E_PORT"; else set --; fi
model="$work/fingertip"
cp -a examples/fingertip "$model"
python -m sw2robot.exporter.build "$model" --ros2 --config "$model/fingertip.joints.yaml"
python -u -m sw2robot.editor.webserver "$model" --no-browser "$@" >"$work/editor.log" 2>&1 &
server=$!
for i in $(seq 1 60); do
    kill -0 "$server" 2>/dev/null || break
    port=$(sed -n 's/^\[sw2robot.web\] open http:\/\/127\.0\.0\.1:\([0-9][0-9]*\)$/\1/p' "$work/editor.log")
    url="http://127.0.0.1:$port"
    if [ -n "$port" ] && curl -fsS "$url/api/info" >/dev/null 2>&1; then
        node tests/e2e/verify_ros2_package.mjs "$url" \
            "$work/fingertip_description/urdf/fingertip_description.urdf" "$screenshots"
        exit
    fi
    sleep 1
done
cat "$work/editor.log"
exit 1
