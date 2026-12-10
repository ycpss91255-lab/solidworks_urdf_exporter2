#!/bin/sh
set -eu
work=$(mktemp -d)
server=
cleanup() {
    if [ -n "$server" ]; then
        kill "$server" 2>/dev/null || true
        wait "$server" 2>/dev/null || true
    fi
    rm -rf "$work"
}
trap cleanup EXIT

port=${E2E_PORT:-8096}
url="http://127.0.0.1:$port"
cp -a examples/quadruped "$work"
model="$work/quadruped"
config="$model/quadruped.joints.yaml"
python -m sw2robot.exporter.build "$model" --config "$config"
python -u -m sw2robot.editor.webserver "$model" --port "$port" --no-browser \
    > "$work/editor.log" 2>&1 &
server=$!
for attempt in $(seq 1 60); do
    kill -0 "$server" 2>/dev/null || break
    if curl -fsS "$url/api/info" >/dev/null 2>&1; then
        if node tests/e2e/verify_bulk_types.mjs "$url" "$config"; then
            exit 0
        fi
        break
    fi
    sleep 1
done
cat "$work/editor.log"
exit 1
