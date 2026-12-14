#!/bin/sh
set -eu
work=$(mktemp -d)
trap 'if [ -n "${server:-}" ]; then kill "$server" 2>/dev/null || true; wait "$server" 2>/dev/null || true; fi; rm -rf "$work"' EXIT
port=${E2E_PORT:-8120}
url="http://localhost:$port"
if [ ! -e tests/e2e/node_modules ] && [ -d /opt/sw2robot-e2e/node_modules ]; then
    ln -s /opt/sw2robot-e2e/node_modules tests/e2e/node_modules
fi
python tests/e2e/stale_child_fixture.py "$work"
export AMENT_PREFIX_PATH="$work/install"
python -m sw2robot.exporter.build "$work/jefy" --config "$work/jefy/jefy.joints.yaml"
python -u -m sw2robot.editor.webserver "$work/jefy" --port "$port" --no-browser > "$work/editor.log" 2>&1 &
server=$!
for attempt in $(seq 1 60); do
    kill -0 "$server" 2>/dev/null || break
    if grep -Fq "[sw2robot.web] open " "$work/editor.log" &&
        curl -fsS --max-time 2 "$url/api/info" >/dev/null 2>&1; then
        node tests/e2e/verify_stale_child.mjs "$url" "$@" || { cat "$work/editor.log"; exit 1; }
        exit 0
    fi
    sleep 1
done
cat "$work/editor.log"
exit 1
