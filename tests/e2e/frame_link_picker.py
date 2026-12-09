"""Build temporary fingertip fixtures and run the frame-link browser/API tests.

From the repo root, install tests/e2e npm dependencies, set CHROME_PATH to a
Chromium browser, and run python tests/e2e/frame_link_picker.py [after.png].
"""

import json
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import yaml

SCRIPTS = Path(__file__).resolve().parent
EDITOR_URL_PREFIX = b"[sw2robot.web] open "


def prepare(pkg, required):
    shutil.copytree("examples/fingertip", pkg)
    path = pkg / "graph.json"
    graph = json.loads(path.read_text(encoding="utf-8"))
    graph["coordinate_systems"] = [
        {"name": name, "document_from_frame": [
            1, 0, 0, x, 0, 1, 0, 0.01, 0, 0, 1, 0.02, 0, 0, 0, 1]}
        for name, x in zip(("MountA", "MountB", "MountC"), (-0.02, 0, 0.02))
    ]
    path.write_text(json.dumps(graph), encoding="utf-8")
    config = pkg / "fingertip.joints.yaml"
    settings = yaml.safe_load(config.read_text(encoding="utf-8"))
    settings["coordinate_system_links"] = ["MountC"] if required else "off"
    if required:
        settings["gazebo_sensors"] = [{"name": "imu", "type": "imu", "link": "MountC"}]
    config.write_text(yaml.safe_dump(settings), encoding="utf-8")
    subprocess.run([sys.executable, "-m", "sw2robot.exporter.build",
                    str(pkg), "--config", str(config)], check=True)
    return config


def wait_for_editor(server, log_path):
    deadline = time.monotonic() + 60
    while server.poll() is None and time.monotonic() < deadline:
        for line in log_path.read_bytes().splitlines(keepends=True):
            if line.endswith(b"\n") and line.startswith(EDITOR_URL_PREFIX):
                return line.removeprefix(EDITOR_URL_PREFIX).strip().decode("ascii")
        time.sleep(0.25)
    raise RuntimeError("frame-link test editor did not start")


def run(required, screenshot):
    with tempfile.TemporaryDirectory(prefix="frame-link-picker-") as temp:
        pkg = Path(temp) / "fingertip"
        config = prepare(pkg, required)
        log_path = Path(temp) / "editor.log"
        with log_path.open("wb") as log:
            server = subprocess.Popen([
                sys.executable, "-u", "-m", "sw2robot.editor.webserver", str(pkg),
                "--no-browser",
            ], stdout=log, stderr=subprocess.STDOUT)
        try:
            url = wait_for_editor(server, log_path)
            print(f"Frame-link test editor listening at {url}", flush=True)
            if not required:
                subprocess.run(["node", str(SCRIPTS / "verify_frame_link_picker.mjs"),
                                url, *screenshot], check=True)
            subprocess.run(["node", str(SCRIPTS / "verify_frame_link_picker_api.mjs"),
                            url, *(["--required"] if required else [])], check=True)
            saved = yaml.safe_load(config.read_text(encoding="utf-8"))
            assert saved["coordinate_system_links"] == (["MountC"] if required else [])
        except Exception:
            print(log_path.read_text(encoding="utf-8", errors="replace"), file=sys.stderr)
            raise
        finally:
            server.terminate()
            try:
                server.wait(timeout=10)
            except subprocess.TimeoutExpired:
                server.kill()
                server.wait()


if __name__ == "__main__":
    run(False, sys.argv[1:2])
    run(True, [])
