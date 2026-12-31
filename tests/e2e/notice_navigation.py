"""Build both notices from the bundled fingertip without editing the example."""
import json
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from urllib.request import urlopen

from sw2robot.exporter.export import build

with tempfile.TemporaryDirectory() as tmp:
    pkg = Path(tmp) / "fingertip"
    shutil.copytree("examples/fingertip", pkg)
    path = pkg / "graph.json"
    graph = json.loads(path.read_text(encoding="utf-8"))
    graph["hidden"] = ["screwlock_male_hard_jointbase_v4-1"]
    path.write_text(json.dumps(graph), encoding="utf-8")
    # The bundled tree is rooted at the part we just hid. Infer a fresh
    # tree for this copy so both the build and editor reload use visible parts.
    (pkg / "fingertip.joints.yaml").unlink()
    build(str(pkg))
    base = "http://127.0.0.1:8105"
    with subprocess.Popen([sys.executable, "-m", "sw2robot.editor.webserver",
                           str(pkg), "--port", "8105", "--no-browser"]) as server:
        try:
            for _ in range(100):
                if server.poll() is not None:
                    raise RuntimeError("Editor stopped")
                try:
                    with urlopen(base + "/api/info", timeout=2) as response:
                        info = json.load(response)
                    break
                except OSError:
                    time.sleep(0.2)
            else:
                raise RuntimeError("Editor did not start")
            assert info["dropped_hidden_components"] and info["default_actuator_limits"], info
            subprocess.run(["node", "tests/e2e/verify_notice_navigation.mjs", base,
                            *sys.argv[1:]], check=True)
        finally:
            server.terminate()
