import json
import shutil
import threading
import urllib.request
from pathlib import Path

from sw2robot.editor import webserver
from sw2robot.exporter.export import build

EXAMPLES = Path(__file__).resolve().parents[1] / "examples"


def test_open_dialog_lists_official_packages_two_levels_down(tmp_path, monkeypatch):
    root = tmp_path / "src"
    group = root / "group"
    expected = []
    for name in ("fingertip", "quadruped"):
        package = group / name
        shutil.copytree(EXAMPLES / name, package)
        build(str(package))
        expected.append({"name": name, "path": str(package)})

    monkeypatch.setattr(webserver._Handler, "root_dir", str(root))
    server, _ = webserver._bind_free_port(webserver._Handler, 0)
    thread = threading.Thread(target=server.serve_forever, kwargs={"poll_interval": 0.01})
    thread.start()
    port = server.server_address[1]
    try:
        with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/list", timeout=5) as response:
            assert json.load(response) == expected
    finally:
        server.shutdown()
        thread.join()
        server.server_close()
