import json
import shutil
import threading
import urllib.request
from pathlib import Path
from urllib.parse import urlencode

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

    description = group / "fingertip_description"
    (description / "urdf").mkdir(parents=True)
    (description / "urdf" / "fingertip.urdf.xacro").touch()
    direct_description = root / "description"
    shutil.copytree(description, direct_description)
    (group / "shared.xacro").touch()
    beyond_limit = group / "extra" / "level"
    beyond_limit.mkdir(parents=True)
    shutil.copyfile(group / "fingertip" / "urdf" / "fingertip.urdf",
                    beyond_limit / "fingertip.urdf")

    monkeypatch.setattr(webserver._Handler, "root_dir", str(root))
    server, _ = webserver._bind_free_port(webserver._Handler, 0)
    thread = threading.Thread(target=server.serve_forever, kwargs={"poll_interval": 0.01})
    thread.start()
    base = f"http://127.0.0.1:{server.server_address[1]}"
    try:
        with urllib.request.urlopen(base + "/api/list", timeout=5) as response:
            assert json.load(response) == expected
        unavailable = {"name": description.name, "path": str(description), "reason": "xacro_only"}
        with urllib.request.urlopen(base + "/api/list?include_unavailable=1", timeout=5) as response:
            assert json.load(response) == [
                {"name": direct_description.name, "path": str(direct_description),
                 "reason": "xacro_only"},
                {"name": group.name, "path": str(group), "reason": "xacro_only"},
                expected[0], unavailable, expected[1],
            ]
        with urllib.request.urlopen(base + "/api/fs?" + urlencode({"path": group}),
                                    timeout=5) as response:
            assert {**unavailable, "package": False} in json.load(response)["dirs"]
    finally:
        server.shutdown()
        thread.join()
        server.server_close()
