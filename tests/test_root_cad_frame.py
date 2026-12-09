"""CAD root selection uses the same export as editing joints.yaml."""

import json
import shutil
import threading
from pathlib import Path
from urllib.parse import urlencode

import yaml
from test_up_axis_webserver import _free_port, _get, _get_json, _post, _xlate

from sw2robot.editor import webserver
from sw2robot.exporter.export import build


def test_root_cad_frame_picker(tmp_path, monkeypatch):
    pkg = tmp_path / "fingertip"
    shutil.copytree(Path(__file__).resolve().parents[1] / "examples/fingertip", pkg)
    graph_path = pkg / "graph.json"
    graph = json.loads(graph_path.read_text(encoding="utf-8"))
    part = graph["components"][0]
    graph["part_coordinate_systems"] = {part["part_path"]: [
        {"name": "InspectionMount", "document_from_frame": _xlate(0.02, 0.01, 0.02)},
    ]}
    graph_path.write_text(json.dumps(graph), encoding="utf-8")
    ref = f"InspectionMount <{part['name']}>"
    config = pkg / "fingertip.joints.yaml"
    original = config.read_text(encoding="utf-8")
    build(str(pkg), config_path=str(config), check_geometry=False)
    httpd, port = webserver._bind_free_port(webserver._Handler, _free_port())
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{port}"
    open_path = "/api/open?" + urlencode({"path": str(pkg)})
    try:
        urdf_path = _get_json(base, open_path)["urdf"]
        default = _get(base, urdf_path)
        assert _get_json(base, "/api/root_cad_frame") == {
            "world_link": None, "world_link_name": None,
            "groups": [{"instance": part["name"],
                        "frames": [{"name": "InspectionMount", "ref": ref}]}],
        }
        assert _post(base, "/api/root_cad_frame", {"world_link": "missing"})[0] == 400
        assert _post(base, "/api/root_cad_frame", {"world_link": 1})[0] == 400
        assert _post(base, "/api/root_cad_frame", {"world_link_name": "orphan"})[0] == 400
        assert config.read_text(encoding="utf-8") == original
        assert _post(base, "/api/root_cad_frame", {
            "world_link": ref, "world_link_name": "inspection_root",
        })[0] == 200
        chosen = _get(base, urdf_path)
        assert chosen != default
        assert yaml.safe_load(config.read_text(encoding="utf-8"))["world_link"] == ref
        _get_json(base, open_path)
        current = _get_json(base, "/api/root_cad_frame")
        assert current["world_link"] == ref
        assert current["world_link_name"] == "inspection_root"
        config.write_text(original + yaml.safe_dump({
            "world_link": ref, "world_link_name": "inspection_root",
        }), encoding="utf-8")
        build(str(pkg), config_path=str(config), check_geometry=False)
        assert _get(base, urdf_path) == chosen
        assert _post(base, "/api/root_cad_frame", {"world_link_name": " "})[0] == 400
        assert _get(base, urdf_path) == chosen
        assert _post(base, "/api/root_cad_frame", {"world_link_name": None})[0] == 200
        assert _get_json(base, "/api/root_cad_frame")["world_link"] == ref
        assert "world_link_name" not in yaml.safe_load(config.read_text(encoding="utf-8"))
        assert _post(base, "/api/root_cad_frame", {"world_link": None})[0] == 200
        assert _get(base, urdf_path) == default
        assert _get_json(base, "/api/root_cad_frame")["world_link"] is None
        assert config.read_text(encoding="utf-8") == original

        # Simulate a failure after the build has already written the new URDF.
        from sw2robot.exporter import export

        def fail_after_write(*args, **kwargs):
            result = build(*args, **kwargs)
            if yaml.safe_load(config.read_text(encoding="utf-8")).get("world_link"):
                raise OSError("simulated late write failure")
            return result

        monkeypatch.setattr(export, "build", fail_after_write)
        assert _post(base, "/api/root_cad_frame", {"world_link": ref})[0] == 500
        assert config.read_text(encoding="utf-8") == original
        assert _get(base, urdf_path) == default
    finally:
        httpd.shutdown()
        httpd.server_close()
