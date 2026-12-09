"""Exercise failed saves through the editor's HTTP route."""

import json
import shutil
import threading
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer
from pathlib import Path

import pytest

from sw2robot.editor.webserver import _Handler


@pytest.mark.parametrize("restore_fails", [False, True])
def test_failed_frame_link_rebuild_restores_config(tmp_path, monkeypatch, restore_fails):
    from sw2robot.exporter import export

    fixture = Path(__file__).resolve().parents[1] / "examples" / "fingertip"
    pkg = tmp_path / "fingertip"
    shutil.copytree(fixture, pkg)
    graph = pkg / "graph.json"
    data = json.loads(graph.read_bytes())
    data["coordinate_systems"] = [{
        "name": "MountA",
        "document_from_frame": [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1],
    }]
    graph.write_text(json.dumps(data), encoding="utf-8")
    config = pkg / "fingertip.joints.yaml"
    original = b"coordinate_system_links: off\r\n"
    config.write_bytes(original)
    attempts = []

    def rebuild(*args, **kwargs):
        attempts.append(config.read_bytes())
        if len(attempts) == 1:
            raise RuntimeError("injected rebuild failure")
        if restore_fails:
            raise RuntimeError("injected restore failure")

    class Handler(_Handler):
        pkg_dir = str(pkg)
        urdf_rel = "urdf/fingertip.urdf"

    monkeypatch.setattr(export, "build", rebuild)
    with ThreadingHTTPServer(("127.0.0.1", 0), Handler) as server:
        worker = threading.Thread(target=server.serve_forever, daemon=True)
        worker.start()
        try:
            request = urllib.request.Request(
                f"http://127.0.0.1:{server.server_port}/api/frame_links",
                data=b'{"names":["MountA"]}',
                headers={"Content-Type": "application/json"},
            )
            with pytest.raises(urllib.error.HTTPError) as failure:
                urllib.request.urlopen(request, timeout=10)
            with failure.value as response:
                assert response.code == 500
                error = json.load(response)["error"]
        finally:
            server.shutdown()
            worker.join()

    assert "injected rebuild failure" in error
    assert ("injected restore failure" in error) is restore_fails
    assert attempts == [b"coordinate_system_links:\n- MountA\n", original]
    assert config.read_bytes() == original
