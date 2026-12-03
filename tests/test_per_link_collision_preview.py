"""The editor's collision preview follows the per-link collision map (#10).

An export with a joint-config ``collision:`` map picks the mode link by link;
the preview must show the same geometry, so ``collision_preview_glbs`` takes the
same ``collision_links`` map and the editor's preview job reads it from
joints.yaml.  No SolidWorks, coacd or scikit-robot needed: the preview mesh
builder is stubbed to record the mode it was asked for.
"""
import os
import shutil

import pytest

from sw2robot.exporter import ros_export

_SAMPLE_MESH = os.path.join(os.path.dirname(__file__), "fixtures", "ros_examples",
                            "4_WHEELER", "meshes", "c_4_WHEELER_WHEEL_1.3dxml")


def _make_two_link_pkg(tmp_path, robot="rb"):
    """Two links 'a' and 'b' joined by a revolute joint, each with a collision
    mesh."""
    if not os.path.exists(_SAMPLE_MESH):
        pytest.skip("sample .3dxml mesh not present")
    (tmp_path / "meshes").mkdir()
    (tmp_path / "urdf").mkdir()
    shutil.copy(_SAMPLE_MESH, tmp_path / "meshes" / "part.3dxml")
    mesh = '<geometry><mesh filename="../meshes/part.3dxml"/></geometry>'
    urdf = (
        f'<?xml version="1.0"?>\n<robot name="{robot}">\n'
        f'  <link name="a"><visual>{mesh}</visual>'
        f'<collision>{mesh}</collision></link>\n'
        '  <joint name="a__b" type="revolute">\n'
        '    <origin xyz="0.1 0 0" rpy="0 0 0"/><axis xyz="0 0 1"/>\n'
        '    <limit lower="-1" upper="1" effort="1" velocity="1"/>\n'
        '    <parent link="a"/><child link="b"/>\n  </joint>\n'
        f'  <link name="b"><visual>{mesh}</visual>'
        f'<collision>{mesh}</collision></link>\n'
        '</robot>\n')
    (tmp_path / "urdf" / f"{robot}.urdf").write_text(urdf, encoding="utf-8")
    return str(tmp_path)


def _record_preview_modes(monkeypatch):
    """Stub the per-source preview builder; return the list of modes used."""
    import trimesh

    seen = []

    def fake(src, mode, quality, cache_dir):
        seen.append(mode)
        return [trimesh.creation.box(extents=(1, 1, 1))]

    monkeypatch.setattr(ros_export, "_collision_preview_meshes", fake)
    monkeypatch.setattr(ros_export, "is_coacd_available", lambda: True)
    return seen


def test_preview_uses_each_links_mode(tmp_path, monkeypatch):
    seen = _record_preview_modes(monkeypatch)
    pkg = _make_two_link_pkg(tmp_path)

    out = ros_export.collision_preview_glbs(
        pkg, "rb", mode="hull", collision_links={"b": "coacd"}, max_workers=1)

    assert set(out) == {"a", "b"}
    assert sorted(seen) == ["coacd", "hull"]


@pytest.mark.parametrize("copy_link", [True, False])
def test_preview_removes_stale_glbs_for_skipped_links(tmp_path, monkeypatch,
                                                      copy_link):
    seen = _record_preview_modes(monkeypatch)
    pkg = _make_two_link_pkg(tmp_path)

    stale = tmp_path / "meshes" / ".coacd_cache" / "preview" / "b.glb"
    stale.parent.mkdir(parents=True)
    stale.write_bytes(b"stale")
    if not copy_link:
        urdf = tmp_path / "urdf" / "rb.urdf"
        before, link_b = urdf.read_text(encoding="utf-8").split('<link name="b">')
        urdf.write_text(before + '<link name="b">' +
                        link_b.replace("part.3dxml", "missing.3dxml"),
                        encoding="utf-8")

    out = ros_export.collision_preview_glbs(
        pkg, "rb", mode="hull", collision_links={"b": "copy"} if copy_link else {},
        max_workers=1)

    assert set(out) == {"a"}
    assert seen == ["hull"]
    assert not stale.exists()


def test_preview_accepts_copy_default_with_a_generated_override(
        tmp_path, monkeypatch):
    seen = _record_preview_modes(monkeypatch)
    pkg = _make_two_link_pkg(tmp_path)

    out = ros_export.collision_preview_glbs(
        pkg, "rb", mode="copy", collision_links={"b": "hull"})

    assert set(out) == {"b"}
    assert seen == ["hull"]


def test_preview_rejects_copy_default_without_overrides(tmp_path):
    pkg = _make_two_link_pkg(tmp_path)
    with pytest.raises(ValueError, match="unsupported collision mode: 'copy'"):
        ros_export.collision_preview_glbs(pkg, "rb", mode="copy")


def test_preview_rejects_an_unknown_per_link_mode(tmp_path, monkeypatch):
    _record_preview_modes(monkeypatch)
    pkg = _make_two_link_pkg(tmp_path)

    with pytest.raises(ValueError, match="'b'"):
        ros_export.collision_preview_glbs(
            pkg, "rb", mode="hull", collision_links={"b": "bogus"})


def test_editor_preview_job_reads_the_joints_yaml_collision_map(
        tmp_path, monkeypatch):
    """In CAD mode the preview job resolves the joints.yaml collision block
    against the panel mode and hands the map to collision_preview_glbs."""
    from sw2robot.editor import webserver

    pkg = _make_two_link_pkg(tmp_path)
    (tmp_path / "graph.json").write_text("{}", encoding="utf-8")
    (tmp_path / "rb.joints.yaml").write_text(
        "collision:\n  default: copy\n  links:\n    b: hull\n", encoding="utf-8")

    got = {}

    def fake_preview(pkg_dir, robot_name, quality="balanced", progress=None,
                     urdf_path=None, should_cancel=None, on_start=None,
                     max_workers=None, mode="coacd", collision_links=None):
        got.update(mode=mode, collision_links=collision_links)
        return {}

    monkeypatch.setattr(ros_export, "collision_preview_glbs", fake_preview)

    assert webserver._prog_start("collision", ["build collision preview"])
    webserver._reset_coll_preview_job()
    webserver._run_coll_preview_job(pkg, "rb", "urdf/rb.urdf", "balanced",
                                    mode="coacd")

    assert got == {"mode": "copy", "collision_links": {"b": "hull"}}
    job = webserver._coll_preview_job
    result = webserver._prog_snapshot()["result"]
    assert job["error"] is None
    for state in (job, result):
        assert state["mode"] == "copy"
        assert state["collision_links"] == {"b": "hull"}
        assert state["warnings"] == [
            "collision.default 'copy' in the joint config overrides "
            "the editor collision setting 'coacd'"]


@pytest.mark.parametrize("panel, config, status", [
    ("copy", "  links:\n    b: hull\n", 200),
    ("coacd", "  default: copy\n  links:\n    b: hull\n", 200),
    ("copy", "  links:\n    missing: hull\n", 400),
    ("hull", "  links:\n    a: copy\n    b: copy\n", 400),
    ("copy", "", 400),
])
def test_preview_init_checks_resolved_link_modes(tmp_path, monkeypatch,
                                                panel, config, status):
    from sw2robot.editor import webserver

    pkg = _make_two_link_pkg(tmp_path)
    (tmp_path / "graph.json").write_text("{}", encoding="utf-8")
    (tmp_path / "rb.joints.yaml").write_text(
        "collision:\n" + config, encoding="utf-8")
    seen = _record_preview_modes(monkeypatch)

    class Handler(webserver._Handler):
        pkg_dir = pkg
        robot_name = "rb"
        urdf_rel = "urdf/rb.urdf"
        path = f"/api/collision/preview/init?mode={panel}"

        def __init__(self):
            pass

        def _send_json(self, body, code=200):
            return code, body

    class InlineThread:
        def __init__(self, target, args, kwargs, daemon):
            self.target = target
            self.args = args
            self.kwargs = kwargs

        def start(self):
            self.target(*self.args, **self.kwargs)

    monkeypatch.setattr(webserver, "threading", type("Threads", (), {
        "Thread": InlineThread,
    }))
    code, body = Handler().do_GET()
    assert code == status, body
    if status == 200:
        assert body["mode"] == "copy"
        assert body["collision_links"] == {"b": "hull"}
        assert bool(body["warnings"]) == (panel == "coacd")
        assert seen == ["hull"]
    else:
        assert "no links have previewable collision meshes" in body["error"]
        assert seen == []
