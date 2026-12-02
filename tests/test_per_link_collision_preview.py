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

_SAMPLE_MESH = os.path.join("examples", "fingertip", "meshes",
                            "fingertip_back_1.3dxml")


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


def test_preview_skips_links_whose_mode_is_copy(tmp_path, monkeypatch):
    """A 'copy' link keeps its original mesh as collision, so there is no
    generated geometry to preview for it."""
    seen = _record_preview_modes(monkeypatch)
    pkg = _make_two_link_pkg(tmp_path)

    out = ros_export.collision_preview_glbs(
        pkg, "rb", mode="hull", collision_links={"b": "copy"}, max_workers=1)

    assert set(out) == {"a"}
    assert seen == ["hull"]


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
        "collision:\n  links:\n    b: hull\n", encoding="utf-8")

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

    assert got == {"mode": "coacd", "collision_links": {"b": "hull"}}
    assert webserver._coll_preview_job["error"] is None
