"""Per-link collision modes (#10).

A ``collision:`` block in the joint config picks the collision mode link by
link, falling back to its own ``default:`` and then to the global ``collision``
argument::

    collision:
      default: hull
      links:
        base_link: copy
        front_left_link: box

No SolidWorks and no coacd are needed: the 4_WHEELER example fixture (built the
way tests/test_ros_examples_repro.py builds it) and a sample mesh from that same fixture are enough.  box/sphere need scikit-robot's
per-mesh primitive API, an optional dependency, so those tests skip without it.
"""
import os
import shutil
import xml.etree.ElementTree as ET

import pytest

from sw2robot.exporter import ros_export
from sw2robot.exporter.export import build
from sw2robot.exporter.ros_export import (
    COLLISION_MODES,
    build_ros_description,
    skrobot_primitive_available,
)

FIXTURES = os.path.join(os.path.dirname(__file__), "fixtures", "ros_examples")
_SAMPLE_MESH = os.path.join(FIXTURES, "4_WHEELER", "meshes",
                            "c_4_WHEELER_WHEEL_1.3dxml")

_needs_skrobot = pytest.mark.skipif(
    not skrobot_primitive_available(),
    reason="scikit-robot per-mesh primitive API not installed")

_WHEELS = ("front_left_link", "front_right_link",
           "back_left_link", "back_right_link")


# ------------------------------------------------------------------ helpers
def _package(tmp_path, name="4_WHEELER"):
    """A writable copy of one ROS example (graph.json + meshes)."""
    pkg = tmp_path / name
    shutil.copytree(os.path.join(FIXTURES, name), pkg)
    return pkg


def _build_wheeler(tmp_path, collision_block, collision="copy"):
    """Build the 4_WHEELER example as a ROS package with the SW2URDF compat
    config plus ``collision_block`` (YAML text, or None for no block); return
    the parsed description URDF root."""
    pkg = _package(tmp_path)
    cfg = pkg / "compat.yaml"
    text = "sw2urdf_config: sw2urdf_compat\n"
    if collision_block:
        text += collision_block
    cfg.write_text(text, encoding="utf-8")
    build(str(pkg), config_path=str(cfg), ros_pkg=True, collision=collision)
    (urdf,) = list(tmp_path.glob("*_description/urdf/*.urdf"))
    return ET.parse(urdf).getroot()


def _link(root, name):
    link = root.find(f"link[@name='{name}']")
    assert link is not None, f"no link {name!r} in the URDF"
    return link


def _collision_meshes(link):
    return [m.get("filename") for c in link.findall("collision")
            for m in c.iter("mesh")]


def _collision_shapes(link):
    """Tags of the collision geometries of a link (mesh/box/sphere/...)."""
    return [next(iter(c.find("geometry"))).tag
            for c in link.findall("collision")]


def _assert_hull(link):
    meshes = _collision_meshes(link)
    assert len(meshes) == 1, (link.get("name"), meshes)
    assert meshes[0].endswith("_collision_hull.stl"), (link.get("name"), meshes)


def _make_pkg(tmp_path, robot="fing", links=("base_link",)):
    """A built package whose links all reference the one sample mesh (visual
    and collision), so several links share one collision source."""
    if not os.path.exists(_SAMPLE_MESH):
        pytest.skip("sample .3dxml mesh not present")
    tmp_path.mkdir(parents=True, exist_ok=True)
    (tmp_path / "meshes").mkdir()
    (tmp_path / "urdf").mkdir()
    shutil.copy(_SAMPLE_MESH, tmp_path / "meshes" / "part.3dxml")
    body = ""
    for name in links:
        body += (
            f'  <link name="{name}">\n'
            '    <visual><geometry>'
            '<mesh filename="../meshes/part.3dxml"/></geometry></visual>\n'
            '    <collision><geometry>'
            '<mesh filename="../meshes/part.3dxml"/></geometry></collision>\n'
            '  </link>\n')
    for parent, child in zip(links, links[1:]):
        body += (f'  <joint name="{child}_joint" type="fixed">'
                 f'<parent link="{parent}"/><child link="{child}"/></joint>\n')
    urdf = f'<?xml version="1.0"?>\n<robot name="{robot}">\n{body}</robot>\n'
    (tmp_path / "urdf" / f"{robot}.urdf").write_text(urdf, encoding="utf-8")
    return str(tmp_path)


# ------------------------------------------------- 1. mixed map, link by link
@_needs_skrobot
def test_mixed_map_is_applied_link_by_link(tmp_path):
    root = _build_wheeler(tmp_path, (
        "collision:\n"
        "  default: hull\n"
        "  links:\n"
        "    base_link: copy\n"
        "    front_left_link: box\n"
        "    front_right_link: sphere\n"))

    # base_link: the plain copied mesh, no decomposition
    base = _collision_meshes(_link(root, "base_link"))
    assert len(base) == 1 and base[0].endswith(".stl"), base
    assert "_collision_" not in base[0], base

    # front wheels: fitted primitives, no collision mesh file
    fl = _link(root, "front_left_link")
    assert _collision_shapes(fl) == ["box"]
    assert fl.find("collision/geometry/box").get("size")
    fr = _link(root, "front_right_link")
    assert _collision_shapes(fr) == ["sphere"]
    assert fr.find("collision/geometry/sphere").get("radius")

    # back wheels: the block's default (hull)
    for name in ("back_left_link", "back_right_link"):
        _assert_hull(_link(root, name))

    # visual meshes are unchanged
    for name in ("base_link", *_WHEELS):
        vis = [m.get("filename") for v in _link(root, name).findall("visual")
               for m in v.iter("mesh")]
        assert vis and all(v.endswith(".dae") for v in vis), (name, vis)


# ------------------------------------------- 2. fallback to the global mode
@_needs_skrobot
def test_links_without_an_entry_fall_back_to_the_global_mode(tmp_path):
    root = _build_wheeler(tmp_path, (
        "collision:\n"
        "  links:\n"
        "    base_link: hull\n"), collision="box")

    _assert_hull(_link(root, "base_link"))
    for name in _WHEELS:
        assert _collision_shapes(_link(root, name)) == ["box"], name


# ------------------------------------ 3. no block keeps today's output
def test_no_collision_block_keeps_the_global_mode(tmp_path):
    root = _build_wheeler(tmp_path, None, collision="hull")
    for name in ("base_link", *_WHEELS):
        _assert_hull(_link(root, name))


# --------------------------------------------------------------- 4. validation
def test_unknown_mode_in_the_map_names_the_link_and_the_allowed_modes(tmp_path):
    with pytest.raises(ValueError) as exc:
        _build_wheeler(tmp_path, (
            "collision:\n"
            "  links:\n"
            "    base_link: blob\n"))
    msg = str(exc.value)
    assert "base_link" in msg and "blob" in msg, msg
    for mode in COLLISION_MODES:
        assert mode in msg, (mode, msg)


def test_map_entry_for_a_missing_link_is_reported(tmp_path, capsys):
    capsys.readouterr()
    root = _build_wheeler(tmp_path, (
        "collision:\n"
        "  links:\n"
        "    no_such_link: hull\n"))
    log = capsys.readouterr().out
    # the build still succeeds (global 'copy' everywhere) ...
    assert _collision_meshes(_link(root, "base_link"))
    # ... but the stray entry is not silently dropped
    assert "collision map: unknown or merged link 'no_such_link'" in log


def test_config_default_warns_when_overriding_an_explicit_mode(tmp_path, capsys):
    root = _build_wheeler(tmp_path, "collision:\n  default: hull\n",
                          collision="box")
    _assert_hull(_link(root, "base_link"))
    assert ("collision.default 'hull' in the joint config overrides "
            "--collision 'box'") in capsys.readouterr().out


@pytest.mark.parametrize("field", ["default", "links"])
def test_null_collision_field_uses_fallback(field):
    assert ros_export.resolve_collision_modes("hull", {field: None}) == ("hull", {})


def test_collision_config_rejects_an_unknown_key():
    with pytest.raises(ValueError, match="unknown collision config key: 'linkz'"):
        ros_export.resolve_collision_modes("copy", {"linkz": {}})


def test_coacd_entry_without_coacd_raises_the_global_error(tmp_path,
                                                          monkeypatch):
    monkeypatch.setattr(ros_export, "is_coacd_available", lambda: False)
    with pytest.raises(ValueError,
                       match="needs the optional 'coacd' package"):
        _build_wheeler(tmp_path, (
            "collision:\n"
            "  links:\n"
            "    base_link: coacd\n"))


# ----------------------------- 5. build_ros_description: shared source mesh
def test_shared_source_in_two_modes_produces_both_outputs(tmp_path):
    """Two links share one source mesh; one keeps the global 'copy', the other
    asks for 'hull'.  The per-source caches must key on the link's own mode,
    so both the plain copy and the hull are emitted."""
    pkg_dir = _make_pkg(tmp_path, robot="fing",
                        links=("base_link", "tip_link"))
    files = dict(build_ros_description(
        pkg_dir, "fing", collision="copy",
        collision_links={"tip_link": "hull"}))

    root = ET.fromstring(
        files["fing_description/urdf/fing_description.urdf"].decode())
    base = _collision_meshes(_link(root, "base_link"))
    tip = _collision_meshes(_link(root, "tip_link"))
    assert len(base) == 1 and base[0].endswith(".stl"), base
    assert "_collision_" not in base[0], base
    assert len(tip) == 1 and tip[0].endswith("_collision_hull.stl"), tip
    assert base[0].replace("package://", "") in files
    assert any(a.endswith("_collision_hull.stl") for a in files), sorted(files)


# ------------------------------- 6. Isaac and MuJoCo honour the same map
def test_isaac_package_honours_the_map(tmp_path):
    from sw2robot.exporter.ros_export import write_isaac_package

    pkg_dir = _make_pkg(tmp_path / "src", robot="rig",
                        links=("base_link", "tip_link"))
    out = write_isaac_package(pkg_dir, "rig", str(tmp_path / "out"),
                              collision="copy",
                              collision_links={"tip_link": "hull"})
    (urdf,) = [os.path.join(out, "urdf", f)
               for f in os.listdir(os.path.join(out, "urdf"))]
    root = ET.parse(urdf).getroot()
    assert not any("_collision_" in m
                   for m in _collision_meshes(_link(root, "base_link")))
    tip = _collision_meshes(_link(root, "tip_link"))
    assert len(tip) == 1 and tip[0].endswith("_collision_hull.stl"), tip


def test_editor_export_collects_collision_warnings(tmp_path):
    from sw2robot.editor import webserver

    pkg = _make_pkg(tmp_path, robot="rig")
    warnings = []
    _, data = webserver._export_target(
        pkg, "rig", {}, {"collision": "box"},
        collision_cfg={"default": "hull", "links": {"missing": "copy"}},
        warnings=warnings)

    assert data.startswith(b"PK")
    assert warnings == [
        "collision.default 'hull' in the joint config overrides "
        "the editor collision setting 'box'",
        "collision map: unknown or merged link 'missing'",
    ]


def test_mjcf_package_honours_the_map(tmp_path):
    from sw2robot.exporter.mjcf_export import write_mjcf_package

    pkg_dir = _make_pkg(tmp_path / "src", robot="rig",
                        links=("base_link", "tip_link"))
    out = write_mjcf_package(pkg_dir, "rig", str(tmp_path / "out"),
                             collision="copy", merge_fixed=False,
                             collision_links={"tip_link": "hull"})
    root = ET.parse(os.path.join(out, "mjcf", "rig.xml")).getroot()
    mesh_files = [m.get("file") for m in root.iter("mesh")]
    # MJCF asset names get an index suffix (part_collision_hull_1.stl)
    assert any(f and "_collision_hull" in f for f in mesh_files), mesh_files
