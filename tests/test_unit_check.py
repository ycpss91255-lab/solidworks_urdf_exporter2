"""Compare the exported inertial with the placed visual geometry."""
import json
import lzma
import math
import shutil
import xml.etree.ElementTree as ET
import zipfile
import zlib
from pathlib import Path

import pytest
import trimesh
import yaml

from sw2robot.exporter import inertia, report
from sw2robot.exporter.export import build

EXAMPLES = Path(__file__).resolve().parents[1] / "examples"


@pytest.mark.parametrize(("compression", "error"), [
    (zipfile.ZIP_DEFLATED, zlib.error), (zipfile.ZIP_LZMA, lzma.LZMAError),
])
def test_abnormal_damaged_collision_archive_still_builds(tmp_path, compression, error):
    pkg = tmp_path / "fingertip"
    shutil.copytree(EXAMPLES / pkg.name, pkg)
    path = pkg / "meshes/damaged.3dxml"
    with zipfile.ZipFile(path, "w", compression=compression) as archive:
        archive.writestr("Manifest.xml", b"<Manifest/>")
    # Keep the ZIP headers readable. Damage the first compressed byte after
    # the local file header and, for LZMA, its version and properties.
    data = bytearray(path.read_bytes())
    start = 30 + len("Manifest.xml")
    if compression == zipfile.ZIP_LZMA:
        start += 4 + int.from_bytes(data[start + 2:start + 4], "little")
    data[start] = 255
    path.write_bytes(data)
    with zipfile.ZipFile(path) as archive, pytest.raises(error):
        archive.read("Manifest.xml")
    config = pkg / "fingertip.joints.yaml"
    with config.open("a", encoding="utf-8", newline="\n") as stream:
        stream.write("\ncollision:\n  fingertip_back_1: {mode: file, file: meshes/damaged.3dxml}\n")
    urdf = build(str(pkg), config_path=str(config))
    link = ET.parse(urdf).find("link[@name='fingertip_back_1']")
    assert link.find("collision/geometry/mesh").get("filename") == "../meshes/damaged.3dxml"
    data = json.loads(Path(report.report_path(str(pkg), urdf)).read_text(encoding="utf-8"))
    row, = [r for r in data["unit_checks"] if r["link"] == link.get("name")]
    assert row["status"] == "checked"
    assert row["collision"]["status"] == "not_checked"
    assert "invalid collision mesh" in row["collision"]["reason"]


@pytest.fixture
def mesh_loads(monkeypatch):
    from sw2robot.exporter import ros_export

    loads = []
    load = ros_export._load_mesh_metres

    def counted(path):
        loads.append(Path(path).name)
        return load(path)

    monkeypatch.setattr(ros_export, "_load_mesh_metres", counted)
    return loads


def test_shared_mesh_loaded_once_per_check(tmp_path, mesh_loads):
    root = _robot(tmp_path)
    link = root.find("link")
    link.append(ET.fromstring("""
        <collision><geometry><mesh filename="../part.stl" scale="2 2 2"/></geometry></collision>
    """))
    row, _ = _check(root, tmp_path)
    assert row["collision"]["ratio"] == pytest.approx(2)
    assert mesh_loads == ["part.stl"]
    # Replacing the mesh between checks must invalidate the old dimensions.
    trimesh.creation.box(extents=(3, 3, 3)).export(tmp_path / "part.stl")
    fresh, _ = _check(root, tmp_path)
    assert fresh["h_m"] == pytest.approx(3 * row["h_m"])
    assert mesh_loads == ["part.stl", "part.stl"]


def test_build_reuses_validated_meshes(tmp_path, mesh_loads):
    pkg = tmp_path / "hook_robot"
    shutil.copytree(EXAMPLES / pkg.name, pkg)
    urdf = build(str(pkg), config_path=str(pkg / "hook_robot.joints.yaml"))
    data = json.loads(Path(report.report_path(str(pkg), urdf)).read_text(encoding="utf-8"))
    assert sum(row["status"] == "checked" for row in data["unit_checks"]) == 4
    assert mesh_loads == []


def test_conversion_reuses_unplaced_vertices(tmp_path, mesh_loads):
    from sw2robot.exporter import ros_export, unit_check

    root = _robot(tmp_path)
    with unit_check.collect_vertices() as vertices:
        converted = ros_export._MeshCache(str(tmp_path)).copy(str(tmp_path / "part.stl"))
        converted.apply_scale(1000)
        row, = unit_check.check_units(root, str(tmp_path), vertices)
    assert row["h_m"] == pytest.approx(math.sqrt(3) / 2)
    assert mesh_loads == ["part.stl"]


def test_validation_fallback_does_not_hide_damaged_source(tmp_path):
    from sw2robot.exporter import unit_check, validate

    root = _robot(tmp_path)
    path = tmp_path / "part.stl"
    path.write_bytes(b"broken")
    trimesh.creation.box().export(tmp_path / "part.glb")
    with unit_check.collect_vertices() as vertices:
        assert validate._load_glb_verts(str(path)) is not None
        row, = unit_check.check_units(root, str(tmp_path), vertices)
    assert row["status"] == "not_checked"
    assert "invalid visual mesh" in row["reason"]


def test_positive_double_mm_conversion_315(tmp_path, monkeypatch, capsys):
    # Reintroduce the extra mm conversion for a mesh already tagged as mm.
    pkg = tmp_path / "fingertip"
    shutil.copytree(EXAMPLES / pkg.name, pkg)
    path = str(pkg / "meshes" / "fingertip_back_1.3dxml")
    assert inertia.declared_units(path) == "mm"
    correct = inertia.link_inertial(path, [0]*3, [0]*3)
    monkeypatch.setattr(inertia, "declared_units", lambda _: None)
    urdf = build(str(pkg), check_geometry=False)
    link = next(el for el in ET.parse(urdf).findall("link")
                if any("fingertip_back" in m.get("filename")
                       for m in el.findall("visual/geometry/mesh")))
    mass = float(link.find("inertial/mass").get("value"))
    assert mass / correct["mass"] == pytest.approx(1e-9, rel=1e-5, abs=0)
    name = link.get("name")
    log = capsys.readouterr().out
    assert f"WARN: {name}: unit check" in log
    notes = report.read_report(str(pkg), urdf)
    warning, = [n for n in notes if n["kind"] == "physics" and n["subject"] == name
                and "unit check" in n["message"]]
    assert warning["message"] in log
    assert warning["unit_check"]["likely_mesh_factor"] == 1000
    data = json.loads(Path(report.report_path(str(pkg), urdf)).read_text(encoding="utf-8"))
    row, = [r for r in data["unit_checks"] if r["link"] == name]
    assert row["status"] == "warning"
    assert row["ratio"] < 0.001


def _robot(tmp_path, scale="1 1 1", mass=1, size=(1, 1, 1)):
    trimesh.creation.box(extents=size).export(tmp_path / "part.stl")
    x, y, z = size
    return ET.fromstring(f"""
    <robot name="fixture"><link name="軸">
      <visual><geometry><mesh filename="../part.stl" scale="{scale}"/></geometry></visual>
      <inertial><mass value="{mass}"/>
        <inertia ixx="{mass*(y*y+z*z)/12}" iyy="{mass*(x*x+z*z)/12}"
                 izz="{mass*(x*x+y*y)/12}" ixy="0" ixz="0" iyz="0"/>
      </inertial>
    </link></robot>""")


def _check(root, tmp_path):
    from sw2robot.exporter.unit_check import check_units

    with report.collecting() as notes:
        row, = check_units(root, str(tmp_path))
    json.dumps(row, allow_nan=False)
    return row, notes


@pytest.mark.parametrize("scale", [1000, 0.001])
def test_positive_mesh_factor(tmp_path, scale, capsys):
    row, notes = _check(_robot(tmp_path, f"{scale} {scale} {scale}"), tmp_path)
    assert row["status"] == "warning"
    assert row["k_m"] == pytest.approx(0.5)
    assert row["h_m"] == pytest.approx(math.sqrt(3)*scale/2)
    assert row["likely_mesh_factor"] == scale
    note, = notes
    assert note.subject == "軸"
    assert note.message in capsys.readouterr().out
    for value in ("軸", "k=0.5 m", f"h={row['h_m']:.6g} m", f"{scale:g}x"):
        assert value in note.message


@pytest.mark.parametrize("size", [(1, 1, 0.0001), (10, 0.001, 0.001), (0.002, 0.002, 0.005)])
@pytest.mark.parametrize("mass", [1, 1e-9, 1e6])
def test_negative_thin_long_small_mass_override(tmp_path, size, mass):
    row, notes = _check(_robot(tmp_path, mass=mass, size=size), tmp_path)
    assert row["status"] == "checked" and not notes
    assert row["ratio"] == pytest.approx(1/math.sqrt(3), rel=1e-6)


@pytest.mark.parametrize("reverse", [True, False])
def test_negative_visual_union(tmp_path, reverse):
    root = _robot(tmp_path, "-2 1 1")
    link = root.find("link")
    other = ET.fromstring(f"""<visual><origin xyz="4 0 0" rpy="0 0 {math.pi/2}"/>
        <geometry><mesh filename="../part.stl" scale="4 2 1"/></geometry></visual>""")
    link.insert(0 if reverse else 1, other)
    row, notes = _check(root, tmp_path)
    assert not notes
    assert row["h_m"] == pytest.approx(math.hypot(6, 4, 1)/2)


@pytest.mark.parametrize(("ratio", "warning"), [
    (0.009999, True), (0.010001, False), (9.999, False), (10.001, True),
])
def test_unit_warning_limits(tmp_path, ratio, warning):
    scale = 1 / (math.sqrt(3) * ratio)
    row, notes = _check(_robot(tmp_path, f"{scale} {scale} {scale}"), tmp_path)
    assert row["ratio"] == pytest.approx(ratio)
    assert bool(notes) == warning


@pytest.mark.parametrize("pkg_name", sorted(p.name for p in EXAMPLES.iterdir()
                                            if (p / "graph.json").is_file()))
def test_negative_examples(tmp_path, pkg_name):
    pkg = tmp_path / pkg_name
    shutil.copytree(EXAMPLES / pkg_name, pkg)
    urdf = build(str(pkg), check_geometry=False)
    rows = json.loads(Path(report.report_path(str(pkg), urdf)).read_text(
        encoding="utf-8"))["unit_checks"]
    links = ET.parse(urdf).findall("link")
    assert [r["link"] for r in rows] == [link.get("name") for link in links]
    for row, link in zip(rows, links):
        if link.find("visual/geometry/mesh") is None or link.find("inertial") is None:
            assert row["status"] == "not_checked"
        else:
            assert row["status"] == "checked" and row["ratio"] > 0


@pytest.mark.parametrize("bad", ["mass", "inertia", "mesh", "missing", "corrupt", "ixy",
                                 "bad_origin", "partial",
                                 "0 1 1", "nan 1 1", "1e308 1e308 1e308", "inf", "nan"])
def test_abnormal_not_checked(tmp_path, bad):
    root = _robot(tmp_path)
    link = root.find("link")
    if bad in ("mass", "inertia"):
        inertial = link.find("inertial")
        inertial.remove(inertial.find(bad))
    elif bad == "mesh":
        link.remove(link.find("visual"))
    elif bad == "missing":
        (tmp_path / "part.stl").unlink()
    elif bad == "corrupt":
        (tmp_path / "part.stl").write_bytes(b"truncated")
    elif bad == "inf":
        link.find("inertial/mass").set("value", bad)
    elif bad == "nan":
        link.find("inertial/inertia").set("iyy", bad)
    elif bad == "ixy":
        link.find("inertial/inertia").set("ixy", "nan")
    elif bad == "bad_origin":
        ET.SubElement(link.find("visual"), "origin", xyz="0 inf 1")
    elif bad == "partial":
        link.append(ET.fromstring('<visual><geometry><mesh filename="../lost.obj"/></geometry></visual>'))
    else:
        link.find("visual/geometry/mesh").set("scale", bad)
    row, notes = _check(root, tmp_path)
    assert row["status"] == "not_checked" and row["reason"]
    assert not notes


def test_abnormal_frame_listed_in_log_and_report(tmp_path, capsys):
    pkg = tmp_path / "robot"
    shutil.copytree(EXAMPLES.parent / "tests/fixtures/ros_examples/ORIGINAL_3_DOF_ARM", pkg)
    urdf = build(str(pkg), check_geometry=False)
    rows = json.loads(Path(report.report_path(str(pkg), urdf)).read_text(
        encoding="utf-8"))["unit_checks"]
    frame, = [r for r in rows if r["link"] == "Origin_joint1"]
    assert frame["status"] == "not_checked"
    skipped = [line for line in capsys.readouterr().out.splitlines() if "not checked" in line]
    assert len(skipped) == 1 and "4 inertial" in skipped[0]
    assert "Origin_joint1" not in skipped[0]


@pytest.mark.parametrize("factor", [1000, 0.001])
@pytest.mark.parametrize("inertial", [True, False])
def test_positive_collision_independent_of_inertial(tmp_path, capsys, factor, inertial):
    root = _robot(tmp_path)
    link = root.find("link")
    if not inertial:
        link.remove(link.find("inertial"))
    link.append(ET.fromstring(f"""<collision><geometry>
        <mesh filename="../part.stl" scale="{factor} {factor} {factor}"/>
        </geometry></collision>"""))
    row, notes = _check(root, tmp_path)
    assert row["status"] == ("checked" if inertial else "not_checked")
    note, = notes
    assert note.subject == "軸" and note.kind == "physics"
    assert "collision" in note.message and f"{factor:g}x" in note.message
    assert note.message in capsys.readouterr().out
    check = row["collision"]
    assert check["status"] == "warning"
    assert check["ratio"] == pytest.approx(factor)
    assert check["collision_h_m"] == pytest.approx(math.sqrt(3)*factor/2)
    assert check["h_m"] == pytest.approx(math.sqrt(3)/2)
    assert note.unit_check == check


def test_negative_collision_union(tmp_path):
    root = _robot(tmp_path)
    link = root.find("link")
    for x in (-0.25, 0.25):
        link.append(ET.fromstring(f"""<collision><origin xyz="{x} 0 0" rpy="0 0 {math.pi/2}"/>
            <geometry><mesh filename="../part.stl" scale="1 0.5 1"/></geometry></collision>"""))
    row, notes = _check(root, tmp_path)
    assert not notes and row["collision"]["status"] == "checked"
    assert row["collision"]["ratio"] == pytest.approx(1)


@pytest.mark.parametrize("geometry", ['<box size="1 1 1"/>', '<mesh filename="../lost.stl"/>',
                                      '<mesh filename="../part.stl" scale="0 1 1"/>'])
def test_abnormal_collision_keeps_visual_check(tmp_path, geometry):
    root = _robot(tmp_path)
    root.find("link").append(ET.fromstring(f"<collision><geometry>{geometry}</geometry></collision>"))
    row, notes = _check(root, tmp_path)
    assert not notes and row["status"] == "checked"
    assert row["collision"]["status"] == "not_checked"


def test_positive_collision_file_build(tmp_path, capsys):
    pkg = tmp_path / "fingertip"
    shutil.copytree(EXAMPLES / pkg.name, pkg)
    # Save the original millimetre coordinates in a format interpreted as metres.
    mesh = trimesh.load(str(pkg / "meshes/fingertip_back_1.3dxml"), force="mesh")
    mesh.export(pkg / "meshes/wrong.stl")
    config = pkg / "fingertip.joints.yaml"
    with config.open("a", encoding="utf-8", newline="\n") as stream:
        stream.write("\ncollision:\n  fingertip_back_1: {mode: file, file: meshes/wrong.stl}\n")
    urdf = build(str(pkg), config_path=str(config), check_geometry=False)
    link = ET.parse(urdf).find("link[@name='fingertip_back_1']")
    assert link.find("collision/geometry/mesh").get("filename") == "../meshes/wrong.stl"
    data = json.loads(Path(report.report_path(str(pkg), urdf)).read_text(encoding="utf-8"))
    row, = [r for r in data["unit_checks"] if r["link"] == link.get("name")]
    assert row["status"] == "checked"
    assert row["collision"]["ratio"] == pytest.approx(1000)
    warning, = [n for n in data["notes"] if "unit_check" in n]
    assert warning["unit_check"] == row["collision"]
    assert warning["message"] in capsys.readouterr().out


@pytest.mark.parametrize(("scale", "mass_scale"), [(25.4, 1), (1000, 1e9)])
def test_negative_documented_blind_spots(tmp_path, scale, mass_scale):
    root = _robot(tmp_path, f"{scale} {scale} {scale}", mass=mass_scale)
    if mass_scale != 1:
        tensor = root.find("link/inertial/inertia")
        for key in ("ixx", "iyy", "izz"):
            tensor.set(key, str(float(tensor.get(key))*scale**2))
    row, notes = _check(root, tmp_path)
    assert row["status"] == "checked" and not notes


@pytest.mark.parametrize("mixed", [False, True])
def test_abnormal_primitive_visual_is_present(tmp_path, mixed):
    root = _robot(tmp_path)
    link = root.find("link")
    if not mixed:
        link.remove(link.find("visual"))
    link.append(ET.fromstring('<visual><geometry><box size="1 1 1"/></geometry></visual>'))
    row, notes = _check(root, tmp_path)
    assert row["status"] == "not_checked" and not notes
    assert row["reason"] == "non-mesh visual geometry"


@pytest.mark.parametrize(("mass", "warn"), [(1000, False), (0.001, True)])
def test_mass_only_mismatch(tmp_path, mass, warn):
    root = _robot(tmp_path)
    root.find("link/inertial/mass").set("value", str(mass))
    row, notes = _check(root, tmp_path)
    assert row["ratio"] == pytest.approx(1 / math.sqrt(3 * mass))
    assert bool(notes) == warn
    if warn:
        assert "mismatch" in notes[0].message
        assert "mesh likely" not in notes[0].message


@pytest.mark.parametrize(("ratio", "warn"), [
    (0.09999, True), (0.10001, False), (9.999, False), (10.001, True), (99, True),
])
def test_collision_limits(tmp_path, ratio, warn):
    root = _robot(tmp_path)
    root.find("link").append(ET.fromstring(f"""<collision><geometry>
        <mesh filename="../part.stl" scale="{ratio} {ratio} {ratio}"/>
        </geometry></collision>"""))
    row, notes = _check(root, tmp_path)
    assert row["collision"]["ratio"] == pytest.approx(ratio)
    assert bool(notes) == warn
    if warn:
        assert "mismatch" in notes[0].message


def test_negative_simplified_hook_collision(tmp_path):
    pkg = tmp_path / "hook_robot"
    shutil.copytree(EXAMPLES / pkg.name, pkg)
    config = pkg / "hook_robot.joints.yaml"
    settings = yaml.safe_load(config.read_text(encoding="utf-8"))
    settings["collision"] = {"hook_1": {"mode": "hull"}}
    config.write_text(yaml.safe_dump(settings), encoding="utf-8", newline="\n")
    urdf = build(str(pkg), config_path=str(config), check_geometry=False)
    link = ET.parse(urdf).find("link[@name='hook_1']")
    assert link.find("collision/geometry/mesh").get("filename").endswith("_hull.stl")
    data = json.loads(Path(report.report_path(str(pkg), urdf)).read_text(encoding="utf-8"))
    row, = [r for r in data["unit_checks"] if r["link"] == "hook_1"]
    assert row["collision"]["status"] == "checked"
    assert row["collision"]["ratio"] == pytest.approx(1, rel=1e-5)


def test_negative_primitive_collisions_have_one_summary(tmp_path, capsys):
    from sw2robot.exporter.unit_check import check_units

    root = ET.Element("robot")
    for name in ("one", "two", "three"):
        link = _robot(tmp_path).find("link")
        link.set("name", name)
        link.append(ET.fromstring('<collision><geometry><box size="1 1 1"/></geometry></collision>'))
        root.append(link)
    rows = check_units(root, str(tmp_path))
    assert len(rows) == 3
    assert all(row["collision"]["reason"] == "no collision mesh" for row in rows)
    line, = capsys.readouterr().out.splitlines()
    assert "0 inertial and 3 collision comparisons not checked" in line
