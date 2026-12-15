"""Root axes follow the assembly by default, with Z-up available as an opt-in.

The synthetic assembly: a base part at the CAD origin and a lid 0.5 m above it
along SolidWorks +Y (0.3 m along +X, 0.2 m along +Z)."""
import xml.etree.ElementTree as ET

import numpy as np
import pytest

LID_SW = (0.3, 0.5, 0.2)


def _xlate(x=0.0, y=0.0, z=0.0):
    m = np.eye(4)
    m[:3, 3] = [x, y, z]
    return list(m.flatten())


def _graph(base_world=None):
    from sw2robot.exporter.state import ComponentState, GraphState
    comps = [
        ComponentState(name="base", link_name="base", part_path="base.SLDPRT",
                       world=base_world or _xlate(), fixed=True, sw_mass=1.0,
                       sw_com=[0, 0, 0], sw_inertia=[1, 0, 0, 1, 0, 1]),
        ComponentState(name="lid", link_name="lid", part_path="lid.SLDPRT",
                       world=_xlate(*LID_SW), sw_mass=0.2, sw_com=[0, 0, 0],
                       sw_inertia=[1, 0, 0, 1, 0, 1]),
    ]
    return GraphState(robot_name="r", source_assembly="x.SLDASM",
                      components=comps)


def _config(joint_type="fixed", **extra):
    joint = {"parent": "base", "child": "lid", "type": joint_type}
    if joint_type == "revolute":
        # hinge axis along SolidWorks +Y (the CAD "up"), through the lid
        joint.update(axis_point=list(LID_SW), axis_dir=[0.0, 1.0, 0.0],
                     lower=-1.0, upper=1.0)
    return {"base": "base", "joints": [joint], **extra}


def _pose(xyz, rpy):
    from skrobot.coordinates.math import rpy2homogeneous
    m = np.array(rpy2homogeneous(*rpy), float)
    m[:3, 3] = xyz
    return m


def _lid_joint(model):
    return next(j for j in model.joints if j.child == "lid")


def _lid_in_root(model):
    """Lid frame origin in the URDF root frame."""
    j = _lid_joint(model)
    return _pose(j.xyz, j.rpy)[:3, 3]


def _lid_mesh_in_root(model):
    """Where the lid's mesh origin (its CAD part origin) sits in the root
    frame: the joint pose composed with the lid's visual origin."""
    j = _lid_joint(model)
    lid = next(c for c in model.components if c.link_name == "lid")
    return (_pose(j.xyz, j.rpy) @ _pose(lid.visual_xyz, lid.visual_rpy))


# --------------------------------------------------------------- opt-in Z-up

def test_up_axis_z_puts_solidworks_y_up_on_urdf_z():
    from sw2robot.exporter.model import build_model
    model = build_model(_graph(), config=_config(up_axis="z"))
    # SW (x, y, z) -> URDF (x, -z, y): up (SW +Y) is URDF +Z
    np.testing.assert_allclose(_lid_in_root(model), [0.3, -0.2, 0.5],
                               atol=1e-9)


def test_up_axis_z_turns_the_base_mesh_with_the_root_frame():
    from sw2robot.exporter.model import build_model
    model = build_model(_graph(), config=_config(up_axis="z"))
    base = next(c for c in model.components if c.link_name == "base")
    mesh = _pose(base.visual_xyz, base.visual_rpy)
    # the base part's own +Y (its CAD up) points along the URDF +Z
    np.testing.assert_allclose(mesh[:3, :3] @ [0, 1, 0], [0, 0, 1], atol=1e-9)
    np.testing.assert_allclose(mesh[:3, 3], [0, 0, 0], atol=1e-9)


def test_up_axis_z_puts_a_hinge_about_cad_up_on_urdf_z():
    from sw2robot.exporter.model import build_model
    model = build_model(_graph(), config=_config("revolute", up_axis="z"))
    j = _lid_joint(model)
    axis_in_root = _pose(j.xyz, j.rpy)[:3, :3] @ np.asarray(j.axis, float)
    np.testing.assert_allclose(np.abs(axis_in_root), [0, 0, 1], atol=1e-9)
    # the lid mesh still sits where the CAD has it, seen from the Z-up root
    np.testing.assert_allclose(_lid_mesh_in_root(model)[:3, 3],
                               [0.3, -0.2, 0.5], atol=1e-9)


def test_explicit_up_axis_y_is_the_default():
    from sw2robot.exporter.model import build_model
    default = build_model(_graph(), config=_config("revolute"))
    explicit = build_model(_graph(), config=_config("revolute", up_axis="y"))
    np.testing.assert_allclose(_lid_joint(explicit).axis, _lid_joint(default).axis, atol=1e-12)
    np.testing.assert_allclose(_lid_in_root(explicit), _lid_in_root(default),
                               atol=1e-12)


# --------------------------------------------------------------- up_axis: y

def test_up_axis_y_keeps_the_cad_frame():
    from sw2robot.exporter.model import build_model
    model = build_model(_graph(), config=_config(up_axis="y"))
    np.testing.assert_allclose(_lid_in_root(model), LID_SW, atol=1e-9)
    np.testing.assert_allclose(_lid_joint(model).rpy, [0, 0, 0], atol=1e-9)
    base = next(c for c in model.components if c.link_name == "base")
    np.testing.assert_allclose(base.visual_xyz, [0, 0, 0], atol=1e-12)
    np.testing.assert_allclose(base.visual_rpy, [0, 0, 0], atol=1e-12)


def test_unknown_up_axis_is_rejected():
    from sw2robot.exporter.model import build_model
    with pytest.raises(ValueError, match="up_axis"):
        build_model(_graph(), config=_config(up_axis="x"))


# ----------------------------------------------- root_rpy / root_xyz on top

def test_root_rpy_composes_on_top_of_the_up_axis_rotation():
    from sw2robot.exporter.model import build_model
    # yaw +90 deg about the (already Z-up) root +Z: (x, y, z) -> (y, -x, z)
    model = build_model(_graph(),
                        config=_config(up_axis="z", root_rpy=[0.0, 0.0, np.pi / 2]))
    np.testing.assert_allclose(_lid_in_root(model), [-0.2, -0.3, 0.5],
                               atol=1e-9)


def test_root_xyz_shifts_along_the_z_up_axes():
    from sw2robot.exporter.model import build_model
    model = build_model(_graph(), config=_config(up_axis="z", root_xyz=[0.0, 0.0, 0.1]))
    np.testing.assert_allclose(_lid_in_root(model), [0.3, -0.2, 0.4],
                               atol=1e-9)


def test_up_axis_z_matches_a_hand_written_root_rpy():
    """Manual and opt-in Z-up rotations give the same pose."""
    from sw2robot.exporter.model import build_model
    by_hand = build_model(_graph(), config=_config(
        up_axis="y", root_rpy=[-np.pi / 2, 0.0, 0.0]))
    opt_in = build_model(_graph(), config=_config(up_axis="z"))
    np.testing.assert_allclose(_lid_in_root(opt_in), _lid_in_root(by_hand),
                               atol=1e-9)
    np.testing.assert_allclose(_lid_joint(opt_in).rpy,
                               _lid_joint(by_hand).rpy, atol=1e-9)


# ------------------------------------------------------- build (end to end)

def _urdf_lid_xyz(urdf_path):
    root = ET.parse(urdf_path).getroot()
    joint = next(j for j in root.findall("joint")
                 if j.find("child").get("link") == "lid")
    return [float(v) for v in joint.find("origin").get("xyz").split()]


def test_build_without_a_config_keeps_the_cad_frame(tmp_path):
    from sw2robot.exporter.export import build
    pkg = tmp_path / "pkg"
    pkg.mkdir()
    _graph().save(str(pkg / "graph.json"))
    urdf = build(str(pkg), check_geometry=False)
    np.testing.assert_allclose(_urdf_lid_xyz(urdf), LID_SW,
                               atol=1e-6)


def test_build_with_up_axis_y_keeps_the_cad_frame(tmp_path):
    import yaml

    from sw2robot.exporter.export import build
    pkg = tmp_path / "pkg"
    pkg.mkdir()
    _graph().save(str(pkg / "graph.json"))
    cfg = pkg / "r.joints.yaml"
    cfg.write_text(yaml.safe_dump(_config(up_axis="y")), encoding="utf-8")
    urdf = build(str(pkg), config_path=str(cfg), check_geometry=False)
    np.testing.assert_allclose(_urdf_lid_xyz(urdf), LID_SW, atol=1e-6)


# --------------------------------------------------------------- world_link

def test_world_link_is_z_up_at_the_assembly_origin(tmp_path):
    """``world_link`` puts the root at the CAD assembly origin.  With the
    opt-in Z-up output, a base part 74 mm above the CAD floor (SolidWorks +Y)
    sits 74 mm up the world's +Z, not along its Y."""
    from sw2robot.exporter.model import build_model
    from sw2robot.exporter.urdf_writer import write_urdf
    model = build_model(_graph(base_world=_xlate(0.0, 0.074, 0.0)),
                        config=_config(up_axis="z"))
    out = tmp_path / "urdf" / "r.urdf"
    write_urdf(model, str(out), world_link=True)
    root = ET.parse(out).getroot()
    joint = root.find("joint[@name='world_to_base_link']")
    xyz = [float(v) for v in joint.find("origin").get("xyz").split()]
    rpy = [float(v) for v in joint.find("origin").get("rpy").split()]
    np.testing.assert_allclose(xyz, [0, 0, 0.074], atol=1e-6)
    np.testing.assert_allclose(rpy, [0, 0, 0], atol=1e-6)


def test_named_world_link_keeps_the_robot_where_the_cad_puts_it(tmp_path):
    """``world_link: <name>`` roots the URDF at an authored assembly
    coordinate system.  That frame is used as drawn, whatever ``up_axis``
    says, so the base part sits at the same place in it with either up axis:
    only the base link frame between them turns."""
    from sw2robot.exporter.export import world_link_kwargs
    from sw2robot.exporter.model import build_model
    from sw2robot.exporter.state import CoordinateSystemState
    from sw2robot.exporter.urdf_writer import write_urdf
    # a Z-up footprint frame 0.1 m below the base along SolidWorks -Y
    footprint = _pose([0.0, -0.1, 0.0], [-np.pi / 2, 0.0, 0.0])
    graph = _graph()
    graph.coordinate_systems = [CoordinateSystemState(
        name="base_footprint", document_from_frame=list(footprint.flatten()))]
    kwargs = world_link_kwargs(graph, {"world_link": "base_footprint"})
    placed = {}
    for up in ("y", "z"):
        model = build_model(graph, config=_config(up_axis=up))
        out = tmp_path / up / "r.urdf"
        write_urdf(model, str(out), **kwargs)
        root = ET.parse(out).getroot()
        joint = root.find("joint[@name='base_footprint_to_base_link']")
        origin = joint.find("origin")
        link_pose = _pose([float(v) for v in origin.get("xyz").split()],
                          [float(v) for v in origin.get("rpy").split()])
        base = next(c for c in model.components if c.link_name == "base")
        placed[up] = link_pose @ _pose(base.visual_xyz, base.visual_rpy)
    np.testing.assert_allclose(placed["z"], placed["y"], atol=1e-6)
    # the base part is 0.1 m up the footprint's +Z
    np.testing.assert_allclose(placed["z"][:3, 3], [0, 0, 0.1], atol=1e-6)


@pytest.mark.parametrize("up", ["y", "z"])
def test_component_world_link_uses_the_full_authored_pose(tmp_path, up):
    import json

    import yaml

    from sw2robot.exporter.export import build
    from sw2robot.exporter.model import build_model
    from sw2robot.exporter.state import CoordinateSystemState

    cad_from_base = _pose([0.2, 0.3, 0.4], [0.0, 0.0, 0.4])
    base_from_mount = _pose([0.1, -0.2, 0.3], [0.3, -0.2, 0.1])
    graph = _graph(cad_from_base.flatten().tolist())
    graph.part_coordinate_systems = {"base.SLDPRT": [CoordinateSystemState(
        name="mount", document_from_frame=base_from_mount.flatten().tolist())]}
    config = _config(up_axis=up, world_link="mount <base>",
                     world_link_name="module_root", root_link_name="body",
                     root_xyz=[0.3, 0.2, 0.1], root_rpy=[0.1, 0.2, 0.3],
                     root_z_offset=0.2)
    model = build_model(graph, config=config)
    graph.save(str(tmp_path / "graph.json"))
    cfg = tmp_path / "r.joints.yaml"
    cfg.write_text(yaml.safe_dump(config), encoding="utf-8")
    out = build(str(tmp_path), config_path=str(cfg), check_geometry=False)

    root = ET.parse(out).getroot()
    assert root.find("link").get("name") == "module_root"
    joint = root.find("joint[@name='module_root_to_body']")
    origin = joint.find("origin")
    root_from_body = _pose([float(v) for v in origin.get("xyz").split()],
                           [float(v) for v in origin.get("rpy").split()])
    base = next(c for c in model.components if c.link_name == "base")
    root_from_mesh = root_from_body @ _pose(base.visual_xyz, base.visual_rpy)
    np.testing.assert_allclose(root_from_mesh, np.linalg.inv(base_from_mount), atol=1e-6)
    metadata = json.loads((tmp_path / "root_frame.json").read_text(encoding="utf-8"))
    assert metadata["mapping"].startswith("authored world frame 'mount <base>'; URDF ")
    assert metadata["editable"] is False
    assert metadata["up_axis"] == "y"


# ---------------------------------------------------------------- collision

def _hook_robot_urdf(tmp_path, name, **extra):
    """examples/hook_robot built with its joint config minus its
    ``up_axis: y`` line, plus ``extra`` and a sphere on the base link."""
    import shutil
    from pathlib import Path

    import yaml

    from sw2robot.exporter.export import build
    src = Path(__file__).resolve().parents[1] / "examples" / "hook_robot"
    pkg = tmp_path / name
    pkg.mkdir()
    shutil.copy2(src / "graph.json", pkg / "graph.json")
    shutil.copytree(src / "meshes", pkg / "meshes")
    cfg = yaml.safe_load((src / "hook_robot.joints.yaml").read_text("utf-8"))
    cfg.pop("up_axis", None)
    cfg["collision"]["body_1"] = {"combine": "add", "primitives": [
        {"name": "top", "type": "sphere", "xyz": [0.0, 0.05, 0.0],
         "radius": 0.01}]}
    cfg.update(extra)
    path = pkg / "hook_robot.joints.yaml"
    path.write_text(yaml.safe_dump(cfg), encoding="utf-8")
    urdf = build(str(pkg), config_path=str(path), check_geometry=False)
    return Path(urdf).read_text("utf-8")


def test_collisions_turn_with_the_base_link_frame(tmp_path):
    """Collision meshes are placed like the visuals and primitives are
    written in the LINK frame, so ``up_axis: z`` turns them with the base
    link exactly as a hand-written ``root_rpy: [-pi/2, 0, 0]`` does: both
    give the same URDF, mesh collisions, the hook's capsule chain and a
    primitive on the base link included."""
    default = _hook_robot_urdf(tmp_path, "z", up_axis="z")
    by_hand = _hook_robot_urdf(tmp_path, "y", up_axis="y",
                               root_rpy=[-np.pi / 2, 0.0, 0.0])
    assert 'name="top"' in default and 'name="fit_capsule_0' in default
    assert default.count("<collision") == by_hand.count("<collision") > 12
    assert default == by_hand
    # and the turn is real: the CAD frame build differs
    assert _hook_robot_urdf(tmp_path, "cad", up_axis="y") != default


@pytest.mark.parametrize("options, rotation, xyz", [
    ({}, np.eye(3), LID_SW),
    ({"up_axis": "z"}, [[1, 0, 0], [0, 0, -1], [0, 1, 0]], [0.3, -0.2, 0.5]),
])
def test_root_uses_assembly_axes_with_rotated_component(options, rotation, xyz):
    from sw2robot.exporter.model import build_model

    world = _pose([0, 0, 0], [0, 0, np.pi / 2])
    model = build_model(_graph(world.flatten().tolist()), config=_config(**options))
    np.testing.assert_allclose(_lid_mesh_in_root(model)[:3, 3], xyz, atol=1e-9)
    np.testing.assert_allclose(_lid_mesh_in_root(model)[:3, :3], rotation, atol=1e-9)


@pytest.mark.parametrize("up_axis, authored, expected", [
    ("y", False, LID_SW),
    ("z", False, [0.3, -0.2, 0.5]),
    ("y", True, [0.3, -0.2, 0.5]),
    ("z", True, [0.3, -0.2, 0.5]),
])
def test_ros2_xacro_preserves_urdf_root_rule(tmp_path, up_axis, authored, expected, capsys):
    import yaml
    from xacro import process_file

    from sw2robot.exporter.export import build
    from sw2robot.exporter.ros_export import build_ros_description
    from sw2robot.exporter.state import CoordinateSystemState

    graph = _graph()
    if authored:
        frame = _pose([0, 0, 0], [-np.pi / 2, 0, 0])
        graph.coordinate_systems = [CoordinateSystemState(
            name="Origin_global", document_from_frame=frame.flatten().tolist())]
    graph.save(str(tmp_path / "graph.json"))
    config = tmp_path / "r.joints.yaml"
    config.write_text(yaml.safe_dump(_config(up_axis=up_axis)), encoding="utf-8")
    urdf = build(str(tmp_path), config_path=str(config), check_geometry=False)
    assert "WARN: link pose" not in capsys.readouterr().out
    files = dict(build_ros_description(str(tmp_path), "r", ros_version=2))
    macro = tmp_path / "r_description.urdf.xacro"
    macro.write_bytes(files["r_description/urdf/r_description.urdf.xacro"])
    entry = tmp_path / "standalone.xacro"
    entry.write_text(
        '<robot name="standalone" xmlns:xacro="http://ros.org/wiki/xacro">'
        '<xacro:include filename="r_description.urdf.xacro"/>'
        '<link name="world"/><xacro:r_description/></robot>', encoding="utf-8")
    robot = ET.fromstring(process_file(str(entry)).toxml())
    joint = next(j for j in robot.findall("joint") if j.find("child").get("link") == "lid")
    xyz = [float(value) for value in joint.find("origin").get("xyz").split()]
    np.testing.assert_allclose(xyz, expected, atol=1e-6)
    np.testing.assert_allclose(xyz, _urdf_lid_xyz(urdf), atol=1e-9)
    urdf_joint = ET.parse(urdf).find("joint[child]")
    assert joint.find("origin").get("rpy") == urdf_joint.find("origin").get("rpy")


@pytest.mark.parametrize("attribute, value, diagnostic", [
    ("xyz", "0.3 0.55 0.2", "0.05 m"),
    ("rpy", "0 0 0.2", "0.2 rad"),
])
def test_export_reports_a_misplaced_link(tmp_path, monkeypatch, capsys,
                                         attribute, value, diagnostic):
    import yaml

    from sw2robot.exporter import export

    _graph().save(str(tmp_path / "graph.json"))
    config = tmp_path / "r.joints.yaml"
    config.write_text(yaml.safe_dump(_config()), encoding="utf-8")
    export.build(str(tmp_path), config_path=str(config), check_geometry=False)
    assert "WARN: link pose" not in capsys.readouterr().out

    write = export.write_urdf

    def write_misplaced_link(model, path, **kwargs):
        result = write(model, path, **kwargs)
        tree = ET.parse(path)
        for joint in tree.findall("joint"):
            if joint.find("child").get("link") == "lid":
                joint.find("origin").set(attribute, value)
        tree.write(path, encoding="utf-8", xml_declaration=True)
        return result

    monkeypatch.setattr(export, "write_urdf", write_misplaced_link)
    export.build(str(tmp_path), config_path=str(config), check_geometry=False)
    output = capsys.readouterr().out
    assert "WARN: link pose 'lid'" in output
    assert diagnostic in output




@pytest.mark.parametrize("name", ["Origin_global", "base_origin"])
def test_mate_route_preserves_named_authored_base_and_reports_mapping(name, capsys):
    from sw2robot.exporter.model import build_model
    from sw2robot.exporter.state import CoordinateSystemState

    graph = _graph()
    frame = _pose([0.1, 0.2, 0.3], [-np.pi / 2, 0, 0])
    graph.coordinate_systems = [CoordinateSystemState(
        name=name, document_from_frame=frame.flatten().tolist())]
    model = build_model(graph, config={"sw2urdf_config": "off", "base": "base",
                                       "up_axis": "z", "root_rpy": [0, 0, 0.4],
                                       "root_xyz": [1, 2, 3], "root_z_offset": 0.5})
    base = next(c for c in model.components if c.name == "base")
    np.testing.assert_allclose(_pose(base.visual_xyz, base.visual_rpy),
                               np.linalg.inv(frame), atol=1e-9)
    log = capsys.readouterr().out
    assert f"WARN: up_axis: z ignored for authored base frame {name!r}" in log
    assert f"WARN: root pose offsets ignored for authored base frame {name!r}" in log
    assert (f"root frame: authored base frame {name!r} (no extra rotation); "
            "URDF X = CAD +X, Y = CAD -Z, Z = CAD +Y") in log



def test_export_preserves_urdf_when_pose_check_has_no_cad_base(tmp_path, monkeypatch, capsys):
    from pathlib import Path

    from sw2robot.exporter import export

    _graph().save(str(tmp_path / "graph.json"))
    write = export.write_urdf

    def write_then_drop_base_reference(model, path, **kwargs):
        result = write(model, path, **kwargs)
        model.components = [c for c in model.components if c.link_name != model.base_link]
        return result

    monkeypatch.setattr(export, "write_urdf", write_then_drop_base_reference)
    path = Path(export.build(str(tmp_path), check_geometry=False))
    np.testing.assert_allclose(_urdf_lid_xyz(path), LID_SW, atol=1e-9)
    assert "WARN: link pose check skipped (KeyError:" in capsys.readouterr().out


def test_default_keeps_the_cad_frame():
    from sw2robot.exporter.model import build_model
    model = build_model(_graph(), config=_config())
    np.testing.assert_allclose(_lid_in_root(model), LID_SW, atol=1e-9)
    np.testing.assert_allclose(_lid_joint(model).rpy, [0, 0, 0], atol=1e-9)
    base = next(c for c in model.components if c.link_name == "base")
    np.testing.assert_allclose(base.visual_xyz, [0, 0, 0], atol=1e-12)
    np.testing.assert_allclose(base.visual_rpy, [0, 0, 0], atol=1e-12)


def test_up_axis_is_case_insensitive():
    from sw2robot.exporter.model import build_model
    model = build_model(_graph(), config=_config(up_axis="Z"))
    np.testing.assert_allclose(_lid_in_root(model), [0.3, -0.2, 0.5],
                               atol=1e-9)


def test_build_with_up_axis_z_comes_out_z_up(tmp_path):
    import yaml

    from sw2robot.exporter.export import build
    pkg = tmp_path / "pkg"
    pkg.mkdir()
    _graph().save(str(pkg / "graph.json"))
    cfg = pkg / "r.joints.yaml"
    cfg.write_text(yaml.safe_dump(_config(up_axis="z")), encoding="utf-8")
    urdf = build(str(pkg), config_path=str(cfg), check_geometry=False)
    np.testing.assert_allclose(_urdf_lid_xyz(urdf), [0.3, -0.2, 0.5],
                               atol=1e-6)


def _world_joint(model, tmp_path, name="world", **kwargs):
    from sw2robot.exporter.urdf_writer import write_urdf
    out = tmp_path / "urdf" / "r.urdf"
    write_urdf(model, str(out), **kwargs)
    joint = ET.parse(out).getroot().find(f"joint[@name='{name}_to_base_link']")
    o = joint.find("origin")
    return ([float(v) for v in o.get("xyz").split()],
            [float(v) for v in o.get("rpy").split()])


def test_world_link_by_default_is_unchanged(tmp_path):
    from sw2robot.exporter.model import build_model
    model = build_model(_graph(base_world=_xlate(0.0, 0.074, 0.0)),
                        config=_config())
    xyz, rpy = _world_joint(model, tmp_path, world_link=True)
    np.testing.assert_allclose(xyz, [0, 0.074, 0], atol=1e-6)
    np.testing.assert_allclose(rpy, [0, 0, 0], atol=1e-6)
