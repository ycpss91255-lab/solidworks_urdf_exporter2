"""ROS 2 package mounts driven by captured CAD mate owners."""

from pathlib import Path

import numpy as np
import pytest
from lxml import etree
from xacro import process_file, substitution_args

from sw2robot.exporter.geometry import set_urdf_origin, urdf_origin_matrix
from sw2robot.exporter.ros_export import build_ros_description
from sw2robot.exporter.state import GraphState

EXAMPLE = Path(__file__).resolve().parents[1] / "examples/jefy/graph.json"


def _link(robot, name):
    etree.SubElement(robot, "link", name=name)


def _joint(robot, name, parent, child, transform, kind="fixed"):
    joint = etree.SubElement(robot, "joint", name=name, type=kind)
    etree.SubElement(joint, "parent", link=parent)
    etree.SubElement(joint, "child", link=child)
    etree.SubElement(joint, "origin")
    set_urdf_origin(joint, transform)
    return joint


def _write_urdf(directory, robot):
    path = directory / "urdf" / (robot.get("name") + ".urdf")
    path.parent.mkdir(parents=True)
    path.write_bytes(etree.tostring(robot))


def test_mapped_ros2_export_explains_missing_flat_urdf(tmp_path, caplog):
    from sw2robot.exporter.check import check_package

    graph = GraphState.load(EXAMPLE)
    instance = next(c for c in graph.components if c.name == "leg_right_krs-1")
    graph.save(tmp_path / "graph.json")
    robot = etree.Element("robot", name="parent")
    _link(robot, "body")
    _link(robot, instance.link_name)
    _joint(robot, "leg_attachment", "body", instance.link_name, np.eye(4))
    _write_urdf(tmp_path, robot)
    files = dict(build_ros_description(
        tmp_path, "parent", ros_version=2, packages={instance.name: "leg_description"},
    ))

    stem = "parent_description/urdf/parent_description"
    assert stem + "_control.urdf.xacro" in files
    assert stem + ".display.xacro" not in files
    assert stem + ".urdf" not in files
    assert "no flattened URDF" in caplog.text
    assert "parent_description_control.urdf.xacro" in caplog.text
    assert "MuJoCo" in caplog.text
    for name, data in files.items():
        path = tmp_path / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)
    report = check_package(str(tmp_path / "parent_description"), screw_check=False)
    findings = {item["code"]: item for item in report["findings"]}
    assert findings["graph-invalid"]["severity"] == "error"
    assert findings["xacro-only"]["severity"] == "info"
    assert "no flattened URDF" in findings["xacro-only"]["message"]


def test_control_named_subassembly_is_not_a_robot_entry(tmp_path):
    from sw2robot.exporter.check import _urdf_gz_findings

    urdf = tmp_path / "urdf"
    urdf.mkdir()
    (urdf / "Motor_control.urdf.xacro").write_text("<robot/>", encoding="utf-8")
    assert _urdf_gz_findings(tmp_path) == []


@pytest.mark.parametrize("cli", [False, True])
def test_child_ros2_export_names_unreadable_joint_config(tmp_path, cli, monkeypatch, capsys):
    graph = GraphState.load(EXAMPLE)
    instance = next(c for c in graph.components if c.name == "leg_right_krs-1")
    sub = graph.subassemblies[instance.part_path]
    child = GraphState(robot_name="leg", source_assembly="leg.SLDASM", **sub.model_dump())
    child.save(tmp_path / "graph.json")
    robot = etree.Element("robot", name="leg")
    _link(robot, "base_link")
    _write_urdf(tmp_path, robot)
    (tmp_path / "leg.joints.yaml").write_text("joint: [\n", encoding="utf-8")

    if cli:
        from sw2robot.exporter.build import main

        monkeypatch.setattr("sys.argv", ["build", str(tmp_path), "--ros2"])
        with pytest.raises(SystemExit) as exc:
            main()
        assert exc.value.code == 1
        error = capsys.readouterr().err
        assert "leg_description" in error and "leg.joints.yaml" in error
        assert "Traceback" not in error
    else:
        with pytest.raises(ValueError, match=r"leg_description.*leg\.joints\.yaml"):
            build_ros_description(tmp_path, "leg", ros_version=2)


@pytest.mark.parametrize(("folded", "other_name"), [
    (False, "M2x4_lowhead-5"),
    (True, "M2x4_lowhead-5"),
    (False, "body_servo_krs-1"),
])
def test_jefy_package_mate_follows_inner_link(tmp_path, monkeypatch, caplog, folded, other_name):
    graph = GraphState.load(EXAMPLE)
    instance = next(c for c in graph.components if c.name == "leg_right_krs-1")
    other = next(c for c in graph.components if c.name == other_name)
    sub = graph.subassemblies[instance.part_path]
    edge = next(e for e in graph.edges if {e.a, e.b} == {instance.name, other.name})
    owner = next(o for o in edge.mates[0].owners if o.startswith(instance.name + "/"))
    inner = next(c for c in sub.components if c.name == owner.split("/", 1)[1])
    root_pose = sub.components[0].world_matrix()
    instance_pose = instance.world_matrix() @ root_pose
    inner_pose = np.linalg.solve(root_pose, inner.world_matrix())
    other_pose = other.world_matrix()

    child = etree.Element("robot", name="leg")
    _link(child, "base_link")
    _link(child, inner.link_name)
    if folded:
        _link(child, "carrier")
        carrier_pose = np.eye(4)
        carrier_pose[:3, 3] = [0.03, -0.02, 0.01]
        _joint(child, "carrier_hinge", "base_link", "carrier", carrier_pose, "continuous")
        _joint(child, "inner_attachment", "carrier", inner.link_name,
               np.linalg.solve(carrier_pose, inner_pose))
        for link in ("carrier", inner.link_name):
            visual = etree.SubElement(child.find(f"link[@name='{link}']"), "visual")
            etree.SubElement(etree.SubElement(visual, "geometry"), "box", size="0.01 0.02 0.03")
    else:
        _joint(child, "inner_attachment", "base_link", inner.link_name, inner_pose)
    child_source = tmp_path / "child"
    _write_urdf(child_source, child)
    installed = tmp_path / "share"
    for arc, data in build_ros_description(child_source, "leg", ros_version=2,
                                            zero_origins=False, merge_fixed=folded):
        path = installed / arc
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)
    marker = installed / "ament_index/resource_index/packages/leg_description"
    marker.parent.mkdir(parents=True)
    marker.touch()
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(tmp_path))
    monkeypatch.setattr(substitution_args, "_eval_find",
                        lambda package: str(installed / package))

    graph.save(tmp_path / "graph.json")
    parent = etree.Element("robot", name="parent")
    for name in ["body", instance.link_name, other.link_name]:
        _link(parent, name)
    _joint(parent, "leg_attachment", "body", instance.link_name, instance_pose)
    _joint(parent, "outgoing_attachment", instance.link_name, other.link_name,
           np.linalg.solve(instance_pose, other_pose), "continuous")
    _write_urdf(tmp_path, parent)

    flat = etree.Element("robot", name="flat")
    prefix = "imported_" if folded else instance.link_name + "_"
    owner_link = prefix + ("carrier" if folded else inner.link_name)
    for name in ["body", owner_link, other.link_name]:
        _link(flat, name)
    frame = carrier_pose if folded else inner_pose
    _joint(flat, "inner_attachment", "body", owner_link, instance_pose @ frame)
    _joint(flat, "outgoing_attachment", owner_link, other.link_name,
           np.linalg.solve(instance_pose @ frame, other_pose), "continuous")
    flat_source = tmp_path / "flat"
    _write_urdf(flat_source, flat)
    flat_files = dict(build_ros_description(flat_source, "flat", ros_version=2,
                                            zero_origins=False))
    flat_urdf = etree.fromstring(flat_files["flat_description/urdf/flat_description.urdf"])
    expected = flat_urdf.find("joint[@name='outgoing_attachment']")

    for arc, data in build_ros_description(
        tmp_path, "parent", ros_version=2,
        packages={instance.name: {"package": "leg_description", "prefix": prefix}},
    ):
        path = tmp_path / arc
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)
    display = tmp_path / "parent_description/urdf/parent_description_control.urdf.xacro"
    composed = etree.fromstring(process_file(str(display)).toxml())
    actual = composed.find("joint[@name='outgoing_attachment']")
    assert actual.find("parent").get("link") == expected.find("parent").get("link")
    np.testing.assert_allclose(urdf_origin_matrix(actual.find("origin")),
                               urdf_origin_matrix(expected.find("origin")), atol=2e-6)
    assert any(inner.name in message and "using" in message
               for message in caplog.messages) == folded

def test_absent_annotated_ancestor_uses_installed_containing_link():
    from sw2robot.exporter.package_mounts import _owning_link

    graph = GraphState.load(EXAMPLE)
    instance = "body_servo_krs-1"
    owner = instance + "/KRS3300-1/small_diameter_hornB-1"
    poses = {"base_link": np.eye(4), "carrier": np.eye(4)}
    folded = {"old_servo": {"carrier"}}
    assignments = {"KRS3300-1": ("old_servo", False)}
    assert _owning_link(graph, owner, instance, "base_link", poses, folded, assignments) == (
        "carrier", True,
    )


@pytest.mark.parametrize(("axis", "rename", "ambiguous"), [
    ("z", False, False),
    ("y", True, False),
    ("z", "editor", False),
    ("z", "moving", False),
    ("y", "missing-metadata", False),
    ("y", False, True),
])
def test_installed_mate_matches_flat_export(
    tmp_path, monkeypatch, caplog, axis, rename, ambiguous,
):
    from sw2robot.exporter.geometry import urdf_link_world_poses
    from sw2robot.exporter.model import build_model
    from sw2robot.exporter.state import ComponentState, MateEdge, MateGeo, SubGraph
    from sw2robot.exporter.urdf_writer import root_axis_path, write_urdf

    def part(name, xyz, **fields):
        world = np.eye(4)
        world[:3, 3] = xyz
        return ComponentState(name=name, link_name=name, world=world.ravel().tolist(), **fields)

    def lock(a, b, *owners):
        return MateEdge(a=a, b=b, types=["LOCK"],
                        mates=[MateGeo(type="LOCK", owners=list(owners))])

    def build(folder, graph, config, names=None):
        folder.mkdir()
        graph.save(folder / "graph.json")
        path = folder / "urdf" / f"{graph.robot_name}.urdf"
        write_urdf(build_model(graph, config=config), str(path), link_overrides=names)
        return path

    def unpack(folder, files):
        for arc, data in files:
            path = folder / arc
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(data)

    assembly = "module.SLDASM"
    example = GraphState.load(EXAMPLE.parents[1] / "fingertip" / "graph.json")
    base, inner, second = example.components
    root_pose = base.world_matrix()
    for component in (base, inner, second):
        component.world = np.linalg.solve(root_pose, component.world_matrix()).ravel().tolist()
        component.mesh_file = None
    base.fixed = True
    sub = SubGraph(components=[base, inner, second], ground=[base.name],
                   edges=[lock(base.name, inner.name), lock(base.name, second.name)])
    child = GraphState(robot_name="module", source_assembly=assembly, **sub.model_dump())
    child_dir = tmp_path / "child"
    build(child_dir, child, {"base": base.name, "up_axis": axis})
    share = tmp_path / "share"
    unpack(share, build_ros_description(child_dir, "module", ros_version=2, zero_origins=False))
    marker = share / "ament_index/resource_index/packages/module_description"
    marker.parent.mkdir(parents=True)
    marker.touch()
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(tmp_path))
    monkeypatch.setattr(substitution_args, "_eval_find", lambda package: str(share / package))

    support = part("support", [0, 0, 0], fixed=True)
    instance = part("module", [1.0, -0.5, 0.2], part_path=assembly, is_subassembly=True)
    arm = part("arm", [1.5, -0.3, 0.9])
    outside = lock(instance.name, arm.name, f"{instance.name}/{inner.name}", arm.name)
    if ambiguous:
        outside.mates.append(MateGeo(type="LOCK",
                                     owners=[f"{instance.name}/{second.name}", arm.name]))
    parent = GraphState(
        robot_name="parent", source_assembly="parent.SLDASM",
        components=[support, instance, arm], ground=[support.name],
        edges=[lock(support.name, instance.name, support.name, f"{instance.name}/{base.name}"),
               outside],
        subassemblies={assembly: sub},
    )
    config = {"base": support.name, "up_axis": axis}
    names = {"arm": "Attachment Bracket"} if rename else {}
    flat_path = build(tmp_path / "flat", parent, {**config, "expand": [instance.name]}, names)
    collapsed_config = {**config, "no_expand": [instance.name]}
    prefix = "module__"
    if rename == "editor":
        from test_expand import _post_json, _server
        from test_variant_editor_export import _zip

        settings = (
            f"base: {support.name}\nup_axis: {axis}\nno_expand: [{instance.name}]\n"
            "packages:\n  module: {package: module_description, prefix: module__}\n"
        )
        with _server(tmp_path, parent.model_copy(update={"robot_name": "t"}), settings) as (url, config_path):
            editor_urdf = config_path.parent / "urdf/t.urdf"
            write_urdf(build_model(parent, config=collapsed_config), str(editor_urdf))
            editor_urdf.write_bytes(editor_urdf.read_bytes().replace(b"\n", b"\r\n"))
            for old, new in (("base_link", "mount_support"), ("arm", "bracket"),
                             ("bracket", "Attachment_Bracket")):
                code, result = _post_json(url, "/api/rename", {
                    "kind": "link", "old": old, "new": new,
                })
                assert code == 200, result
            assert b"\r" not in editor_urdf.read_bytes()
            with _zip(url, "ros=2&ack=1") as archive:
                unpack(tmp_path, [(name, archive.read(name)) for name in archive.namelist()])
        display = tmp_path / "t_description/urdf/t_description_control.urdf.xacro"
    else:
        parent_dir = tmp_path / "parent"
        parent_path = build(parent_dir, parent, collapsed_config, names)
        (parent_dir / "parent.joints.yaml").write_text(
            f"base: {support.name}\nup_axis: {axis}\nno_expand: [{instance.name}]\n",
            encoding="utf-8",
        )
        if rename == "missing-metadata":
            root_axis_path(parent_path).unlink()
        if rename == "moving":
            # Move the pivot away from the occurrence without changing the
            # zero pose. This offset must be undone before the Z-up reframe.
            tree = etree.parse(str(parent_path))
            pivot = next(j for j in tree.findall("joint")
                         if j.find("child").get("link") == instance.link_name)
            pivot.set("type", "prismatic")
            etree.SubElement(pivot, "axis", xyz="1 0 0")
            etree.SubElement(pivot, "limit", lower="-0.1", upper="0.3", effort="5", velocity="1")
            delta = np.eye(4)
            delta[:3, 3] = [0.01, -0.04, 0.08]
            set_urdf_origin(pivot, urdf_origin_matrix(pivot.find("origin")) @ np.linalg.inv(delta))
            link = tree.find(f"link[@name='{instance.link_name}']")
            visual = etree.SubElement(link, "visual")
            etree.SubElement(visual, "origin")
            set_urdf_origin(visual, delta)
            etree.SubElement(etree.SubElement(visual, "geometry"), "box", size="0.1 0.1 0.1")
            for joint in tree.findall("joint"):
                if joint.find("parent").get("link") == instance.link_name:
                    set_urdf_origin(joint, delta @ urdf_origin_matrix(joint.find("origin")))
            tree.write(str(parent_path))
        unpack(tmp_path, build_ros_description(
            parent_dir, "parent", ros_version=2, zero_origins=False,
            packages={instance.name: {"package": "module_description", "prefix": prefix}},
        ))
        display = tmp_path / "parent_description/urdf/parent_description_control.urdf.xacro"
    flat = etree.parse(str(flat_path)).getroot()
    composed = etree.fromstring(process_file(str(display)).toxml())
    child_name = "Attachment_Bracket" if rename else arm.name
    expected = next(j for j in flat.findall("joint") if j.find("child").get("link") == child_name)
    actual = next(j for j in composed.findall("joint") if j.find("child").get("link") == child_name.lower())
    owner = expected.find("parent").get("link")
    if rename == "missing-metadata":
        assert actual.find("parent").get("link") == prefix + "base_link"
        assert any("cannot match outgoing child 'Attachment_Bracket'" in message
                   for message in caplog.messages)
        return
    assert owner in {prefix + inner.link_name, prefix + second.link_name}
    assert actual.find("parent").get("link") == owner
    np.testing.assert_allclose(urdf_origin_matrix(actual.find("origin")),
                               urdf_origin_matrix(expected.find("origin")), atol=2e-6)
    flat_poses = urdf_link_world_poses(flat)
    composed_poses = urdf_link_world_poses(composed)
    for name in (owner, child_name):
        np.testing.assert_allclose(composed_poses[name.lower()], flat_poses[name], atol=2e-6)
