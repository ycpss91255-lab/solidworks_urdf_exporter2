"""Compare actual expanded ROS 2 visuals against flat OBJ materials."""
import shutil
from pathlib import Path
from xml.etree import ElementTree as ET

import pytest
from xacro import process_file, substitution_args

from sw2robot.exporter.model import build_model
from sw2robot.exporter.package_mounts import extract_package_mounts
from sw2robot.exporter.ros_export import OBJ_CTX_FMT, build_ros_description
from sw2robot.exporter.state import GraphState
from sw2robot.exporter.urdf_writer import write_urdf

EXAMPLES = Path(__file__).resolve().parents[1] / "examples"
BLUE = [44 / 255, 97 / 255, 185 / 255]


def _export(folder, name, share, packages=None):
    for relative, data in build_ros_description(
        folder, name, ros_version=2, ctx_fmt=OBJ_CTX_FMT, packages=packages,
    ):
        output = share / relative
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_bytes(data)
    return share / f"{name}_description/urdf"


def _colors(visual, share):
    color = visual.find("material/color")
    if color is not None:
        return [list(map(float, color.get("rgba").split()))]
    mesh = share / visual.find("geometry/mesh").get("filename").removeprefix("package://")
    lines = mesh.with_suffix(".mtl").read_text(encoding="utf-8").splitlines()
    return [list(map(float, row.split()[1:])) for row in lines if row.startswith("Kd ")]


@pytest.mark.parametrize("alpha,installed", [(1, True), (0.4, False)],
                         ids=["positive-installed", "abnormal-partial-alpha-unsourced"])
@pytest.mark.parametrize("reverse", [False, True], ids=["negative-plain-last", "negative-plain-first"])
def test_mount_color(tmp_path, monkeypatch, alpha, installed, reverse):
    share = tmp_path / "share"
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(tmp_path))
    monkeypatch.setattr(substitution_args, "_eval_find", lambda pkg: str(share / pkg))
    for name in ("hook_robot", "jefy"):
        folder = tmp_path / name
        shutil.copytree(EXAMPLES / name / "meshes", folder / "meshes")
        graph = GraphState.load(EXAMPLES / name / "graph.json")
        config = {}
        if name == "hook_robot":
            graph.hidden = ["arm-2"]
            next(c for c in graph.components if c.name == "arm-2").color = [1, 0, 0, 1]
            config = {"base": "body_1", "keep_hidden": True}
        else:
            config = {"no_expand": ["leg_left_krs"]}
            legs = [c for c in graph.components if c.name in ("leg_left_krs-1", "leg_left_krs-2")]
            if reverse:
                legs.reverse()
            painted, plain = legs
            painted.color = [*BLUE, alpha]
            plain.color = None
        graph.save(folder / "graph.json")
        write_urdf(build_model(graph, config=config), str(folder / f"urdf/{name}.urdf"))
        directory = _export(folder, name, share)
        if name == "hook_robot":
            child = ET.parse(directory / "hook_robot_description.urdf")
            if installed:
                marker = share / "ament_index/resource_index/packages/hook_robot_description"
                marker.parent.mkdir(parents=True)
                marker.touch()

    flat = ET.parse(directory / "jefy_description.urdf")
    expected = _colors(flat.find(f"link[@name='{painted.link_name}']/visual"), share)
    assert expected
    for rgb in expected:
        assert rgb[:3] == pytest.approx(BLUE, abs=1 / 255)
    packages = {leg.name: {"package": "hook_robot_description", "prefix": prefix}
                for leg, prefix in ((painted, "blue_"), (plain, "plain_"))}
    if reverse:
        packages = dict(reversed(packages.items()))
        for spec in packages.values():
            spec.update(urdf_stem="hook_robot_description", macro="hook_robot_description")
    entry = _export(folder, name, share, packages) / "jefy_description_control.urdf.xacro"
    robot = ET.fromstring(process_file(str(entry)).toxml())
    assert child.find("link[@name='arm_2']") is not None
    assert child.find("link[@name='arm_2']/visual") is None
    for prefix in ("plain_", "blue_"):
        assert robot.find(f"link[@name='{prefix}arm_2']") is not None
        assert robot.find(f"link[@name='{prefix}arm_2']/visual") is None
        count = 0
        for link in child.findall("link"):
            visuals = robot.findall(f"link[@name='{prefix}{link.get('name')}']/visual")
            assert len(visuals) == len(link.findall("visual"))
            for visual, original in zip(visuals, link.findall("visual")):
                actual = _colors(visual, share)
                assert actual
                if prefix == "plain_":
                    assert actual == _colors(original, share)
                else:
                    assert len(visual.findall("material")) == 1
                    for rgba in actual:
                        print(link.get("name"), "RGB error", [abs(a - b) for a, b in zip(rgba, expected[0])])
                        assert rgba[:3] == pytest.approx(expected[0][:3], abs=1 / 255)
                        assert rgba[3] == pytest.approx(alpha, abs=1 / 255)
                count += 1
        assert count >= 2
        print(prefix, count, "visuals", alpha, expected)


@pytest.mark.parametrize("hidden,paint", [(False, True), (True, True), (False, False)],
                         ids=["positive-expanded", "abnormal-hidden", "negative-part-only"])
def test_expanded_occurrence_color(tmp_path, monkeypatch, hidden, paint):
    monkeypatch.setenv("AMENT_PREFIX_PATH", "")
    graph = GraphState.load(EXAMPLES / "jefy/graph.json")
    leg = next(c for c in graph.components if c.name == "leg_left_krs-1")
    leg.color = [*BLUE, 1] if paint else None
    graph.save(tmp_path / "graph.json")
    part = leg.link_name + "__part"
    visual = '' if hidden else '<visual><material name="part"><color rgba="1 0 0 1"/></material></visual>'
    root = ET.fromstring(
        f'<robot><link name="base"/><link name="{part}">{visual}</link>'
        f'<joint name="{leg.link_name}__mount_joint" type="fixed">'
        f'<parent link="base"/><child link="{part}"/></joint></robot>')
    mount, = extract_package_mounts(root, tmp_path, "parent", {leg.name: "leg_description"})
    if paint and not hidden:
        assert list(map(float, mount.rgba.split())) == pytest.approx([*BLUE, 1], abs=1 / 255)
    else:
        assert mount.rgba is None


@pytest.mark.parametrize("installed,wrapper", [(True, False), (False, False), (False, True)])
def test_abnormal_older_macro_keeps_material(tmp_path, monkeypatch, installed, wrapper, caplog, capsys):
    share = tmp_path / "share"
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(tmp_path))
    monkeypatch.setattr(substitution_args, "_eval_find", lambda pkg: str(share / pkg))
    directory = share / "old_description/urdf"
    directory.mkdir(parents=True)
    if installed:
        marker = share / "ament_index/resource_index/packages/old_description"
        marker.parent.mkdir(parents=True)
        marker.touch()
    (directory / "old_description.urdf.xacro").write_text(
        '<robot xmlns:xacro="http://ros.org/wiki/xacro">'
        '<xacro:property name="sw2robot_package_mount_interface" value="true"/>'
        '<xacro:macro name="old_description" params="parent_link prefix mount_joint:=0 up_axis xyz rpy">'
        '<link name="${prefix}base_link"><visual><geometry><sphere radius="1"/></geometry>'
        '<material name="red"><color rgba="1 0 0 1"/></material></visual></link>'
        '<joint name="${prefix}mount_joint" type="fixed"><parent link="${parent_link}"/>'
        '<child link="${prefix}base_link"/><origin xyz="${xyz}" rpy="${rpy}"/></joint>'
        '</xacro:macro></robot>', encoding="utf-8")
    graph = GraphState.load(EXAMPLES / "jefy/graph.json")
    legs = [c for c in graph.components if c.name in ("leg_left_krs-1", "leg_left_krs-2")]
    legs[0].color = [*BLUE, 1]
    graph.save(tmp_path / "graph.json")
    (tmp_path / "urdf").mkdir()
    (tmp_path / "urdf/parent.urdf").write_text(
        '<robot name="parent"><link name="base"/>' + ''.join(
            f'<link name="{c.link_name}"><visual><geometry><sphere radius="1"/></geometry></visual></link>'
            f'<joint name="j{i}" type="fixed"><parent link="base"/><child link="{c.link_name}"/></joint>'
            for i, c in enumerate(legs)) + '</robot>', encoding="utf-8")
    packages = {c.name: {"package": "old_description", "prefix": f"leg{i}_"} for i, c in enumerate(legs)}
    if wrapper:
        # An unqualified include exposes the inner macro's capabilities too.
        (directory / "inner.xacro").write_text(
            '<robot xmlns:xacro="http://ros.org/wiki/xacro">'
            '<xacro:property name="sw2robot_mount_color" value="inner"/>'
            '<xacro:macro name="inner" params="sw2robot_rgba:=none"/></robot>', encoding="utf-8")
        source = (directory / "old_description.urdf.xacro").read_text(encoding="utf-8")
        (directory / "custom.urdf.xacro").write_text(source.replace(
            '<xacro:macro', '<xacro:include filename="inner.xacro"/><xacro:macro'), encoding="utf-8")
        for spec in packages.values():
            spec.update(urdf_stem="custom", macro="old_description")
    entry = _export(tmp_path, "parent", share, packages) / "parent_description_control.urdf.xacro"
    robot = ET.fromstring(process_file(str(entry)).toxml())
    assert [c.get("rgba") for c in robot.findall("link/visual/material/color")] == ["1 0 0 1"] * 2
    warnings = caplog.text if installed else capsys.readouterr().err
    assert warnings.count("keeping child materials") == 1
