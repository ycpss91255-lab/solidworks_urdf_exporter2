"""A fixed ROS package mount must preserve the original CAD geometry."""

import shutil
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
import pytest
import trimesh
import yaml
from xacro import process_file, substitution_args

from sw2robot.exporter import build
from sw2robot.exporter.geometry import urdf_link_world_poses, urdf_origin_matrix
from sw2robot.exporter.state import GraphState

ARM = Path(__file__).parent / "fixtures/ros_examples/ORIGINAL_3_DOF_ARM"


def _bounds_mm(robot, select, share):
    poses = urdf_link_world_poses(robot)
    points = []
    for link in robot.findall("link"):
        name = link.get("name")
        if not select(name):
            continue
        for visual in link.findall("visual"):
            mesh = visual.find("geometry/mesh")
            path = share / mesh.get("filename").removeprefix("package://")
            model = trimesh.load(path, force="mesh")
            model.apply_scale(np.fromstring(mesh.get("scale", "1 1 1"), sep=" "))
            model.apply_transform(poses[name] @ urdf_origin_matrix(visual.find("origin")))
            points.append(model.vertices)
    vertices = np.vstack(points) * 1000
    return np.array([vertices.min(axis=0), vertices.max(axis=0)])


@pytest.mark.parametrize("config", [{}, {"base": "Arm_brace_1"}], ids=["default", "brace"])
def test_mounted_arm_matches_flat_geometry(tmp_path, monkeypatch, config):
    share = tmp_path / "share"
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(tmp_path))
    monkeypatch.setattr(substitution_args, "_eval_find", lambda pkg: str(share / pkg))

    def export(case, name, graph, settings):
        directory = tmp_path / case / name
        shutil.copytree(ARM / "meshes", directory / "meshes")
        for source in ARM.glob("*.3dxml"):
            shutil.copy(source, directory)
        graph.save(directory / "graph.json")
        cfg = directory / f"{name}.joints.yaml"
        cfg.write_text(yaml.safe_dump(settings), encoding="utf-8")
        monkeypatch.setattr("sys.argv", ["build", str(directory), "--config", str(cfg),
                                        "--ros2", "--visual-format", "obj"])
        build.main()
        return next(directory.parent.rglob(f"{name}_description"))

    graph = GraphState.load(ARM / "graph.json")
    arm = next(c for c in graph.components if c.name == "Arm_link-2")
    sub = graph.subassemblies[arm.part_path]
    child = GraphState(robot_name="arm_link", source_assembly="Arm_link.SLDASM", **sub.model_dump())
    package = export("child", "arm_link", child, config)
    shutil.copytree(package, share / package.name)
    marker = share / "ament_index/resource_index/packages" / package.name
    marker.parent.mkdir(parents=True)
    marker.touch()

    for edge in graph.edges:
        edge.force_fixed = True
    settings = {"sw2urdf_config": "off", "no_expand": [arm.name]}
    flat = export("flat", "arm", graph, settings)
    robot = ET.parse(next((flat / "urdf").glob("*.urdf"))).getroot()
    expected = _bounds_mm(robot, lambda name: name == arm.link_name, flat.parent)

    settings["packages"] = {arm.name: {"package": package.name, "prefix": "imp_"}}
    parent = export("mounted", "arm", graph, settings)
    shutil.copytree(parent, share / parent.name)
    entry = next((share / parent.name / "urdf").glob("*_control.urdf.xacro"))
    mounted = ET.fromstring(process_file(str(entry)).toxml())
    actual = _bounds_mm(mounted, lambda name: name.startswith("imp_"), share)
    offset_mm = np.linalg.norm(actual - expected, axis=1).max()
    print(f"{config}: maximum corner offset = {offset_mm:.9f} mm")
    assert offset_mm <= 0.001
