"""A fixed ROS package mount must preserve the original CAD geometry."""

import shutil
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
import pytest
import trimesh
import yaml
from scipy.spatial.transform import Rotation
from xacro import process_file, substitution_args

from sw2robot.exporter import build
from sw2robot.exporter.geometry import urdf_link_world_poses, urdf_origin_matrix
from sw2robot.exporter.state import GraphState

ARM = Path(__file__).parent / "fixtures/ros_examples/ORIGINAL_3_DOF_ARM"


def _bounds_mm(robot, share, frame, prefix=""):
    poses = urdf_link_world_poses(robot)
    points = []
    for link in robot.findall("link"):
        name = link.get("name")
        if not name.startswith(prefix):
            continue
        for visual in link.findall("visual"):
            mesh = visual.find("geometry/mesh")
            path = share / mesh.get("filename").removeprefix("package://")
            model = trimesh.load(path, force="mesh")
            model.apply_scale(np.fromstring(mesh.get("scale", "1 1 1"), sep=" "))
            model.apply_transform(frame @ poses[name] @ urdf_origin_matrix(visual.find("origin")))
            points.append(model.vertices)
    vertices = np.vstack(points) * 1000
    return np.array([vertices.min(axis=0), vertices.max(axis=0)])


@pytest.mark.parametrize("config", [
    {},
    {"base": "Arm_brace_1"},
    {"base": "Arm_brace_1", "up_axis": "z", "root_rpy": [0.1, -0.2, 0.3]},
], ids=["default", "brace", "rotated-z-up"])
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
        return next(directory.parent.glob("*_description"))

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
    export("flat", "arm", graph, settings)
    # The collapsed assembly mesh differs from the individual part meshes.
    # Use its pre-bake instance frame and place the same parts there in CAD.
    flat = ET.parse(next((tmp_path / "flat/arm/urdf").glob("*.urdf"))).getroot()
    flat_poses = urdf_link_world_poses(flat)
    instance = flat_poses[arm.link_name]
    base = config.get("base", "Arm_link_tube_1")
    part = next(c for c in sub.components if c.link_name == base)
    offset = np.eye(4)
    offset[:3, 3] = part.world_matrix()[:3, 3]
    if config.get("up_axis") == "z":
        offset[:3, :3] = (Rotation.from_euler("x", -np.pi / 2)
                          * Rotation.from_euler("xyz", config["root_rpy"])).as_matrix()
    standalone = ET.parse(next((package / "urdf").glob("*.urdf"))).getroot()
    expected = _bounds_mm(standalone, share, instance @ offset)

    settings["packages"] = {arm.name: {"package": package.name, "prefix": "imp_"}}
    parent = export("mounted", "arm", graph, settings)
    shutil.copytree(parent, share / parent.name)
    entry = next((share / parent.name / "urdf").glob("*_control.urdf.xacro"))
    mounted = ET.fromstring(process_file(str(entry)).toxml())
    actual = _bounds_mm(mounted, share, np.eye(4), "imp_")
    offset_mm = np.linalg.norm(actual - expected, axis=1).max()
    print(f"{config}: maximum corner offset = {offset_mm:.9f} mm")
    assert offset_mm <= 0.001
    # Neither the parent's datum nor its next arm segment follows a change
    # of base inside the imported package.
    mounted_poses = urdf_link_world_poses(mounted)
    for name in ("Arm_link_2_Joint_Origin", "Arm_link_3__Arm_link_tube_1"):
        np.testing.assert_allclose(mounted_poses[name.lower()], flat_poses[name], atol=1e-6, rtol=0)
