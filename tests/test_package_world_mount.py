"""Compare a mounted ROS 2 package with its standalone assembly geometry."""

import shutil
import sys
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


def _bounds_mm(robot, share, prefix="", frame=None):
    poses = urdf_link_world_poses(robot)
    vertices = []
    for link in robot.findall("link"):
        name = link.get("name")
        if not name.startswith(prefix):
            continue
        for visual in link.findall("visual"):
            uri = visual.find("geometry/mesh").get("filename")
            mesh = trimesh.load(share / uri.removeprefix("package://"), force="mesh")
            pose = poses[name] @ urdf_origin_matrix(visual.find("origin"))
            mesh.apply_transform(np.linalg.solve(frame, pose) if frame is not None else pose)
            vertices.append(mesh.vertices)
    points = np.vstack(vertices)
    return np.array([points.min(axis=0), points.max(axis=0)]) * 1000


@pytest.mark.parametrize("base", [None, "Arm_brace_1"])
def test_mounted_world_link_preserves_arm_geometry(tmp_path, monkeypatch, base):
    def export(case, name, graph, config):
        directory = tmp_path / case / name
        shutil.copytree(ARM / "meshes", directory / "meshes")
        for source in ARM.glob("*.3dxml"):
            shutil.copy(source, directory)
        graph.save(directory / "graph.json")
        path = directory / f"{name}.joints.yaml"
        path.write_text(yaml.safe_dump(config), encoding="utf-8")
        monkeypatch.setattr(sys, "argv", ["build", str(directory), "--config", str(path),
                                          "--ros2", "--visual-format", "obj"])
        build.main()
        return next(directory.parent.rglob("*_description"))

    graph = GraphState.load(ARM / "graph.json")
    instance = next(c for c in graph.components if c.name == "Arm_link-2")
    sub = graph.subassemblies[instance.part_path]
    child = GraphState(robot_name="arm_link", source_assembly="Arm_link.SLDASM", **sub.model_dump())
    share = tmp_path / "share"
    monkeypatch.setattr(substitution_args, "_eval_find", lambda pkg: str(share / pkg))
    settings = {"world_link": True}
    if base:
        settings["base"] = base
    package = export("child", "arm_link", child, settings)
    shutil.copytree(package, share / package.name)
    index = share / "ament_index/resource_index/packages"
    index.mkdir(parents=True)
    (index / package.name).touch()
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(tmp_path))

    for edge in graph.edges:
        edge.force_fixed = True
    config = {"sw2urdf_config": "off", "no_expand": [instance.name]}
    robot = ET.parse(next((package / "urdf").glob("*.urdf"))).getroot()
    expected = _bounds_mm(robot, share)

    config["packages"] = {instance.name: {"package": package.name, "prefix": "imp_"}}
    parent = export("parent", "arm", graph, config)
    installed = shutil.copytree(parent, share / parent.name)
    entry = next((installed / "urdf").glob("*_control.urdf.xacro"))
    mounted = ET.fromstring(process_file(str(entry)).toxml())
    # The collapsed parent mesh is a separate tessellation. Compare the same
    # child meshes in the assembly frame on both sides of the mount instead.
    boundary = next(j for j in mounted.findall("joint")
                    if j.find("child").get("link").startswith("imp_")
                    and not j.find("parent").get("link").startswith("imp_"))
    frame = urdf_link_world_poses(mounted)[boundary.find("child").get("link")]
    # This parent exports CAD Y up as URDF Z up.
    cad_to_urdf = np.array([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1]])
    np.testing.assert_allclose(urdf_origin_matrix(boundary.find("origin")),
                               cad_to_urdf @ instance.world_matrix(), atol=1e-7, rtol=0)
    actual = _bounds_mm(mounted, share, "imp_", frame)
    error_mm = np.linalg.norm(actual - expected, axis=1).max()
    print(f"Maximum assembly bounds error: {error_mm:.9f} mm")
    assert error_mm <= 0.001
