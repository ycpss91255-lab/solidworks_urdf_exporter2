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


@pytest.mark.parametrize("sourced", [True, False])
@pytest.mark.parametrize("base,world", [
    (None, "world"), ("Arm_brace_1", "world"), (None, "base_link"),
])
def test_mounted_world_link_preserves_arm_geometry(tmp_path, monkeypatch, base, world, sourced):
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
    if world == "base_link":
        settings.update(world_link_name=world, root_link_name="arm_base")
    if base:
        settings["base"] = base
    package = export("child", "arm_link", child, settings)
    shutil.copytree(package, share / package.name)
    index = share / "ament_index/resource_index/packages"
    index.mkdir(parents=True)
    (index / package.name).touch()
    if sourced:
        monkeypatch.setenv("AMENT_PREFIX_PATH", str(tmp_path))
    else:
        monkeypatch.delenv("AMENT_PREFIX_PATH", raising=False)

    for edge in graph.edges:
        edge.force_fixed = True
    config = {"sw2urdf_config": "off", "no_expand": [instance.name]}
    robot = ET.parse(next((package / "urdf").glob("*.urdf"))).getroot()
    expected = _bounds_mm(robot, share)
    flat = export("flat", "arm", graph, config)
    flat_poses = urdf_link_world_poses(ET.parse(next((flat / "urdf").glob("*.urdf"))).getroot())

    config["packages"] = {instance.name: {"package": package.name, "prefix": "imp_"}}
    parent = export("parent", "arm", graph, config)
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(tmp_path))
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

    poses = urdf_link_world_poses(mounted)
    common = flat_poses.keys() & poses.keys()
    assert any(name.startswith("arm_link_3__") for name in common)
    drift = max(np.linalg.norm(poses[n][:3, 3] - flat_poses[n][:3, 3]) for n in common) * 1000
    print(f"Maximum parent link displacement: {drift:.9f} mm")
    assert drift <= 0.001
    for name in common:
        np.testing.assert_allclose(poses[name][:3, :3], flat_poses[name][:3, :3], atol=1e-7, rtol=0)

    if not base and world == "world":
        standalone = next((package / "urdf").glob("*_control.urdf.xacro"))
        for model in (robot, ET.fromstring(process_file(str(standalone)).toxml())):
            xyz_mm = urdf_link_world_poses(model)["base_link"][:3, 3] * 1000
            # Original fixed-link recentering of the standalone arm.
            np.testing.assert_allclose(xyz_mm, [0.000312, 79.375240, 0.000122], atol=0.001, rtol=0)
