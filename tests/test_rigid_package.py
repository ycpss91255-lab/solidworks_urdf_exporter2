"""A rigid mechanism imported by a ROS 2 package, with a concentric mounting pin."""
import xml.etree.ElementTree as ET

import pytest
import trimesh
import yaml
from test_loop_mimic import _comp, _crank_rocker, _graph, _hinge_z

from sw2robot.exporter.cad_motion import apply_locks, inventory, read_overrides
from sw2robot.exporter.export import build
from sw2robot.exporter.mate_relation import LOOSE, RIGID, mate_records, mate_relation
from sw2robot.exporter.state import SubGraph


@pytest.fixture
def assembly():
    mechanism = _crank_rocker()
    module = _comp("module", fixed=True)
    module.solving = "rigid"
    module.part_path = "module.SLDASM"
    module.is_subassembly = True
    mount = _hinge_z("module", "pin", [0, 0, 0])
    mount.types = ["CONCENTRIC"]
    mount.mates = mount.mates[:1]
    mount.mates[0].lock_rotation = True
    graph = _graph([module, _comp("pin")], [mount], ["module"])
    graph.robot_name = "parent"
    graph.subassemblies = {module.part_path: SubGraph(
        components=mechanism.components, edges=mechanism.edges, ground=mechanism.ground)}
    return graph


def test_positive_parent_package_keeps_rigid_module(tmp_path, assembly):
    folder = tmp_path / "parent"
    (folder / "meshes").mkdir(parents=True)
    sub, = assembly.subassemblies.values()
    for part in [*assembly.components, *sub.components]:
        part.mesh_file = f"meshes/{part.link_name}.stl"
        trimesh.creation.box((0.01, 0.01, 0.01)).export(folder / part.mesh_file)
    assembly.save(str(folder / "graph.json"))
    cfg = folder / "parent.joints.yaml"
    cfg.write_text(yaml.safe_dump({
        "world_link": True, "world_link_name": "base_link", "root_link_name": "module",
        "packages": {"module": {"package": "module_description", "prefix": "unit_"}}}),
        encoding="utf-8")
    build(str(folder), config_path=str(cfg), ros_pkg=True, ros_version=2,
          visual_format="obj", collision_format="obj")
    files = list((tmp_path / "parent_description/urdf").glob("*.xacro"))
    assert files
    assert any("module_description" in ET.tostring(ET.parse(f).getroot(), encoding="unicode")
               for f in files)


@pytest.mark.parametrize("override, expected", [
    pytest.param(True, RIGID, id="positive-lock"),
    pytest.param(False, LOOSE, id="negative-unlock"),
])
def test_mount_override_controls_axial_freedom(assembly, override, expected):
    # The assembly solver consumes the free-motion basis even when the local
    # joint classifier calls an axial slide along a fastener fixed.
    level = apply_locks(assembly, "", {'["","module","pin",1]': override})
    edge, = level.edges
    relation = mate_relation({"types": edge.types, "axis": None,
                              "mates": mate_records(edge.mates, lock_rotation=True)})
    assert relation.dof == expected


def test_editor_defaults_follow_recorded_motion(assembly):
    rows = inventory(assembly, read_overrides({}))
    assert rows["solving"][0]["effective"] == "rigid"
    assert rows["lock_rotation"][0]["effective"] is True
