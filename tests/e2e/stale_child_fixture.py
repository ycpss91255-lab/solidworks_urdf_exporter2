"""Prepare a Jefy editor fixture with a copied, out-of-date ROS installation."""
import shutil
import sys
from pathlib import Path

from sw2robot.exporter.ros_export import (
    save_ros_package_destination,
    write_ros_description_package,
)
from sw2robot.exporter.state import GraphState

root = Path(sys.argv[1])
parent = root / "jefy"
shutil.copytree("examples/jefy", parent)
graph = GraphState.load(parent / "graph.json")
name = "leg_left_krs-1"
component = next(part for part in graph.components if part.name == name)
child = root / "child"
child.mkdir()
GraphState.model_validate(
    {**graph.subassemblies[component.part_path].model_dump(),
     "robot_name": "child", "source_assembly": component.part_path,
     "subassemblies": graph.subassemblies}
).save(child / "graph.json")
destination = root / "src"
save_ros_package_destination(child, destination)
package = "jefy_child_description"
urdf = '<robot name="child"><link name="base_link">{}</link></robot>'
options = {"ros_version": 2, "package_revision": True, "pkg_name": package}
exported = write_ros_description_package(
    child, "child", destination, urdf_text=urdf.format(""), **options)
share = root / "install/share"
marker = share / "ament_index/resource_index/packages" / package
marker.parent.mkdir(parents=True)
marker.touch()
shutil.copytree(exported, share / package)
visual = '<visual><geometry><sphere radius="0.02"/></geometry></visual>'
write_ros_description_package(
    child, "child", destination, urdf_text=urdf.format(visual), **options)
with (parent / "jefy.joints.yaml").open("a", encoding="utf-8") as config:
    config.write(f"\npackages: {{{name}: {{package: {package}, work_dir: ../child}}}}\n")
