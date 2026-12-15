"""Compare actual expanded ROS 2 visuals against flat OBJ materials."""
import shutil
from pathlib import Path
from xml.etree import ElementTree as ET

import pytest
from xacro import process_file, substitution_args

from sw2robot.exporter.model import build_model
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
    entry = _export(folder, name, share, packages) / "jefy_description_control.urdf.xacro"
    robot = ET.fromstring(process_file(str(entry)).toxml())
    assert child.find("link[@name='arm_2']/visual") is None
    for prefix in ("plain_", "blue_"):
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
                    for rgba in actual:
                        assert rgba[:3] == pytest.approx(expected[0][:3], abs=1 / 255)
                        assert rgba[3] == pytest.approx(alpha, abs=1 / 255)
                count += 1
        assert count >= 2
        print(prefix, count, "visuals", alpha, expected)
