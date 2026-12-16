"""ROS 2 names at the package boundary, using the bundled fingertip."""
import shutil
from pathlib import Path
from xml.etree import ElementTree as ET

import pytest

from sw2robot.exporter.export import build
from sw2robot.exporter.ros_export import build_ros_description


def fingertip(tmp_path, extra=""):
    source = shutil.copytree("examples/fingertip", tmp_path / "fingertip")
    with (source / "fingertip.joints.yaml").open("a", encoding="utf-8", newline="\n") as stream:
        stream.write("\n" + extra)
    urdf = build(str(source), config_path=str(source / "fingertip.joints.yaml"))
    return source, Path(urdf).read_text(encoding="utf-8")


def export(source, text, **options):
    return dict(build_ros_description(
        str(source), "fingertip", ros_version=2, urdf_text=text,
        ctx_fmt=(("visual", "obj"), ("collision", "stl")), **options))


def robot(files):
    return ET.fromstring(files["fingertip_description/urdf/fingertip_description.urdf"])


def test_positive_ros2_names(tmp_path):
    source, text = fingertip(tmp_path, """
link_names: {fingertip_back_1: FingerTip}
joint_names: {fingertip_front_2__fingertip_back_1: Bend}
ports: [{parent: fingertip_back_1, name: Probe, joint_name: Attach}]
""")
    assert 'name="FingerTip"' in text and 'name="Probe"' in text
    files = export(source, text, combine_link_meshes=True, colors={"fingertip_back_1": "#ff0000"})
    root = robot(files)
    for node in root.findall("link") + root.findall("joint"):
        assert node.get("name") == node.get("name").lower()
    assert root.find("joint[@name='attach']/parent").get("link") == "fingertip"
    assert root.find("joint[@name='bend']/child").get("link") == "fingertip"
    for mesh in root.iter("mesh"):
        path = mesh.get("filename").removeprefix("package://")
        assert path == path.lower() and path in files
    assert b"mtllib fingertip.mtl" in files["fingertip_description/meshes/fingertip.obj"]
    assert b"bend" in next(data for path, data in files.items() if path.endswith("controllers.yaml"))


def test_negative_lowercase_unchanged(tmp_path):
    source, text = fingertip(tmp_path)
    assert export(source, text) == export(source, text, keep_cad_case=True)


@pytest.mark.parametrize("reverse", [False, True])
def test_abnormal_case_collision(tmp_path, caplog, reverse):
    source, text = fingertip(tmp_path)
    root = ET.fromstring(text)
    mapping = dict(zip([link.get("name") for link in root.findall("link")],
                       ["Ärm", "ärm", "ärm_2"]))
    for node in root.iter():
        attr = "name" if node.tag == "link" else "link"
        if node.get(attr) in mapping:
            node.set(attr, mapping[node.get(attr)])
    if reverse:
        root[:] = reversed(root[:])
    files = export(source, ET.tostring(root, encoding="unicode"))
    result = robot(files)
    assert {link.get("name") for link in result.findall("link")} == {"ärm", "ärm_2", "ärm_3"}
    assert "Ärm" in caplog.text and "ärm_3" in caplog.text
    for joint in root.findall("joint"):
        out = result.find(f"joint[@name='{joint.get('name').lower()}']")
        for end in ("parent", "child"):
            old = joint.find(end).get("link")
            assert out.find(end).get("link") == ("ärm_3" if old == "Ärm" else old)
