"""ROS 2 names at the package boundary, using the official ROS arm."""
import shutil
from pathlib import Path
from xml.etree import ElementTree as ET

import pytest

from sw2robot.exporter.export import build
from sw2robot.exporter.ros_export import build_ros_description

ARM = Path(__file__).parent / "fixtures/ros_examples/ORIGINAL_3_DOF_ARM"


def arm(tmp_path, extra=""):
    source = shutil.copytree(ARM, tmp_path / ARM.name)
    with (source / f"{ARM.name}.joints.yaml").open("a", encoding="utf-8", newline="\n") as stream:
        stream.write("base: Arm_base-1\nsw2urdf_config: off\nno_expand: [Arm_link]\n" + extra)
    urdf = build(str(source), config_path=str(source / f"{ARM.name}.joints.yaml"))
    return source, Path(urdf).read_text(encoding="utf-8")


def export(source, text, **options):
    return dict(build_ros_description(
        str(source), ARM.name, pkg_name="arm_description", ros_version=2, urdf_text=text,
        ctx_fmt=(("visual", "obj"), ("collision", "stl")), **options))


def robot(files):
    return ET.fromstring(files["arm_description/urdf/arm_description.urdf"])


def test_positive_ros2_names(tmp_path):
    source, text = arm(tmp_path, """
link_names: {Arm_link_3: EndLink}
ports: [{parent: Arm_link_3, name: Probe, joint_name: Attach}]
""")
    assert 'name="EndLink"' in text and 'name="Probe"' in text
    files = export(source, text, combine_link_meshes=True, colors={"Arm_link_3": "#ff0000"})
    root = robot(files)
    for node in root.findall("link") + root.findall("joint"):
        assert node.get("name") == node.get("name").lower()
    assert root.find("joint[@name='attach']/parent").get("link") == "endlink"
    bend = next(j.get("name") for j in root.findall("joint") if j.find("child").get("link") == "endlink")
    for mesh in root.iter("mesh"):
        path = mesh.get("filename").removeprefix("package://")
        assert path == path.lower() and path in files
    assert b"mtllib endlink.mtl" in files["arm_description/meshes/endlink.obj"]
    assert b"Kd 1 0 0" in files["arm_description/meshes/endlink.mtl"]
    assert bend.encode() in next(data for path, data in files.items() if path.endswith("controllers.yaml"))


@pytest.mark.parametrize("example", [ARM.name, "3_DOF_ARM", "4_WHEELER"])
def test_ros2_material_names(tmp_path, example):
    if example == ARM.name:
        source, text = arm(tmp_path)
    else:
        source = shutil.copytree(ARM.parent / example, tmp_path / example)
        config = source / "test.yaml"
        config.write_text("sw2urdf_config: off\n", encoding="utf-8")
        text = Path(build(str(source), config_path=str(config))).read_text(encoding="utf-8")
    files = dict(build_ros_description(
        source, example, ros_version=2, urdf_text=text,
        ctx_fmt=(("visual", "obj"), ("collision", "stl"))))
    objects = {Path(p).with_suffix("") for p in files if p.endswith(".obj")}
    assert objects and objects == {Path(p).with_suffix("") for p in files if p.endswith(".mtl")}
    seen = set()
    for stem in sorted(objects):
        assert stem.as_posix() == stem.as_posix().lower()
        obj = files[stem.with_suffix(".obj").as_posix()].decode("utf-8").splitlines()
        mtl = files[stem.with_suffix(".mtl").as_posix()].decode("utf-8").splitlines()
        assert [s for s in obj if s.startswith("mtllib ")] == [f"mtllib {stem.name}.mtl"]
        names = [s.split(maxsplit=1)[1] for s in mtl if s.startswith("newmtl ")]
        assert names and names == [s.split(maxsplit=1)[1] for s in obj if s.startswith("usemtl ")]
        for name in names:
            assert name == name.lower()
            assert name not in seen
            seen.add(name)


def test_negative_keep_cad_case(tmp_path):
    source, text = arm(tmp_path)
    old = export(source, text, keep_cad_case=True)
    # The fixture's alpha 0.4980392 rounds to 127/255, or 50 percent.
    mtl = old["arm_description/meshes/Arm_base_1.mtl"]
    assert b"newmtl Arm_base_1_0000FF_a50" in mtl
    assert b"d 0.498039\n" in mtl
    assert robot(old).find("link[@name='Arm_link_3']") is not None
    lower = export(source, text)
    assert robot(lower).find("link[@name='arm_link_3']") is not None
    config = source / f"{ARM.name}.joints.yaml"
    with config.open("a", encoding="utf-8", newline="\n") as stream:
        stream.write("keep_cad_case: true\n")
    assert export(source, text) == old


def test_negative_lowercase_unchanged(tmp_path):
    source, text = arm(tmp_path)
    for path in (source / "meshes").glob("*.3dxml"):
        path.rename(path.with_name(path.name.lower()))
    lower = (text.replace("Arm_", "arm_").replace("Joint_Origin", "joint_origin")
             .replace("Origin_", "origin_"))
    expected = export(source, lower, keep_cad_case=True)
    for path, data in expected.items():
        if path.endswith((".obj", ".mtl")):
            expected[path] = b"".join(
                line.lower() if line.startswith((b"newmtl ", b"usemtl ")) else line
                for line in data.splitlines(keepends=True))
    assert export(source, lower) == expected


def test_abnormal_joint_and_mesh_collision(tmp_path, caplog):
    source, text = arm(tmp_path)
    root = ET.fromstring(text)
    driver, follower = [j for j in root.findall("joint") if j.get("type") != "fixed"][:2]
    driver.set("name", "Bend")
    follower.set("name", "bend")
    ET.SubElement(follower, "mimic", joint="Bend")
    # Separate directories let the two source files coexist on Windows.
    for link, stem in zip(root.findall("link[visual]"), ("Part", "part")):
        mesh = link.find("visual/geometry/mesh")
        src = source / "urdf" / mesh.get("filename")
        dest = source / "meshes" / link.get("name") / (stem + ".3dxml")
        dest.parent.mkdir()
        shutil.copyfile(src, dest)
        mesh.set("filename", "../" + dest.relative_to(source).as_posix())
    files = export(source, ET.tostring(root, encoding="unicode"))
    result = robot(files)
    assert result.find("joint[@name='bend']/mimic").get("joint") == "bend_2"
    assert result.find("joint[@name='bend_2']") is not None
    for stem in ("part", "part_2"):
        assert f"arm_description/meshes/{stem}.mtl" in files
        assert f"mtllib {stem}.mtl".encode() in files[f"arm_description/meshes/{stem}.obj"]
    assert "part_2.obj" in caplog.text and "bend_2" in caplog.text
    with pytest.raises(ValueError, match="keep_cad_case"):
        export(source, text, keep_cad_case="false")


def test_positive_mounted_arm(tmp_path, monkeypatch):
    from xacro import process_file, substitution_args

    from sw2robot.exporter.state import GraphState

    source, text = arm(tmp_path)
    graph = GraphState.load(source / "graph.json")
    tip = next(c for c in graph.components if c.name == "Arm_link-3")
    tip.color = [0, 0, 1, 1]
    graph.save(source / "graph.json")
    share = tmp_path / "share"
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(tmp_path))
    monkeypatch.setattr(substitution_args, "_eval_find", lambda package: str(share / package))
    marker = share / "ament_index/resource_index/packages/arm_description"
    marker.parent.mkdir(parents=True)
    marker.touch()
    for name, packages in (("arm", {}), ("parent", {
        tip.name: {"package": "arm_description", "prefix": "Tool_"},
    })):
        for path, data in build_ros_description(
            source, ARM.name, pkg_name=name + "_description", ros_version=2,
            urdf_text=text, packages=packages,
        ):
            target = share / path
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(data)
    entry = share / "parent_description/urdf/parent_description_control.urdf.xacro"
    root = ET.fromstring(process_file(str(entry)).toxml())
    links = [link.get("name") for link in root.findall("link")]
    assert len(set(links)) == len(links)
    for joint in root.findall("joint"):
        for end in ("parent", "child"):
            assert joint.find(end).get("link") in links
    color = root.find("link[@name='tool_arm_link_3']/visual/material/color")
    assert list(map(float, color.get("rgba").split())) == [0, 0, 1, 1]


@pytest.mark.parametrize("reverse", [False, True])
def test_abnormal_case_collision(tmp_path, caplog, reverse):
    source, text = arm(tmp_path)
    root = ET.fromstring(text)
    mapping = dict(zip([link.get("name") for link in root.findall("link")],
                       ["Ärm", "ärm", "ärm_2", "手"]))
    for node in root.iter():
        attr = "name" if node.tag == "link" else "link"
        if node.get(attr) in mapping:
            node.set(attr, mapping[node.get(attr)])
    if reverse:
        root[:] = reversed(root[:])
    files = export(source, ET.tostring(root, encoding="unicode"))
    result = robot(files)
    expected = {link.get("name").lower() for link in root.findall("link")} | {"ärm_3"}
    assert len(expected) == len(root.findall("link"))
    assert {link.get("name") for link in result.findall("link")} == expected
    assert "Ärm" in caplog.text and "ärm_3" in caplog.text
    for joint in root.findall("joint"):
        out = result.find(f"joint[@name='{joint.get('name').lower()}']")
        for end in ("parent", "child"):
            old = joint.find(end).get("link")
            assert out.find(end).get("link") == ("ärm_3" if old == "Ärm" else old.lower())
