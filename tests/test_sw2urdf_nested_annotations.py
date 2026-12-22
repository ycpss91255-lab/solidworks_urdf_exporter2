"""A component's own SW2URDF annotation reused by its parent (#18).

A sub-assembly or part annotated once with the add-in -- its own links,
joints, coordinate systems and a ``mount_link`` datum -- is expanded in
place when any parent assembly is built, without annotating it again there:

- its links and joints keep their frames and axes, composed with the
  instance's world matrix, and are prefixed per instance;
- its root link hangs from the parent link at the mount datum;
- whatever the parent itself annotates wins over the child's annotation.
"""

from itertools import product
from pathlib import Path

import numpy as np
import pytest
from test_sw2urdf_nested_links import _comp, _pids

from sw2robot.exporter.model import build_model
from sw2robot.exporter.state import (
    CoordinateSystemState,
    GraphState,
    SubGraph,
)

_NS = ('xmlns:z="http://schemas.microsoft.com/2003/10/Serialization/" '
       'xmlns:i="http://www.w3.org/2001/XMLSchema-instance"')

SLIDER = r"C:\cad\slider_module.SLDASM"
SENSOR = r"C:\cad\range_sensor.SLDPRT"


def _pose(xyz, yaw=0.0):
    mat = np.eye(4)
    c, s = np.cos(yaw), np.sin(yaw)
    mat[:3, :3] = [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
    mat[:3, 3] = np.asarray(xyz, float)
    return mat


def _flat(mat):
    return [float(v) for v in np.asarray(mat, float).flatten()]


def _coord(name, xyz):
    return CoordinateSystemState(name=name, document_from_frame=_flat(_pose(xyz)))


def _link(name, pids, children=(), joint=None, root=True):
    """One <Link> of the add-in's payload.

    ``joint`` is ``(name, type, coordsys_name, axis_xyz)``; a root may carry
    one too (its coordinate system is the root link's frame).
    """
    joint_xml = ""
    if joint:
        jname, jtype, coordsys, axis = joint
        axis_xml = ""
        if axis is not None:
            doubles = "".join(f"<double>{float(v)}</double>" for v in axis)
            axis_xml = f'''<URDFElement i:type="Axis">
            <Attributes><Attribute><AttributeType>xyz</AttributeType>
            <Value i:type="ArrayOfdouble">{doubles}</Value></Attribute></Attributes>
          </URDFElement>'''
        joint_xml = f'''<URDFElement i:type="Joint">
          <Attributes>
            <Attribute z:Id="{name}1"><AttributeType>name</AttributeType><Value>{jname}</Value></Attribute>
            <Attribute z:Id="{name}2"><AttributeType>type</AttributeType><Value>{jtype}</Value></Attribute>
          </Attributes>
          <ChildElements>{axis_xml}</ChildElements>
          <ElementName>joint</ElementName>
          <AxisName></AxisName>
          <CoordinateSystemName>{coordsys or ""}</CoordinateSystemName>
          <NameAttribute z:Ref="{name}1"/>
          <TypeAttribute z:Ref="{name}2"/>
        </URDFElement>'''
    kids = "".join(children)
    return f'''<Link{" " + _NS if root else ""}>
  <Attributes>
    <Attribute><AttributeType>name</AttributeType><Value>{name}</Value></Attribute>
  </Attributes>
  <ChildElements>{joint_xml}</ChildElements>
  <ElementName>link</ElementName>
  <Children>{kids}</Children>
  <SWComponentPIDs><base64Binary>{_pids(*pids)}</base64Binary></SWComponentPIDs>
</Link>'''


def _slider_payload():
    """The slider module's own annotation, in the slider document: a platform
    with one wheel turning about the slider's Y axis."""
    return _link("slider_base", ["platform-1@slider_module"], children=[
        _link("wheel", ["wheel-1@slider_module"], root=False,
              joint=("wheel_joint", "continuous", "wheel_frame",
                     [0.0, 1.0, 0.0])),
    ])


def _slider_subgraph():
    return SubGraph(
        components=[_comp("platform-1", [0.0, 0.0, 0.0]),
                    _comp("wheel-1", [0.1, 0.0, 0.05])],
        ground=["platform-1"],
        coordinate_systems=[_coord("mount_link_1", [0.0, 0.0, -0.02]),
                            _coord("wheel_frame", [0.1, 0.0, 0.05])],
        sw2urdf_config_xml=_slider_payload())


SLIDER_1 = _pose([1.0, 0.0, 0.0])
SLIDER_2 = _pose([2.0, 0.0, 0.0], yaw=np.pi / 2)


def _graph(parent_xml):
    """A base plate with the same annotated slider module placed twice; the
    second instance is turned 90 degrees about Z."""
    graph = GraphState(
        robot_name="line", source_assembly="line.SLDASM",
        components=[_comp("base-1", [0.0, 0.0, 0.0])],
        ground=["base-1"],
        sw2urdf_config_xml=parent_xml)
    for name, pose in (("slider_group-1", SLIDER_1), ("slider_group-2", SLIDER_2)):
        comp = _comp(name, [0.0, 0.0, 0.0], SLIDER, sub=True)
        comp.world = _flat(pose)
        graph.components.append(comp)
    graph.subassemblies = {SLIDER: _slider_subgraph()}
    return graph


def _parent_payload(*children):
    return _link("base_link", ["base-1@line"], children=list(children))


def _build(graph, **options):
    return build_model(graph, config={"sw2urdf_config": "require",
                                      "up_axis": "y", **options})


def _joints(model):
    return {j.name: j for j in model.joints}


def _link_of(model):
    return {c.name: c.link_name for c in model.components}


def test_auto_reuses_nested_annotations_without_a_parent_payload():
    model = build_model(_graph(None), config={"sw2urdf_config": "auto"})
    link_of = _link_of(model)
    assert link_of["base-1"] == "base_link"
    assert link_of["slider_group-1/wheel-1"] == "slider_group_1__wheel"
    assert _joints(model)["slider_group_1__mount_joint"].parent == "base_link"


def test_variant_auto_preserves_nested_payload_motion():
    from sw2robot.exporter.variant import build_variant

    graph = _graph(None)
    config = {"sw2urdf_config": "auto", "variants": {"modules": {
        "default": "auto", "subassemblies": {"slider_group-2": "no_expand"}}}}
    model, plan = build_variant(graph, config, "modules")
    rows = {row["name"]: row for row in plan.rows}
    assert not rows["slider_group-1"]["collapsed"]
    assert rows["slider_group-2"]["collapsed"]
    assert [joint.jtype for joint in model.joints if joint.jtype != "fixed"] == ["continuous"]


def test_compat_requires_a_parent_payload_even_with_nested_annotations():
    with pytest.raises(RuntimeError, match="embedded configuration payload in the parent assembly"):
        build_model(_graph(None), config={"sw2urdf_config": "sw2urdf_compat"})


@pytest.mark.parametrize("parent_xml", [_parent_payload(), None],
                         ids=["annotated-parent", "unannotated-parent"])
def test_each_instance_gets_its_own_prefixed_links(parent_xml):
    model = _build(_graph(parent_xml))
    link_of = _link_of(model)
    assert link_of["slider_group-1/platform-1"] == "slider_group_1__slider_base"
    assert link_of["slider_group-1/wheel-1"] == "slider_group_1__wheel"
    assert link_of["slider_group-2/platform-1"] == "slider_group_2__slider_base"
    assert link_of["slider_group-2/wheel-1"] == "slider_group_2__wheel"
    assert link_of["base-1"] == "base_link"


@pytest.mark.parametrize("parent_xml", [_parent_payload(), None],
                         ids=["annotated-parent", "unannotated-parent"])
def test_child_root_hangs_from_the_parent_at_its_mount_datum(parent_xml):
    joints = _joints(_build(_graph(parent_xml)))
    for inst, pose in (("slider_group_1", SLIDER_1), ("slider_group_2", SLIDER_2)):
        mount = joints[f"{inst}__mount_joint"]
        assert (mount.parent, mount.child, mount.jtype) == (
            "base_link", f"{inst}__slider_base", "fixed")
        expected = pose @ _pose([0.0, 0.0, -0.02])
        np.testing.assert_allclose(mount.xyz, expected[:3, 3], atol=1e-9)
    np.testing.assert_allclose(joints["slider_group_2__mount_joint"].rpy,
                               [0.0, 0.0, np.pi / 2], atol=1e-9)


@pytest.mark.parametrize("parent_xml", [_parent_payload(), None],
                         ids=["annotated-parent", "unannotated-parent"])
def test_child_joints_keep_their_frames_and_axes_per_instance(parent_xml):
    joints = _joints(_build(_graph(parent_xml)))
    for inst in ("slider_group_1", "slider_group_2"):
        wheel = joints[f"{inst}__wheel_joint"]
        assert (wheel.parent, wheel.child, wheel.jtype) == (
            f"{inst}__slider_base", f"{inst}__wheel", "continuous")
        # the wheel frame relative to the mount frame is the same in every
        # instance, however the instance is turned
        np.testing.assert_allclose(wheel.xyz, [0.1, 0.0, 0.07], atol=1e-9)
        np.testing.assert_allclose(wheel.rpy, [0.0, 0.0, 0.0], atol=1e-9)
        np.testing.assert_allclose(wheel.axis, [0.0, 1.0, 0.0], atol=1e-9)


def test_the_parent_annotation_wins_inside_an_instance_it_decomposes():
    # the parent names a part inside slider_group-1 itself: slider_group-1's own
    # annotation is not used, slider_group-2's still is
    parent = _parent_payload(
        _link("my_platform", ["slider_group-1@line/platform-1@slider_module"],
              root=False, joint=("my_platform_joint", "fixed", None, None),
              children=[_link("my_wheel", ["slider_group-1@line/wheel-1@slider_module"],
                              root=False,
                              joint=("my_wheel_joint", "fixed", None, None))]))
    model = _build(_graph(parent))
    link_of = _link_of(model)
    assert link_of["slider_group-1/platform-1"] == "my_platform"
    assert link_of["slider_group-1/wheel-1"] == "my_wheel"
    assert link_of["slider_group-2/wheel-1"] == "slider_group_2__wheel"
    names = set(_joints(model))
    assert not {n for n in names if n.startswith("slider_group_1__")}
    assert {"slider_group_2__mount_joint", "slider_group_2__wheel_joint"} <= names


def test_a_parent_link_holding_the_instance_whole_takes_its_root():
    # the parent's link names slider_group-1 whole: that link IS the slider's root
    # link -- its name and joint win, the slider's wheel hangs from it
    parent = _parent_payload(
        _link("slider_a", ["slider_group-1@line"], root=False,
              joint=("slider_a_joint", "fixed", None, None)))
    model = _build(_graph(parent))
    link_of = _link_of(model)
    assert link_of["slider_group-1/platform-1"] == "slider_a"
    assert link_of["slider_group-1/wheel-1"] == "slider_group_1__wheel"
    joints = _joints(model)
    assert "slider_group_1__mount_joint" not in joints
    assert (joints["slider_a_joint"].parent,
            joints["slider_a_joint"].child) == ("base_link", "slider_a")
    assert joints["slider_group_1__wheel_joint"].parent == "slider_a"
    assert "slider_group_1__slider_base" not in set(link_of.values())


def test_a_part_annotation_with_a_sensing_frame_is_reused():
    # a part annotated in its own document: the root link is the part
    # itself (no component PID), a component-less child is its output port
    part_xml = _link("sensor_body", [], children=[
        _link("scan", [], root=False,
              joint=("scan_joint", "fixed", "sensing_link_1", None))])
    graph = _graph(_parent_payload())
    graph.subassemblies = {}
    graph.components = [graph.components[0]]
    sensor = _comp("sensor-1", [0.0, 0.0, 0.0], SENSOR)
    sensor.world = _flat(_pose([0.3, 0.0, 0.2], yaw=np.pi))
    graph.components.append(sensor)
    graph.part_coordinate_systems = {SENSOR: [
        _coord("mount_link_1", [0.0, 0.0, -0.01]),
        _coord("sensing_link_1", [0.02, 0.0, 0.03])]}
    graph.part_sw2urdf_config_xml = {SENSOR: part_xml}
    model = _build(graph)
    assert _link_of(model)["sensor-1"] == "sensor_1__sensor_body"
    mount = _joints(model)["sensor_1__mount_joint"]
    assert (mount.parent, mount.child) == ("base_link", "sensor_1__sensor_body")
    np.testing.assert_allclose(mount.xyz, [0.3, 0.0, 0.19], atol=1e-9)
    port = next(p for p in model.ports if p.name == "sensor_1__scan")
    assert port.parent_link == "sensor_1__sensor_body"
    # the sensing frame relative to the mount frame, as drawn in the part
    np.testing.assert_allclose(port.xyz, [0.02, 0.0, 0.04], atol=1e-9)



def test_child_without_mount_datum_attaches_at_the_instance_origin():
    graph = _graph(None)
    sub = graph.subassemblies[SLIDER]
    sub.coordinate_systems = [_coord("wheel_frame", [0.1, 0.0, 0.05])]
    # The authored root's main component does not sit on the instance origin.
    sub.components[0].world = _flat(_pose([0.1, 0.2, 0.3]))
    mount = _joints(_build(graph))["slider_group_2__mount_joint"]
    np.testing.assert_allclose(mount.xyz, SLIDER_2[:3, 3], atol=1e-9)
    np.testing.assert_allclose(mount.rpy, [0.0, 0.0, np.pi / 2], atol=1e-9)


_XACRO_NS = {"x": "http://ros.org/wiki/xacro"}
_ROS_URDF_DIR = "line_description/urdf/"


def _ros2_package(tmp_path, graph, **options):
    from sw2robot.exporter.ros_export import build_ros_description
    from sw2robot.exporter.urdf_writer import write_urdf

    graph.save(tmp_path / "graph.json")
    urdf = tmp_path / "urdf" / "line.urdf"
    write_urdf(_build(graph, **options), str(urdf))
    return dict(build_ros_description(tmp_path, "line", ros_version=2))


def test_ros2_package_reuses_annotated_subassembly_macro(tmp_path):
    from xml.etree import ElementTree as ET

    import trimesh

    graph = _graph(_parent_payload())
    meshes = tmp_path / "meshes"
    meshes.mkdir()
    trimesh.creation.box(extents=[0.05, 0.05, 0.05]).export(meshes / "module.stl")
    graph.subassemblies[SLIDER].components[0].mesh_file = "meshes/module.stl"
    files = _ros2_package(tmp_path, graph)
    directory, ns = _ROS_URDF_DIR, _XACRO_NS
    module = ET.fromstring(files[directory + "slider_module.urdf.xacro"])
    macro = module.find("x:macro", ns)
    assert macro.attrib == {"name": "slider_module", "params": "parent prefix *origin"}
    assert {link.get("name") for link in macro.findall("link")} == {
        "${prefix}slider_base", "${prefix}wheel",
    }
    mesh = macro.find(".//visual/geometry/mesh").get("filename")
    assert mesh.removeprefix("package://") in files
    mount = macro.find("joint[@name='${prefix}mount_joint']")
    assert mount.find("parent").get("link") == "${parent}"
    assert mount.find("x:insert_block", ns).attrib == {"name": "origin"}
    parent = ET.fromstring(files[directory + "line_description.urdf.xacro"])
    assert parent.find("x:include", ns).get("filename") == "slider_module.urdf.xacro"
    robot = parent.find("x:macro", ns)
    assert {link.get("name") for link in robot.findall("link")} == {
        "${prefix}base_link",
        "${prefix}slider_group_1__slider_base_mount_link_1", "${prefix}slider_group_1__slider_base_wheel_frame",
        "${prefix}slider_group_2__slider_base_mount_link_1", "${prefix}slider_group_2__slider_base_wheel_frame",
    }
    calls = robot.findall("x:slider_module", ns)
    assert [call.get("prefix") for call in calls] == [
        "${prefix}slider_group_1__", "${prefix}slider_group_2__",
    ]
    assert all(call.get("parent") == "${prefix}base_link" for call in calls)
    (tmp_path / "line_description.urdf.xacro").write_bytes(
        files[directory + "line_description.urdf.xacro"])
    (tmp_path / "slider_module.urdf.xacro").write_bytes(files[directory + "slider_module.urdf.xacro"])
    expanded = _expand_xacro(tmp_path / "mounts.xacro", """
        <robot name="line" xmlns:xacro="http://ros.org/wiki/xacro">
          <xacro:include filename="line_description.urdf.xacro"/>
          <link name="world"/><xacro:line_description/>
        </robot>
    """)
    origins = [expanded.find(f"joint[@name='slider_group_{i}__mount_joint']/origin") for i in (1, 2)]
    np.testing.assert_allclose(
        np.array([origin.get("xyz").split() for origin in origins], float),
        [[1, 0, -0.02], [2, 0, -0.02]], atol=1e-8,
    )


def test_ros2_parent_annotation_stays_in_parent_macro(tmp_path):
    from xml.etree import ElementTree as ET

    parent = _parent_payload(_link(
        "my_platform", ["slider_group-1@line/platform-1@slider_module"], root=False,
        joint=("my_platform_joint", "fixed", None, None),
    ))
    files = _ros2_package(tmp_path, _graph(parent))
    root = ET.fromstring(files[_ROS_URDF_DIR + "line_description.urdf.xacro"])
    macro = root.find("x:macro", _XACRO_NS)
    assert macro.find("link[@name='${prefix}my_platform']") is not None
    assert macro.find("joint[@name='${prefix}my_platform_joint']") is not None
    calls = macro.findall("x:slider_module", _XACRO_NS)
    assert [call.get("prefix") for call in calls] == ["${prefix}slider_group_2__"]


def test_ros2_module_can_attach_to_a_parent_link_with_the_module_prefix(tmp_path):
    from xml.etree import ElementTree as ET

    payload = _link("slider_group_1__host", ["base-1@line"])
    files = _ros2_package(tmp_path, _graph(payload), root_link_name="")
    module = ET.fromstring(files[_ROS_URDF_DIR + "slider_module.urdf.xacro"])
    mount = module.find("x:macro/joint[@name='${prefix}mount_joint']", _XACRO_NS)
    assert mount.find("parent").get("link") == "${parent}"
    parent = ET.fromstring(files[_ROS_URDF_DIR + "line_description.urdf.xacro"])
    call = parent.find("x:macro/x:slider_module[@prefix='${prefix}slider_group_1__']", _XACRO_NS)
    assert call.get("parent") == "${prefix}slider_group_1__host"


def _expand_xacro(path, text):
    import xacro
    from lxml import etree

    path.write_text(text, encoding="utf-8")
    return etree.fromstring(xacro.process_file(str(path)).toxml().encode("utf-8"))


def _assert_joint_origin(actual, expected):
    from sw2robot.exporter.geometry import urdf_origin_matrix

    np.testing.assert_allclose(
        urdf_origin_matrix(actual.find("origin")),
        urdf_origin_matrix(expected.find("origin")),
        atol=1e-10,
    )


def test_ros2_subassembly_xacro_expands_to_packaged_urdf(tmp_path):
    from lxml import etree

    files = _ros2_package(tmp_path, _graph(_parent_payload()))
    for name, contents in files.items():
        if name.startswith(_ROS_URDF_DIR):
            path = tmp_path / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(contents)
    urdf_dir = tmp_path / _ROS_URDF_DIR
    packaged = etree.parse(str(urdf_dir / "line_description.urdf")).getroot()
    expanded = _expand_xacro(urdf_dir / "robot.xacro", """
        <robot name="robot" xmlns:xacro="http://ros.org/wiki/xacro">
          <xacro:include filename="line_description.urdf.xacro"/>
          <link name="world"/>
          <xacro:line_description parent_link="world" prefix="test__"/>
        </robot>
    """)
    assert {link.get("name") for link in expanded.findall("link")} == {
        "world", *("test__" + link.get("name") for link in packaged.findall("link")),
    }
    joints = {joint.get("name"): joint for joint in expanded.findall("joint")}
    connector = joints.pop("world_to_test__base_link_joint")
    assert connector.find("parent").get("link") == "world"
    assert set(joints) == {"test__" + joint.get("name") for joint in packaged.findall("joint")}
    for expected in packaged.findall("joint"):
        actual = joints["test__" + expected.get("name")]
        assert actual.get("type") == expected.get("type")
        for end in ("parent", "child"):
            assert actual.find(end).get("link") == "test__" + expected.find(end).get("link")
        _assert_joint_origin(actual, expected)

    standalone = _expand_xacro(urdf_dir / "standalone.xacro", """
        <robot name="standalone" xmlns:xacro="http://ros.org/wiki/xacro">
          <xacro:include filename="slider_module.urdf.xacro"/>
          <link name="other"/>
          <xacro:slider_module parent="other" prefix="replacement__">
            <origin xyz="1 2 3" rpy="0.1 0.2 0.3"/>
          </xacro:slider_module>
        </robot>
    """)
    assert {link.get("name") for link in standalone.findall("link")} == {
        "other", "replacement__slider_base", "replacement__wheel",
    }
    assert {joint.get("name") for joint in standalone.findall("joint")} == {
        "replacement__mount_joint", "replacement__wheel_joint",
    }
    mount = standalone.find("joint[@name='replacement__mount_joint']")
    assert mount.find("parent").get("link") == "other"
    assert mount.find("child").get("link") == "replacement__slider_base"
    assert mount.find("origin").attrib == {"xyz": "1 2 3", "rpy": "0.1 0.2 0.3"}
    _assert_joint_origin(
        standalone.find("joint[@name='replacement__wheel_joint']"),
        packaged.find("joint[@name='slider_group_1__wheel_joint']"),
    )

    reused = _expand_xacro(tmp_path / "consumer.xacro", """
        <robot name="consumer" xmlns:xacro="http://ros.org/wiki/xacro">
          <xacro:include filename="line_description/urdf/line_description.urdf.xacro"
                         ns="external"/>
          <link name="world"/>
          <xacro:external.line_description parent_link="world" prefix="test__"
                                           mount_joint="1" xyz="1 2 3"/>
        </robot>
    """)
    assert {link.get("name") for link in reused.findall("link")} == {
        link.get("name") for link in expanded.findall("link")
    }
    reused_joints = {joint.get("name"): joint for joint in reused.findall("joint")}
    mount = reused_joints.pop("test__mount_joint")
    assert mount.find("parent").get("link") == "world"
    assert mount.find("child").get("link") == "test__base_link"
    assert mount.find("origin").get("xyz") == "1 2 3"
    assert set(reused_joints) == set(joints)
    for name, expected in joints.items():
        _assert_joint_origin(reused_joints[name], expected)


@pytest.mark.parametrize(("mimic_xml", "wheel_parent", "reason"), [
    ('<mimic joint="${prefix}drive"/>', "${prefix}module__base", "outside the module"),
    ("", "${prefix}base", "multiple attachment joints"),
    ("", "${prefix}another_base", "different parent links"),
], ids=["external-mimic", "multiple-mount-boundaries", "different-parents"])
def test_ros2_module_fallback_keeps_joints_in_parent(
        caplog, mimic_xml, wheel_parent, reason):
    from lxml import etree

    from sw2robot.exporter.subassembly_xacro import split_subassembly_macros

    root = etree.fromstring(f"""
      <robot xmlns:xacro="http://ros.org/wiki/xacro">
        <xacro:macro name="parent" params="prefix">
          <link name="${{prefix}}base"/>
          <link name="${{prefix}}another_base"/>
          <link name="${{prefix}}module__base"/>
          <link name="${{prefix}}module__wheel"/>
          <joint name="${{prefix}}drive" type="continuous">
            <parent link="${{prefix}}base"/><child link="${{prefix}}another_base"/>
          </joint>
          <joint name="${{prefix}}module__mount_joint" type="fixed">
            <parent link="${{prefix}}base"/><child link="${{prefix}}module__base"/>
          </joint>
          <joint name="${{prefix}}module__wheel_joint" type="continuous">
            <parent link="{wheel_parent}"/><child link="${{prefix}}module__wheel"/>
            {mimic_xml}
          </joint>
        </xacro:macro>
      </robot>
    """)
    original = etree.tostring(root)
    instances = [("synthetic.SLDASM", "module__", {"module__wheel"})]
    assert split_subassembly_macros(root, instances, "parent", "parent") == []
    assert etree.tostring(root) == original
    assert any("module__" in message and reason in message for message in caplog.messages)


def test_ros2_parent_reuses_installed_packages(tmp_path, monkeypatch):
    import trimesh
    from lxml import etree
    from xacro import substitution_args

    from sw2robot.exporter.ros_export import build_ros_description

    graph = _graph(_parent_payload())
    meshes = tmp_path / "meshes"
    meshes.mkdir()
    trimesh.creation.box().export(meshes / "module.stl")
    graph.subassemblies[SLIDER].components[0].mesh_file = "meshes/module.stl"
    baseline = _ros2_package(tmp_path, graph)
    child_source = tmp_path / "child_source"
    child_urdf = child_source / "urdf" / "installed.urdf"
    child_urdf.parent.mkdir(parents=True)
    child_robot = etree.Element("robot", name="installed")
    module = etree.fromstring(baseline[_ROS_URDF_DIR + "slider_module.urdf.xacro"])
    for element in module.find("x:macro", _XACRO_NS):
        if element.get("name") == "${prefix}mount_joint":
            continue
        for node in element.iter():
            for key, value in node.attrib.items():
                node.set(key, value.removeprefix("${prefix}"))
        child_robot.append(element)
    for mesh in child_robot.findall(".//mesh"):
        arc = mesh.get("filename").removeprefix("package://")
        relative = arc.split("/", 1)[1]
        child_mesh = child_source / relative
        child_mesh.parent.mkdir(parents=True, exist_ok=True)
        child_mesh.write_bytes(baseline[arc])
        mesh.set("filename", f"../{relative}")
    child_urdf.write_bytes(etree.tostring(child_robot))
    installed = tmp_path / "share"
    for arc, data in build_ros_description(child_source, "installed", ros_version=2,
                                            zero_origins=False):
        path = installed / arc
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)
    marker = installed / "ament_index/resource_index/packages/installed_description"
    marker.parent.mkdir(parents=True)
    marker.touch()
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(tmp_path))
    monkeypatch.setattr(substitution_args, "_eval_find", lambda package: str(installed / package))
    config = tmp_path / "line.joints.yaml"
    config.write_text("""
packages:
  slider_group-1: installed_description
  slider_group-2:
    package: installed_description
    prefix: second_
""", encoding="utf-8")
    files = dict(build_ros_description(tmp_path, "line", ros_version=2))
    assert dict(build_ros_description(tmp_path, "line", ros_version=2, packages={})) == baseline
    manifest = etree.fromstring(files["line_description/package.xml"])
    assert [dep.text for dep in manifest.findall("exec_depend")].count(
        "installed_description") == 1
    assert any("/meshes/" in name for name in baseline)
    assert not any("/meshes/" in name for name in files)
    for arc, data in files.items():
        path = installed / arc
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)
    parent_path = installed / _ROS_URDF_DIR / "line_description.urdf.xacro"
    parent = etree.parse(str(parent_path)).getroot()
    assert parent.find("x:include", _XACRO_NS).get("filename") == (
        "$(find installed_description)/urdf/installed_description.urdf.xacro"
    )
    display = files[_ROS_URDF_DIR + "line_description_control.urdf.xacro"]
    actual = _expand_xacro(parent_path.with_name("composed.xacro"), display.decode("utf-8"))
    expected = etree.fromstring(baseline[_ROS_URDF_DIR + "line_description.urdf"])

    def renamed(name):
        if name.endswith(("_mount_link_1", "_wheel_frame")):
            return name  # Parent-owned datum ports retain their published names.
        return name.replace("slider_group_1__", "slider_group_1_").replace("slider_group_2__", "second_")

    links = [link.get("name") for link in actual.findall("link")]
    assert sorted(links) == sorted(["world", *(renamed(link.get("name"))
                                               for link in expected.findall("link"))])
    joints = {joint.get("name"): joint for joint in actual.findall("joint")}
    assert len(joints) == len(actual.findall("joint")) == len(expected.findall("joint")) + 1
    for joint in expected.findall("joint"):
        expanded = joints[renamed(joint.get("name"))]
        assert expanded.get("type") == joint.get("type")
        _assert_joint_origin(expanded, joint)
        for end in ("parent", "child"):
            assert expanded.find(end).get("link") == renamed(joint.find(end).get("link"))


@pytest.mark.parametrize("at_root", [False, True])
def test_mounted_package_reframes_nested_subassembly_boundaries(tmp_path, at_root):
    from lxml import etree

    from sw2robot.exporter.geometry import urdf_link_world_poses
    from sw2robot.exporter.ros_export import _ros2_control_files

    # The package root already owns the nested occurrence's base. Two joints
    # cross from that base to the remainder of the same nested occurrence.
    host = "base_link" if at_root else "nested_host"
    host_link = "" if at_root else """
        <link name="nested_host"/>
        <joint name="host_joint" type="fixed">
          <parent link="base_link"/><child link="nested_host"/>
          <origin xyz="0.03 0.04 0.05"/>
        </joint>
    """
    urdf = f"""
        <robot name="assembly">
          <link name="base_link"/>
          {host_link}
          <link name="nested__a"/>
          <link name="nested__b"/>
          <joint name="nested__joint_a" type="fixed">
            <parent link="{host}"/><child link="nested__a"/>
            <origin xyz="0 0.04 0.07" rpy="0.2 0 0.1"/>
          </joint>
          <joint name="nested__joint_b" type="fixed">
            <parent link="{host}"/><child link="nested__b"/>
            <origin xyz="0.02 -0.06 0.03" rpy="0 0.3 -0.1"/>
          </joint>
        </robot>
    """
    files = dict(_ros2_control_files(
        urdf, etree.fromstring(urdf), "assembly_description", "assembly",
        subassembly_instances=[("nested.SLDASM", "nested__", {"nested__a", "nested__b"})],
        up_axis="z", cad_root="base_link"))
    nested_macro = "assembly_description/urdf/nested_contents.urdf.xacro"
    assert (nested_macro in files) == (not at_root)
    for arc, data in files.items():
        path = tmp_path / arc
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)
    expanded = _expand_xacro(tmp_path / "parent.xacro", """
        <robot xmlns:xacro="http://ros.org/wiki/xacro" name="parent">
          <xacro:include filename="assembly_description/urdf/assembly.urdf.xacro"/>
          <link name="world"/>
          <xacro:assembly parent_link="world" prefix="mounted_"
                          up_axis="y" xyz="0.1 0.2 0.3"/>
        </robot>
    """)
    original = urdf_link_world_poses(etree.fromstring(urdf))
    actual = urdf_link_world_poses(expanded)
    cad_from_native = _pose([0.1, 0.2, 0.3])
    cad_from_native[:3, :3] = [[1, 0, 0], [0, 0, 1], [0, -1, 0]]
    for link in ("nested__a", "nested__b"):
        np.testing.assert_allclose(actual["mounted_" + link], cad_from_native @ original[link],
                                   atol=1e-6, err_msg=link)


def _assert_mounted_link_contents(
        installed, actual, expected, actual_pose, expected_pose, *, zero_origins):
    import trimesh

    from sw2robot.exporter.geometry import urdf_origin_matrix

    def bounds(block, link_pose):
        mesh = block.find("geometry/mesh")
        mesh_file = installed / mesh.get("filename").removeprefix("package://")
        vertices = trimesh.load_scene(mesh_file).to_geometry().vertices
        scale = np.fromstring(mesh.get("scale", "1 1 1"), sep=" ")
        pose = link_pose @ urdf_origin_matrix(block.find("origin"))
        placed = trimesh.transform_points(vertices * scale, pose)
        return np.stack((placed.min(axis=0), placed.max(axis=0)))

    def inertia(block, link_pose):
        pose = link_pose @ urdf_origin_matrix(block.find("origin"))
        values = block.find("inertia")
        xx, xy, xz, yy, yz, zz = (float(values.get("i" + key))
                                   for key in ("xx", "xy", "xz", "yy", "yz", "zz"))
        tensor = np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])
        rotation = pose[:3, :3]
        return float(block.find("mass").get("value")), pose[:3, 3], rotation @ tensor @ rotation.T

    for label in ("visual", "collision", "inertial"):
        actual_blocks, expected_blocks = actual.findall(label), expected.findall(label)
        assert len(actual_blocks) == len(expected_blocks), (actual.get("name"), label)
        for mounted, flat in zip(actual_blocks, expected_blocks, strict=True):
            message = f"{actual.get('name')} {label}"
            if label == "inertial":
                actual_mass, actual_com, actual_tensor = inertia(mounted, actual_pose)
                mass, com, tensor = inertia(flat, expected_pose)
                assert actual_mass == pytest.approx(mass)
                np.testing.assert_allclose(actual_com, com, atol=1e-6, err_msg=message)
                np.testing.assert_allclose(actual_tensor, tensor, atol=1e-10, err_msg=message)
            else:
                np.testing.assert_allclose(bounds(mounted, actual_pose), bounds(flat, expected_pose),
                                           atol=1e-6, err_msg=message)
                if not zero_origins:
                    placed = actual_pose @ urdf_origin_matrix(mounted.find("origin"))
                    reference = expected_pose @ urdf_origin_matrix(flat.find("origin"))
                    np.testing.assert_allclose(placed, reference, atol=1e-6, err_msg=message)


@pytest.mark.parametrize(("parent_axis", "child_axis", "at_root", "legacy_source", "zero_origins"), [
    *product(("y", "z"), ("y", "z"), (False, True), (None,), (False,)),
    ("z", "z", True, "parent", False),
    ("z", "z", True, "child", False),
    ("z", "z", False, None, True),
])
@pytest.mark.parametrize("world_datum", [False, True, "without-coordinate-system"])
def test_fingertip_package_mount_up_axis(
        tmp_path, monkeypatch, parent_axis, child_axis, at_root, legacy_source, zero_origins,
        world_datum):
    import shutil
    from pathlib import Path

    from lxml import etree
    from scipy.spatial.transform import Rotation
    from xacro import substitution_args

    from sw2robot.exporter.geometry import urdf_link_world_poses
    from sw2robot.exporter.ros_export import build_ros_description
    from sw2robot.exporter.urdf_writer import root_axis_path, write_urdf

    example_dir = Path(__file__).resolve().parents[1] / "examples/fingertip"
    example = GraphState.load(example_dir / "graph.json")
    base, tip = example.components[:2]
    base.world = _flat(_pose([0, 0, 0]))
    datum = ("root", "fixed", "mount_link", None) if world_datum is True else None
    child_xml = _link("base_link", [f"{base.name}@fingertip"], joint=datum, children=[
        _link("tip", [f"{tip.name}@fingertip"], root=False,
              joint=("bend", "revolute", "hinge", [0, 1, 0])),
    ])
    sub = SubGraph(components=[base, tip], ground=[base.name],
                   coordinate_systems=[_coord("hinge", [0.03, 0.05, 0.07])],
                   sw2urdf_config_xml=child_xml)
    if world_datum is True:
        sub.coordinate_systems.append(_coord("mount_link", [0.01, 0.02, 0.03]))
    child = GraphState(robot_name="fingertip", source_assembly="fingertip.SLDASM",
                       **sub.model_dump())
    installed = tmp_path / "share"
    child_dir = tmp_path / "child"
    shutil.copytree(example_dir / "meshes", child_dir / "meshes")
    child_urdf = child_dir / "urdf/fingertip.urdf"
    write_urdf(_build(child, up_axis=child_axis), str(child_urdf), world_link=bool(world_datum))
    if legacy_source == "child":
        root_axis_path(child_urdf).unlink()
    def install(files):
        for arc, data in files:
            path = installed / arc
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(data)

    install(build_ros_description(child_dir, "fingertip", ros_version=2, zero_origins=zero_origins))
    marker = installed / "ament_index/resource_index/packages/fingertip_description"
    marker.parent.mkdir(parents=True)
    marker.touch()
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(tmp_path))
    monkeypatch.setattr(substitution_args, "_eval_find", lambda package: str(installed / package))

    assembly = "fingertip.SLDASM"
    instance = _comp("finger-1", [0, 0, 0] if at_root else [1, 2, 3], assembly, sub=True)
    support = _comp("support-1", [0.2, 0.3, 0.4])
    if at_root:
        parent_xml = _link("finger_base", ["finger-1@parent"], children=[
            _link("support", ["support-1@parent"], root=False,
                  joint=("support_joint", "fixed", None, None)),
        ])
    else:
        parent_xml = _link("support", ["support-1@parent"])
    parent = GraphState(robot_name="parent", source_assembly="parent.SLDASM",
                        components=[support, instance], ground=[support.name],
                        subassemblies={assembly: sub}, sw2urdf_config_xml=parent_xml)
    parent_dir = tmp_path / "parent"
    shutil.copytree(example_dir / "meshes", parent_dir / "meshes")
    parent.save(parent_dir / "graph.json")
    parent_urdf = parent_dir / "urdf/parent.urdf"
    model = _build(parent, up_axis=parent_axis, root_link_name="finger_1" if at_root else "")
    write_urdf(model, str(parent_urdf), world_link=True)
    if legacy_source == "parent":
        root_axis_path(parent_urdf).unlink()
    install(build_ros_description(parent_dir, "parent", ros_version=2,
                                  packages={}, zero_origins=zero_origins))
    flat_robot = etree.parse(str(installed / "parent_description/urdf/parent_description.urdf"))
    flat = urdf_link_world_poses(flat_robot.getroot())
    files = dict(build_ros_description(
        parent_dir, "parent", ros_version=2, zero_origins=zero_origins,
        packages={instance.name: {"package": "fingertip_description", "prefix": "finger_1__"}},
    ))
    directory = "parent_description/urdf/"
    macro = tmp_path / "parent_description.urdf.xacro"
    macro.write_bytes(files[directory + macro.name])
    (tmp_path / "parent_description.ros2_control.xacro").write_bytes(
        files[directory + "parent_description.ros2_control.xacro"])
    expanded = _expand_xacro(tmp_path / "composed.xacro",
                             files[directory + "parent_description_control.urdf.xacro"].decode())
    composed = urdf_link_world_poses(expanded)
    for link, pose in flat.items():
        mounted = "finger_1__base_link" if at_root and link == "finger_1" else link
        actual = composed[mounted]
        assert np.linalg.norm(actual[:3, 3] - pose[:3, 3]) <= 1e-6, link
        assert Rotation.from_matrix(actual[:3, :3].T @ pose[:3, :3]).magnitude() <= 1e-6, link
        expected_link = flat_robot.find(f"link[@name='{link}']")
        if mounted == "finger_1__base_link":
            assert all(expected_link.find(tag) is not None
                       for tag in ("visual", "collision", "inertial"))
        _assert_mounted_link_contents(installed, expanded.find(f"link[@name='{mounted}']"),
                                     expected_link, actual, pose, zero_origins=zero_origins)


@pytest.mark.parametrize("entry_type", ["custom-entry", "legacy-module", "standard-entry", "world"])
def test_ros2_package_mount_exports_without_child_workspace(tmp_path, monkeypatch, entry_type):
    from xacro import substitution_args

    from sw2robot.exporter.ros_export import build_ros_description

    _ros2_package(tmp_path, _graph(_parent_payload()))
    share = tmp_path / "share"
    child = share / "child_description/urdf"
    child.mkdir(parents=True)
    spec = {"package": "child_description", "prefix": "imported_"}
    if entry_type == "world":
        spec["prefix"] = ""
    if entry_type == "legacy-module":
        filename = "child_description.module.xacro"
        interface = '<xacro:macro name="child_description_module" params="parent prefix *origin">'
        parent = "${parent}"
        origin = '<xacro:insert_block name="origin"/>'
    else:
        stem, macro = "child_description", "child_description"
        if entry_type == "custom-entry":
            stem, macro = "custom-robot", "child_geometry"
            spec.update(urdf_stem=stem, macro=macro)
        filename = f"{stem}.urdf.xacro"
        interface = (f'<xacro:macro name="{macro}" '
                     'params="parent_link prefix mount_joint:=0 up_axis:=native xyz rpy">')
        parent = "${parent_link}"
        origin = '<origin xyz="${xyz}" rpy="${rpy}"/>'
    (child / filename).write_text(
        '<robot xmlns:xacro="http://ros.org/wiki/xacro">' + interface
        + '<link name="${prefix}slider_base"/>'
        + '<joint name="${prefix}mount_joint" type="fixed">'
        + f'<parent link="{parent}"/><child link="${{prefix}}slider_base"/>{origin}'
        + '</joint></xacro:macro></robot>', encoding="utf-8")

    monkeypatch.delenv("AMENT_PREFIX_PATH", raising=False)
    if entry_type == "world":
        path = child / filename
        path.write_text(path.read_text(encoding="utf-8").replace("slider_base", "world"),
                        encoding="utf-8")
    files = dict(build_ros_description(
        tmp_path, "line", ros_version=2, packages={"slider_group-1": spec}))
    for arc, data in files.items():
        path = share / arc
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)
    monkeypatch.setattr(substitution_args, "_eval_find", lambda pkg: str(share / pkg))
    entry = share / _ROS_URDF_DIR / "line_description_control.urdf.xacro"
    expanded = _expand_xacro(entry, entry.read_text(encoding="utf-8"))
    if entry_type == "world":
        assert len(expanded.findall("link[@name='world']")) == 1
        return
    assert expanded.find("link[@name='imported_slider_base']") is not None
    joint = expanded.find("joint[@name='imported_mount_joint']")
    assert joint.find("child").get("link") == "imported_slider_base"
    assert joint.find("origin").get("xyz") == "1 0 -0.02"
    names = {link.get("name") for link in expanded.findall("link")}
    assert all(end.get("link") in names for end in expanded.findall("joint/*[@link]"))


def test_ros2_package_mount_uses_exported_non_ascii_instance_name(tmp_path):
    from lxml import etree

    from sw2robot.exporter.ros_export import build_ros_description

    instance = "測試-1"
    child = _link(instance, [f"{instance}@line"], root=False,
                  joint=("module_attachment", "fixed", None, None))
    graph = _graph(_parent_payload(child))
    graph.components[1].name = instance
    graph.subassemblies[SLIDER].sw2urdf_config_xml = None
    baseline = _ros2_package(tmp_path, graph)
    urdf = etree.fromstring(baseline[_ROS_URDF_DIR + "line_description.urdf"])
    exported_name = urdf.find("joint[@name='module_attachment']/child").get("link")
    assert exported_name == "ceshi_1"

    files = dict(build_ros_description(
        tmp_path, "line", ros_version=2, packages={instance: "installed_description"}))
    parent = etree.fromstring(files[_ROS_URDF_DIR + "line_description.urdf.xacro"])
    macro = parent.find("x:macro", _XACRO_NS)
    call = macro.find(
        "x:sw2robot_import_installed_description.mount", _XACRO_NS)
    assert call.get("prefix") == "${prefix}" + exported_name + "_"
    assert macro.find(f"link[@name='${{prefix}}{exported_name}']") is None


def test_ros2_package_mount_keeps_existing_ascii_annotation_prefix(tmp_path):
    from lxml import etree

    from sw2robot.exporter.ros_export import build_ros_description

    graph = _graph(_parent_payload())
    graph.components[1].name = "slider_group--1"
    graph.components[2].name = "slider_group-1"
    _ros2_package(tmp_path, graph)
    files = dict(build_ros_description(
        tmp_path, "line", ros_version=2, packages={"slider_group--1": "installed_description"}))
    parent = etree.fromstring(files[_ROS_URDF_DIR + "line_description.urdf.xacro"])
    call = parent.find(
        "x:macro/x:sw2robot_import_installed_description.mount", _XACRO_NS)
    assert call.get("prefix") == "${prefix}slider_group__1_"
    assert parent.find("x:macro/link[@name='${prefix}slider_group__1__slider_base']", _XACRO_NS) is None
    assert parent.find("x:include[@filename='slider_module.urdf.xacro']", _XACRO_NS) is not None


def test_ros2_package_mount_strips_legacy_cad_axis_and_keeps_other_comments(tmp_path):
    from lxml import etree

    from sw2robot.exporter.ros_export import build_ros_description

    _ros2_package(tmp_path, _graph(_parent_payload()))
    path = tmp_path / "urdf" / "line.urdf"
    urdf = etree.parse(str(path))
    comment = 'sw2robot-cad-axis: ["base_link", "reference", [0, 0, 0], [1, 0, 0]]'
    urdf.getroot().insert(0, etree.Comment(comment))
    urdf.getroot().insert(1, etree.Comment("keep this comment"))
    urdf.write(str(path), encoding="utf-8", xml_declaration=True)

    files = dict(build_ros_description(
        tmp_path, "line", ros_version=2, packages={"slider_group-1": "installed_description"}))
    parent = etree.fromstring(files[_ROS_URDF_DIR + "line_description.urdf.xacro"])
    macro = parent.find("x:macro", _XACRO_NS)
    assert [node.text.strip() for node in macro.xpath("comment()")] == ["keep this comment"]
    assert macro.find(
        "x:sw2robot_import_installed_description.mount", _XACRO_NS
    ) is not None
    assert macro.find("link[@name='${prefix}slider_group_1__slider_base']") is None


def test_parent_export_reports_skipped_child_cad_source_check(tmp_path, monkeypatch, caplog):
    from sw2robot.exporter.cad_source import check_package, make_manifest, save_manifest
    from sw2robot.exporter.ros_export import build_ros_description

    example = Path(__file__).resolve().parents[1] / "examples" / "fingertip"
    child_graph = GraphState.load(example / "graph.json")
    _ros2_package(tmp_path, _graph(_parent_payload()))
    work = tmp_path / "child"
    work.mkdir()
    child_graph.save(work / "graph.json")
    assembly = work / "fingertip.SLDASM"
    assembly.write_bytes(b"assembly")
    part = work / "finger.SLDPRT"
    part.write_bytes(b"original")
    save_manifest(work, make_manifest(work, assembly, "Default", [(part, "Default")],
                                      "34.0", "0.1"))
    part.write_bytes(b"modified")

    install = tmp_path / "install"
    share = install / "share"
    marker = share / "ament_index/resource_index/packages/fingertip_description"
    marker.parent.mkdir(parents=True)
    marker.touch()
    urdf = share / "fingertip_description/urdf"
    urdf.mkdir(parents=True)
    (urdf / "fingertip_description.module.xacro").touch()
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(install))

    instance = "slider_group-1"
    package = "fingertip_description"
    mapped = {"packages": {instance: {"package": package, "work_dir": "child"}}}
    legacy = {"packages": {instance: package}}
    changes = check_package(tmp_path, config=mapped)["mounts"][instance]["changes"]
    assert [(item["path"], item["status"]) for item in changes] == [(part.name, "changed")]
    assert check_package(tmp_path, config=legacy)["mounts"][instance]["changes"] == []

    files = dict(build_ros_description(tmp_path, "line", ros_version=2,
                                       packages=legacy["packages"]))
    assert package in files["line_description/package.xml"].decode()
    warnings = [message for message in caplog.messages
                if package in message and "CAD-source check was skipped" in message]
    assert len(warnings) == 1, caplog.text
    assert "set work_dir" in warnings[0]


def test_package_revision_diagnostics(tmp_path, monkeypatch, caplog):
    from sw2robot.exporter.ros_export import (
        build_ros_description,
        write_ros_description_package,
    )
    from sw2robot.exporter.state import MateEdge

    graph = _graph(_parent_payload())
    graph.subassemblies[SLIDER].edges = [
        MateEdge(a="platform-1", b="wheel-1", types=["COINCIDENT", "CONCENTRIC"]),
    ]
    _ros2_package(tmp_path, graph)
    prefix = tmp_path / "install"
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(prefix))
    packages = {"slider_group-1": "child_description"}

    def export_parent():
        caplog.clear()
        return dict(build_ros_description(tmp_path, "line", ros_version=2, packages=packages))

    assert "child_description" in export_parent()["line_description/package.xml"].decode()
    assert "child_description" in caplog.text and "not installed" in caplog.text

    marker = prefix / "share/ament_index/resource_index/packages/child_description"
    marker.parent.mkdir(parents=True)
    marker.touch()
    child = prefix / "share/child_description"
    (child / "urdf").mkdir(parents=True)
    export_parent()
    assert "xacro entry point is missing" in caplog.text
    (child / "urdf/child_description.module.xacro").touch()
    export_parent()
    assert "revision metadata" in caplog.text
    assert "child working folder is unavailable" in caplog.text

    source = tmp_path / "child"
    (source / "urdf").mkdir(parents=True)
    (source / "urdf/child.urdf").write_text(
        '<robot name="child"><link name="base_link"/></robot>', encoding="utf-8")
    sub = graph.subassemblies[SLIDER]
    GraphState(robot_name="child", source_assembly=SLIDER, **sub.model_dump()).save(
        source / "graph.json")
    assert write_ros_description_package(
        source, "child", prefix / "share", ros_version=2, package_revision=True,
    ) == str(child)
    packages["slider_group-1"] = {"package": "child_description", "work_dir": "child"}
    edge = sub.edges[0]
    edge.a, edge.b = edge.b, edge.a
    edge.types.reverse()
    graph.save(tmp_path / "graph.json")
    export_parent()
    assert "child_description" not in caplog.text

    sub.components[0].sw_mass = 2.7
    graph.save(tmp_path / "graph.json")
    export_parent()
    assert "slider_group-1" in caplog.text and "does not match" in caplog.text


def test_package_mapping_and_loop_closures(tmp_path):
    import yaml

    from sw2robot.exporter.ros_export import build_ros_description

    _ros2_package(tmp_path, _graph(_parent_payload()))
    closures = {
        "closures": [{"link_a": "slider_group_2__slider_base", "link_b": "slider_group_2__wheel",
                      "point": [0.1, -0.2, 0.3], "axis": [0, 0, 1]}],
        "independent": ["slider_group_2__wheel_joint"],
        "dependent": [],
    }
    packages = {"slider_group-1": "installed_description"}
    files = dict(build_ros_description(tmp_path, "line", ros_version=2,
                                       packages=packages, loop_closures=closures))
    launch = files["line_description/launch/display.launch.py"].decode()
    compile(launch, "display.launch.py", "exec")
    assert "xacro.process_file" in launch and "loop_closure_relay.py" in launch
    # Without an input frame, the relay coordinates are already in the URDF root.
    shipped = yaml.safe_load(files["line_description/config/loop_closures.yaml"])
    assert shipped == {**closures, "frame": "base_link"}

    with pytest.raises(ValueError, match=r"loop_closures.*slider_group_2__wheel"):
        build_ros_description(tmp_path, "line", ros_version=2,
                              packages={"slider_group-2": "installed_description"},
                              loop_closures=closures)


def test_ros2_revision_metadata_is_opt_in(tmp_path):
    import json

    from sw2robot.exporter.ros_export import (
        build_ros_description,
        write_ros_description_package,
    )

    defaults = _ros2_package(tmp_path, _graph(_parent_payload()))
    pkg = "line_description"
    # Exact output inventory from fork main at 3eb69df for this fixture.
    assert defaults.keys() == {
        f"{pkg}/CMakeLists.txt",
        f"{pkg}/package.xml",
        f"{pkg}/config/ros2_controllers.yaml",
        f"{pkg}/config/ros_gz_bridge.yaml",
        f"{pkg}/launch/control.launch.py",
        f"{pkg}/launch/display.launch.py",
        f"{pkg}/launch/gz_sim.launch.py",
        f"{pkg}/rviz/{pkg}.rviz",
        f"{pkg}/urdf/{pkg}.ros2_control.xacro",
        f"{pkg}/urdf/{pkg}.urdf",
        f"{pkg}/urdf/{pkg}.urdf.xacro",
        f"{pkg}/urdf/{pkg}_control.urdf.xacro",
        f"{pkg}/urdf/slider_module.urdf.xacro",
    }
    config = tmp_path / "line.joints.yaml"
    config.write_text("package_revision: false\n", encoding="utf-8")
    assert dict(build_ros_description(tmp_path, "line", ros_version=2)) == defaults

    metadata = tmp_path / "sw2robot_revision.json"
    output = tmp_path / "export"
    write_ros_description_package(tmp_path, "line", output, ros_version=2,
                                  package_revision=True)
    revision = metadata.read_bytes()
    assert revision
    config.unlink()
    write_ros_description_package(tmp_path, "line", output, ros_version=2)
    assert metadata.read_bytes() == revision
    config.write_text("package_revision: true\n", encoding="utf-8")
    from_yaml = dict(build_ros_description(tmp_path, "line", ros_version=2))
    assert metadata.read_bytes() == revision
    assert from_yaml == defaults

    metadata.unlink()
    write_ros_description_package(tmp_path, "line", output, ros_version=2)
    assert metadata.read_bytes() == revision
    write_ros_description_package(tmp_path, "line", output, ros_version=2,
                                  package_revision=False)
    assert not metadata.exists()
    actual = {path.relative_to(output).as_posix(): path.read_bytes()
              for path in output.rglob("*") if path.is_file()}
    ownership = json.loads(actual.pop(f"{pkg}/.sw2robot-generated.json"))
    assert {f"{pkg}/{path}" for path in ownership} == defaults.keys()
    assert actual == defaults
