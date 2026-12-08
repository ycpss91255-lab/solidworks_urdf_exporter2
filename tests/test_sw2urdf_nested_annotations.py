"""A component's own SW2URDF annotation reused by its parent (#18).

A sub-assembly or part annotated once with the add-in -- its own links,
joints, coordinate systems and a ``mount_link`` datum -- is expanded in
place when any parent assembly is built, without annotating it again there:

- its links and joints keep their frames and axes, composed with the
  instance's world matrix, and are prefixed per instance;
- its root link hangs from the parent link at the mount datum;
- whatever the parent itself annotates wins over the child's annotation.
"""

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

CART = r"C:\cad\cart_module.SLDASM"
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


def _cart_payload():
    """The cart module's own annotation, in the cart document: a chassis
    with one wheel turning about the cart's Y axis."""
    return _link("cart_base", ["chassis-1@cart_module"], children=[
        _link("wheel", ["wheel-1@cart_module"], root=False,
              joint=("wheel_joint", "continuous", "wheel_frame",
                     [0.0, 1.0, 0.0])),
    ])


def _cart_subgraph():
    return SubGraph(
        components=[_comp("chassis-1", [0.0, 0.0, 0.0]),
                    _comp("wheel-1", [0.1, 0.0, 0.05])],
        ground=["chassis-1"],
        coordinate_systems=[_coord("mount_link_1", [0.0, 0.0, -0.02]),
                            _coord("wheel_frame", [0.1, 0.0, 0.05])],
        sw2urdf_config_xml=_cart_payload())


CART_1 = _pose([1.0, 0.0, 0.0])
CART_2 = _pose([2.0, 0.0, 0.0], yaw=np.pi / 2)


def _graph(parent_xml):
    """A base plate with the same annotated cart module placed twice; the
    second instance is turned 90 degrees about Z."""
    graph = GraphState(
        robot_name="line", source_assembly="line.SLDASM",
        components=[_comp("base-1", [0.0, 0.0, 0.0])],
        ground=["base-1"],
        sw2urdf_config_xml=parent_xml)
    for name, pose in (("carts-1", CART_1), ("carts-2", CART_2)):
        comp = _comp(name, [0.0, 0.0, 0.0], CART, sub=True)
        comp.world = _flat(pose)
        graph.components.append(comp)
    graph.subassemblies = {CART: _cart_subgraph()}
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
    assert link_of["carts-1/wheel-1"] == "carts_1__wheel"
    assert _joints(model)["carts_1__mount_joint"].parent == "base_link"


def test_compat_requires_a_parent_payload_even_with_nested_annotations():
    with pytest.raises(RuntimeError, match="embedded configuration payload in the parent assembly"):
        build_model(_graph(None), config={"sw2urdf_config": "sw2urdf_compat"})


@pytest.mark.parametrize("parent_xml", [_parent_payload(), None],
                         ids=["annotated-parent", "unannotated-parent"])
def test_each_instance_gets_its_own_prefixed_links(parent_xml):
    model = _build(_graph(parent_xml))
    link_of = _link_of(model)
    assert link_of["carts-1/chassis-1"] == "carts_1__cart_base"
    assert link_of["carts-1/wheel-1"] == "carts_1__wheel"
    assert link_of["carts-2/chassis-1"] == "carts_2__cart_base"
    assert link_of["carts-2/wheel-1"] == "carts_2__wheel"
    assert link_of["base-1"] == "base_link"


@pytest.mark.parametrize("parent_xml", [_parent_payload(), None],
                         ids=["annotated-parent", "unannotated-parent"])
def test_child_root_hangs_from_the_parent_at_its_mount_datum(parent_xml):
    joints = _joints(_build(_graph(parent_xml)))
    for inst, pose in (("carts_1", CART_1), ("carts_2", CART_2)):
        mount = joints[f"{inst}__mount_joint"]
        assert (mount.parent, mount.child, mount.jtype) == (
            "base_link", f"{inst}__cart_base", "fixed")
        expected = pose @ _pose([0.0, 0.0, -0.02])
        np.testing.assert_allclose(mount.xyz, expected[:3, 3], atol=1e-9)
    np.testing.assert_allclose(joints["carts_2__mount_joint"].rpy,
                               [0.0, 0.0, np.pi / 2], atol=1e-9)


@pytest.mark.parametrize("parent_xml", [_parent_payload(), None],
                         ids=["annotated-parent", "unannotated-parent"])
def test_child_joints_keep_their_frames_and_axes_per_instance(parent_xml):
    joints = _joints(_build(_graph(parent_xml)))
    for inst in ("carts_1", "carts_2"):
        wheel = joints[f"{inst}__wheel_joint"]
        assert (wheel.parent, wheel.child, wheel.jtype) == (
            f"{inst}__cart_base", f"{inst}__wheel", "continuous")
        # the wheel frame relative to the mount frame is the same in every
        # instance, however the instance is turned
        np.testing.assert_allclose(wheel.xyz, [0.1, 0.0, 0.07], atol=1e-9)
        np.testing.assert_allclose(wheel.rpy, [0.0, 0.0, 0.0], atol=1e-9)
        np.testing.assert_allclose(wheel.axis, [0.0, 1.0, 0.0], atol=1e-9)


def test_the_parent_annotation_wins_inside_an_instance_it_decomposes():
    # the parent names a part inside carts-1 itself: carts-1's own
    # annotation is not used, carts-2's still is
    parent = _parent_payload(
        _link("my_chassis", ["carts-1@line/chassis-1@cart_module"],
              root=False, joint=("my_chassis_joint", "fixed", None, None),
              children=[_link("my_wheel", ["carts-1@line/wheel-1@cart_module"],
                              root=False,
                              joint=("my_wheel_joint", "fixed", None, None))]))
    model = _build(_graph(parent))
    link_of = _link_of(model)
    assert link_of["carts-1/chassis-1"] == "my_chassis"
    assert link_of["carts-1/wheel-1"] == "my_wheel"
    assert link_of["carts-2/wheel-1"] == "carts_2__wheel"
    names = set(_joints(model))
    assert not {n for n in names if n.startswith("carts_1__")}
    assert {"carts_2__mount_joint", "carts_2__wheel_joint"} <= names


def test_a_parent_link_holding_the_instance_whole_takes_its_root():
    # the parent's link names carts-1 whole: that link IS the cart's root
    # link -- its name and joint win, the cart's wheel hangs from it
    parent = _parent_payload(
        _link("cart_a", ["carts-1@line"], root=False,
              joint=("cart_a_joint", "fixed", None, None)))
    model = _build(_graph(parent))
    link_of = _link_of(model)
    assert link_of["carts-1/chassis-1"] == "cart_a"
    assert link_of["carts-1/wheel-1"] == "carts_1__wheel"
    joints = _joints(model)
    assert "carts_1__mount_joint" not in joints
    assert (joints["cart_a_joint"].parent,
            joints["cart_a_joint"].child) == ("base_link", "cart_a")
    assert joints["carts_1__wheel_joint"].parent == "cart_a"
    assert "carts_1__cart_base" not in set(link_of.values())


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
    sub = graph.subassemblies[CART]
    sub.coordinate_systems = [_coord("wheel_frame", [0.1, 0.0, 0.05])]
    # The authored root's main component does not sit on the instance origin.
    sub.components[0].world = _flat(_pose([0.1, 0.2, 0.3]))
    mount = _joints(_build(graph))["carts_2__mount_joint"]
    np.testing.assert_allclose(mount.xyz, CART_2[:3, 3], atol=1e-9)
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
    graph.subassemblies[CART].components[0].mesh_file = "meshes/module.stl"
    files = _ros2_package(tmp_path, graph)
    directory, ns = _ROS_URDF_DIR, _XACRO_NS
    module = ET.fromstring(files[directory + "cart_module.urdf.xacro"])
    macro = module.find("x:macro", ns)
    assert macro.attrib == {"name": "cart_module", "params": "parent prefix *origin"}
    assert {link.get("name") for link in macro.findall("link")} == {
        "${prefix}cart_base", "${prefix}wheel",
    }
    mesh = macro.find(".//visual/geometry/mesh").get("filename")
    assert mesh.removeprefix("package://") in files
    mount = macro.find("joint[@name='${prefix}mount_joint']")
    assert mount.find("parent").get("link") == "${parent}"
    assert mount.find("x:insert_block", ns).attrib == {"name": "origin"}
    parent = ET.fromstring(files[directory + "line_description.urdf.xacro"])
    assert parent.find("x:include", ns).get("filename") == "cart_module.urdf.xacro"
    robot = parent.find("x:macro", ns)
    assert {link.get("name") for link in robot.findall("link")} == {
        "${prefix}base_link",
        "${prefix}carts_1__cart_base_mount_link_1", "${prefix}carts_1__cart_base_wheel_frame",
        "${prefix}carts_2__cart_base_mount_link_1", "${prefix}carts_2__cart_base_wheel_frame",
    }
    calls = robot.findall("x:cart_module", ns)
    assert [call.get("prefix") for call in calls] == [
        "${prefix}carts_1__", "${prefix}carts_2__",
    ]
    assert all(call.get("parent") == "${prefix}base_link" for call in calls)
    np.testing.assert_allclose(
        np.array([call.find("origin").get("xyz").split() for call in calls], float),
        [[1, 0, -0.02], [2, 0, -0.02]], atol=1e-8,
    )


def test_ros2_parent_annotation_stays_in_parent_macro(tmp_path):
    from xml.etree import ElementTree as ET

    parent = _parent_payload(_link(
        "my_chassis", ["carts-1@line/chassis-1@cart_module"], root=False,
        joint=("my_chassis_joint", "fixed", None, None),
    ))
    files = _ros2_package(tmp_path, _graph(parent))
    root = ET.fromstring(files[_ROS_URDF_DIR + "line_description.urdf.xacro"])
    macro = root.find("x:macro", _XACRO_NS)
    assert macro.find("link[@name='${prefix}my_chassis']") is not None
    assert macro.find("joint[@name='${prefix}my_chassis_joint']") is not None
    calls = macro.findall("x:cart_module", _XACRO_NS)
    assert [call.get("prefix") for call in calls] == ["${prefix}carts_2__"]


def test_ros2_module_can_attach_to_a_parent_link_with_the_module_prefix(tmp_path):
    from xml.etree import ElementTree as ET

    payload = _link("carts_1__host", ["base-1@line"])
    files = _ros2_package(tmp_path, _graph(payload), root_link_name="")
    module = ET.fromstring(files[_ROS_URDF_DIR + "cart_module.urdf.xacro"])
    mount = module.find("x:macro/joint[@name='${prefix}mount_joint']", _XACRO_NS)
    assert mount.find("parent").get("link") == "${parent}"
    parent = ET.fromstring(files[_ROS_URDF_DIR + "line_description.urdf.xacro"])
    call = parent.find("x:macro/x:cart_module[@prefix='${prefix}carts_1__']", _XACRO_NS)
    assert call.get("parent") == "${prefix}carts_1__host"
