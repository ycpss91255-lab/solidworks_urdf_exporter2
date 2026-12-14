"""SW2URDF payload links naming components inside sub-assemblies (#69).

The add-in lets a link pick any component of the feature tree, at any
depth.  The payload route used to bind every link to the TOP-LEVEL component
on its PID path, so links naming parts of one sub-assembly collapsed into
that sub-assembly: two siblings failed the partition check, and a fixed
accessory turned into a frame.  A link must bind to the component it names,
with the sub-assemblies on the path expanded for it.
"""

import base64
from xml.sax.saxutils import escape

import numpy as np
from test_classify_geo import X, Z, conc, dup

from sw2robot.exporter.model import build_model
from sw2robot.exporter.state import (
    ComponentState,
    CoordinateSystemState,
    GraphState,
    MateEdge,
    MateGeo,
    ReferenceAxisState,
    SubGraph,
)

_NS = ('xmlns:z="http://schemas.microsoft.com/2003/10/Serialization/" '
       'xmlns:i="http://www.w3.org/2001/XMLSchema-instance"')


def _m4(xyz):
    mat = np.eye(4)
    mat[:3, 3] = np.asarray(xyz, float)
    return [float(x) for x in mat.flatten()]


def _comp(name, xyz, part_path=None, sub=False):
    return ComponentState(name=name, link_name=name.replace("-", "_"),
                          world=_m4(xyz), part_path=part_path,
                          is_subassembly=sub)


def _coord(name, xyz):
    return CoordinateSystemState(name=name, document_from_frame=_m4(xyz))


def _pids(*names):
    raw = (len(names) * 8 + 8).to_bytes(4, "little") \
        + len(names).to_bytes(4, "little")
    for name in names:
        raw += (b"\xff\xfe\xff" + bytes([len(name)])
                + name.encode("utf-16-le"))
    return base64.b64encode(raw).decode()


def _link(name, pids, children=(), joint=None):
    """One <Link> of the add-in's payload.  ``joint`` is
    ``(name, type, axis_name, coordsys_name)`` (absent on the root)."""
    joint_xml = ""
    if joint:
        jname, jtype, axis, coordsys = joint
        joint_xml = f'''<URDFElement i:type="Joint">
          <Attributes>
            <Attribute z:Id="{name}1"><AttributeType>name</AttributeType><Value>{jname}</Value></Attribute>
            <Attribute z:Id="{name}2"><AttributeType>type</AttributeType><Value>{jtype}</Value></Attribute>
          </Attributes>
          <ChildElements/>
          <ElementName>joint</ElementName>
          <AxisName>{axis or ""}</AxisName>
          <CoordinateSystemName>{escape(coordsys or "")}</CoordinateSystemName>
          <NameAttribute z:Ref="{name}1"/>
          <TypeAttribute z:Ref="{name}2"/>
        </URDFElement>'''
    kids = "".join(children)
    return f'''<Link{"" if joint else " " + _NS}>
  <Attributes>
    <Attribute><AttributeType>name</AttributeType><Value>{name}</Value></Attribute>
  </Attributes>
  <ChildElements>{joint_xml}</ChildElements>
  <ElementName>link</ElementName>
  <Children>{kids}</Children>
  <SWComponentPIDs><base64Binary>{_pids(*pids)}</base64Binary></SWComponentPIDs>
</Link>'''


def _geos(owners, *mates):
    geos = [MateGeo(**m) for m in dup(*mates)]
    for g in geos:
        g.owners = list(owners)
    return geos


def _edge(a, b, geos, point, direction):
    return MateEdge(a=a, b=b, types=[g.type for g in geos],
                    axis_point=point, axis_dir=direction, mates=geos)


MODULE = r"C:\cad\stop_block_module.SLDASM"
STOP_BLOCK = r"C:\cad\stop_block.SLDPRT"
SLIDER_GROUP = r"C:\cad\slider_module.SLDASM"


def _graph(config_xml):
    """A base plate with two sub-assemblies on it:

    - ``module-1``: a stop_block turning about X on the base, with two screws
      fixed to the stop_block (all three are parts of the module);
    - ``slider_group-1``: two sliders, each fixed to the base, both parts of the
      one slider module.
    """
    graph = GraphState(
        robot_name="assembly", source_assembly="assembly.SLDASM",
        components=[_comp("base-1", [0.0, 0.0, 0.0]),
                    _comp("module-1", [0.0, 0.0, 0.1], MODULE, sub=True),
                    _comp("slider_group-1", [0.5, 0.0, 0.0], SLIDER_GROUP, sub=True)],
        ground=["base-1"],
        coordinate_systems=[_coord("Origin_global", [0.0, 0.0, 0.0])],
        reference_axes=[ReferenceAxisState(
            name="stop_block_axis", document_point=[0.0, 0.0, 0.1],
            document_direction=X)],
        sw2urdf_config_xml=config_xml)
    graph.subassemblies = {
        MODULE: SubGraph(
            components=[_comp("stop_block-1", [0.0, 0.0, 0.0], STOP_BLOCK),
                        _comp("screw-1", [0.01, 0.0, 0.02]),
                        _comp("screw-2", [-0.01, 0.0, 0.02])],
            ground=["stop_block-1", "screw-1", "screw-2"],
            coordinate_systems=[_coord("stop_block_frame", [0.0, 0.0, 0.0])]),
        SLIDER_GROUP: SubGraph(
            components=[_comp("slider-1", [0.0, 0.1, 0.0]),
                        _comp("slider-2", [0.0, -0.1, 0.0])],
            ground=["slider-1", "slider-2"]),
    }
    graph.edges = [
        _edge("base-1", "module-1",
              _geos(["base-1", "module-1/stop_block-1"],
                    conc([0.0, 0.0, 0.1], X)),
              [0.0, 0.0, 0.1], X),
        _edge("base-1", "slider_group-1",
              _geos(["base-1", "slider_group-1/slider-1"],
                    conc([0.5, 0.1, 0.0], Z), conc([0.52, 0.1, 0.0], Z))
              + _geos(["base-1", "slider_group-1/slider-2"],
                      conc([0.5, -0.1, 0.0], Z), conc([0.52, -0.1, 0.0], Z)),
              [0.5, 0.0, 0.0], Z),
    ]
    return graph


def _payload():
    stop_block = "module-1@assembly/stop_block-1@stop_block_module"
    return _link("base_link", ["base-1@assembly"], children=[
        _link("stop_block", [stop_block],
              joint=("stop_block_joint", "revolute", "stop_block_axis",
                     "stop_block_frame <module-1>"),
              children=[
                  _link("screw_01", ["module-1@assembly/screw-1@stop_block_module"],
                        joint=("screw_01_joint", "fixed", None, None)),
                  _link("screw_02", ["module-1@assembly/screw-2@stop_block_module"],
                        joint=("screw_02_joint", "fixed", None, None)),
              ]),
        _link("slider_01", ["slider_group-1@assembly/slider-1@slider_module"],
              joint=("slider_01_joint", "fixed", None, None)),
        _link("slider_02", ["slider_group-1@assembly/slider-2@slider_module"],
              joint=("slider_02_joint", "fixed", None, None)),
    ])


def _model():
    return build_model(_graph(_payload()),
                       config={"sw2urdf_config": "require"})


def test_links_bind_to_the_nested_components_they_name():
    model = _model()
    link_of = {c.name: c.link_name for c in model.components}
    assert link_of["module-1/stop_block-1"] == "stop_block"
    assert link_of["module-1/screw-1"] == "screw_01"
    assert link_of["module-1/screw-2"] == "screw_02"
    assert link_of["slider_group-1/slider-1"] == "slider_01"
    assert link_of["slider_group-1/slider-2"] == "slider_02"


def test_nested_links_keep_the_configured_tree():
    model = _model()
    by_name = {j.name: j for j in model.joints}
    assert (by_name["stop_block_joint"].parent, by_name["stop_block_joint"].child,
            by_name["stop_block_joint"].jtype) == ("base_link", "stop_block",
                                                "revolute")
    np.testing.assert_allclose(by_name["stop_block_joint"].axis, X)
    for screw in ("screw_01", "screw_02"):
        j = by_name[f"{screw}_joint"]
        assert (j.parent, j.child, j.jtype) == ("stop_block", screw, "fixed")
    for slider in ("slider_01", "slider_02"):
        j = by_name[f"{slider}_joint"]
        assert (j.parent, j.child, j.jtype) == ("base_link", slider, "fixed")
    # none of them is left as a component-less frame (port)
    links = {"stop_block", "screw_01", "screw_02", "slider_01", "slider_02"}
    assert not links & {p.name for p in model.ports}


def test_a_nested_link_inside_a_link_held_whole_stays_a_frame():
    # A fixed link naming a part of a component another link holds WHOLE
    # stays as before (#68's frame), not a second owner of that part.
    xml = _link("base_link", ["base-1@assembly"], children=[
        _link("module", ["module-1@assembly"],
              joint=("module_joint", "fixed", None, None),
              children=[_link("screw_01",
                              ["module-1@assembly/screw-1@stop_block_module"],
                              joint=("screw_01_joint", "fixed", None, None))]),
    ])
    model = build_model(_graph(xml), config={"sw2urdf_config": "require"})
    assert "screw_01" in {p.name for p in model.ports}
    assert "module" in {c.link_name for c in model.components}


def test_a_coordinate_system_inside_a_nested_part_anchors_its_link():
    # the add-in scopes a coordinate system drawn in a nested part's own
    # document by that part's instance path: "<name> <module-1/stop_block-1>"
    xml = _payload().replace("stop_block_frame &lt;module-1&gt;",
                             "stop_block_mount &lt;module-1/stop_block-1&gt;")
    graph = _graph(xml)
    graph.part_coordinate_systems = {
        STOP_BLOCK: [_coord("stop_block_mount", [0.0, 0.0, 0.03])]}
    model = build_model(graph, config={"sw2urdf_config": "require",
                                       "up_axis": "y"})
    joint = next(j for j in model.joints if j.name == "stop_block_joint")
    np.testing.assert_allclose(joint.xyz, [0.0, 0.0, 0.13], atol=1e-9)
