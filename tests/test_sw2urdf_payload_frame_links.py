"""SW2URDF payload links that carry no component (frame-only links).

The add-in lets a link be only a coordinate system: a ``base_link`` that is
the assembly's mount frame, or a grouping link such as ``rack_01`` whose
children carry the parts.  The payload stores such a link with an empty
``SWComponentPIDs``.  The configured tree must survive: the frame link sits
at its coordinate system, joins its parent with the configured joint, and its
children hang from it.
"""
import base64

import numpy as np

from sw2robot.exporter.model import build_model
from sw2robot.exporter.state import (
    ComponentState,
    CoordinateSystemState,
    GraphState,
    ReferenceAxisState,
)


def _m4(xyz):
    mat = np.eye(4)
    mat[:3, 3] = np.asarray(xyz, float)
    return [float(x) for x in mat.flatten()]


def _comp(name, xyz):
    return ComponentState(name=name, link_name=name.replace("-", "_"),
                          world=_m4(xyz))


def _coord(name, xyz):
    return CoordinateSystemState(name=name, document_from_frame=_m4(xyz))


def _pid_blob(name):
    raw = (b"\x10\x00\x00\x00\x01\x00\x00\x00" + b"\xff\xfe\xff"
           + bytes([len(name)]) + name.encode("utf-16-le"))
    return base64.b64encode(raw).decode()


_IDS = iter(range(1, 100000))


def _joint(name, jtype, coordsys, axis=""):
    a, b = next(_IDS), next(_IDS)
    return f'''<ChildElements>
        <URDFElement i:type="Joint">
          <Attributes>
            <Attribute z:Id="a{a}"><AttributeType>name</AttributeType><Value>{name}</Value></Attribute>
            <Attribute z:Id="a{b}"><AttributeType>type</AttributeType><Value>{jtype}</Value></Attribute>
          </Attributes>
          <ChildElements/>
          <ElementName>joint</ElementName>
          <AxisName>{axis}</AxisName>
          <CoordinateSystemName>{coordsys}</CoordinateSystemName>
          <NameAttribute z:Ref="a{a}"/>
          <TypeAttribute z:Ref="a{b}"/>
        </URDFElement>
      </ChildElements>'''


def _link(name, pid, joint, children=()):
    pids = (f"<SWComponentPIDs><base64Binary>{_pid_blob(pid)}</base64Binary>"
            "</SWComponentPIDs>" if pid else "<SWComponentPIDs/>")
    return f'''<Link>
      <Attributes>
        <Attribute><AttributeType>name</AttributeType><Value>{name}</Value></Attribute>
      </Attributes>
      {joint}
      <ElementName>link</ElementName>
      <Children>{"".join(children)}</Children>
      {pids}
    </Link>'''


def _payload(root):
    return root.replace(
        "<Link>",
        '<Link xmlns:z="http://schemas.microsoft.com/2003/10/Serialization/" '
        'xmlns:i="http://www.w3.org/2001/XMLSchema-instance">', 1)


def _rack_payload():
    """base_link (frame) -> rack_01 (frame) -> upright_01, cart_01."""
    return _payload(_link(
        "base_link", None, _joint("", "", "Origin_global"), [
            _link("rack_01", None,
                  _joint("rack_01_joint", "fixed", "rack_frame"), [
                      _link("upright_01", "upright-1@shelf",
                            _joint("upright_01_joint", "fixed",
                                   "upright_frame")),
                      _link("cart_01", "cart-1@shelf",
                            _joint("cart_01_joint", "prismatic",
                                   "cart_frame", "cart_axis")),
                  ]),
        ]))


def _rack_graph(xml):
    return GraphState(
        robot_name="shelf", source_assembly="shelf.SLDASM",
        components=[_comp("upright-1", [1.0, 0.0, 0.0]),
                    _comp("cart-1", [1.0, 0.5, 0.0])],
        edges=[],
        ground=["upright-1"],
        coordinate_systems=[_coord("Origin_global", [0.0, 0.0, 0.0]),
                            _coord("rack_frame", [1.0, 0.0, 0.0]),
                            _coord("upright_frame", [1.0, 0.0, 0.2]),
                            _coord("cart_frame", [1.0, 0.5, 0.0])],
        reference_axes=[ReferenceAxisState(
            name="cart_axis", document_point=[1.0, 0.5, 0.0],
            document_direction=[1.0, 0.0, 0.0])],
        sw2urdf_config_xml=xml,
    )


def _build(xml, **config):
    return build_model(_rack_graph(xml),
                       config={"sw2urdf_config": "require", "up_axis": "y",
                               **config})


def test_frame_root_and_grouping_link_keep_the_configured_tree():
    model = _build(_rack_payload())
    assert model.base_link == "base_link"
    tree = {j.name: (j.parent, j.child, j.jtype) for j in model.joints}
    assert tree == {
        "rack_01_joint": ("base_link", "rack_01", "fixed"),
        "upright_01_joint": ("rack_01", "upright_01", "fixed"),
        "cart_01_joint": ("rack_01", "cart_01", "prismatic"),
    }
    # a grouping link with children is a link of the tree, not a port
    assert "rack_01" not in {p.name for p in model.ports}


def test_frame_links_sit_at_their_coordinate_systems():
    model = _build(_rack_payload())
    by_name = {j.name: j for j in model.joints}
    np.testing.assert_allclose(by_name["rack_01_joint"].xyz, [1.0, 0.0, 0.0],
                               atol=1e-9)
    np.testing.assert_allclose(by_name["upright_01_joint"].xyz,
                               [0.0, 0.0, 0.2], atol=1e-9)
    np.testing.assert_allclose(by_name["cart_01_joint"].xyz, [0.0, 0.5, 0.0],
                               atol=1e-9)
    np.testing.assert_allclose(by_name["cart_01_joint"].axis, [1.0, 0.0, 0.0])


def test_frame_links_carry_no_geometry():
    model = _build(_rack_payload())
    frames = {c.link_name: c for c in model.components
              if c.link_name in ("base_link", "rack_01")}
    assert set(frames) == {"base_link", "rack_01"}
    for comp in frames.values():
        assert comp.frame_only
        assert comp.mesh_file is None


def test_a_component_less_leaf_is_still_a_port():
    xml = _payload(_link(
        "base_link", "upright-1@shelf", _joint("", "", "upright_frame"), [
            _link("tool0", None, _joint("tool0_joint", "fixed",
                                        "cart_frame")),
        ]))
    graph = _rack_graph(xml)
    graph.components = graph.components[:1]
    model = build_model(graph, config={"sw2urdf_config": "require"})
    assert "tool0" in {p.name for p in model.ports}


def test_zero_payload_mass_is_not_reported(capsys):
    from sw2robot.exporter.sw2urdf_import import parse_sw2urdf_payload

    zero = '''<ChildElements>
        <URDFElement i:type="Inertial">
          <Attributes/>
          <ChildElements>
            <URDFElement i:type="Mass">
              <Attributes>
                <Attribute><AttributeType>value</AttributeType><Value>0</Value></Attribute>
              </Attributes>
            </URDFElement>
          </ChildElements>
        </URDFElement>
      </ChildElements>'''
    xml = _payload(_link("base_link", None, zero))
    parsed = parse_sw2urdf_payload(xml)
    assert parsed["root"]["inertial"] is None
    assert "not positive" not in capsys.readouterr().out
