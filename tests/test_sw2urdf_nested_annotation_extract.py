"""The extract reads each sub-assembly's own SW2URDF annotation (#18).

The parent build can only reuse a module's annotation if the extract keeps
it: the attribute of every sub-assembly document lands in its ``SubGraph``,
with the PIDs resolved inside that document, and a part document's own
attribute lands in ``GraphState.part_sw2urdf_config_xml``.
"""
from copy import copy
from types import SimpleNamespace

import pytest
from sw2urdf_folder import _ConfigurationFolder
from test_sw2urdf_attribute_by_parameters import (
    _add_in_attribute,
    _Feature,
)
from test_sw2urdf_attribute_lookup import _attribute, _Document, _folder

from sw2robot.exporter.model import extract_subgraphs, to_graph_state
from sw2robot.exporter.state import GraphState

SLIDER = r"C:\cad\slider_module.SLDASM"
PAYLOAD = '<Link xmlns="http://schemas.datacontract.org/2004/07/SW2URDF">slider</Link>'
MARKER = "URDF Export Configuration (v1.4)"


class _SubDocument(_Document):
    def GetComponents(self, _top_level_only):
        return []


class _Component:
    def __init__(self, name, doc):
        self.Name2 = name
        self._doc = doc

    def GetModelDoc2(self):
        return self._doc


class _Assembly:
    def __init__(self, components):
        self._components = components

    def GetComponents(self, _top_level_only):
        return self._components


class _Comp:
    name = "slider_group-1"
    part_path = SLIDER
    is_subassembly = True
    configuration = None
    color = None


@pytest.fixture(autouse=True)
def _no_com(monkeypatch):
    from sw2robot.exporter.modelparts import com_document, com_parts

    for reader in (com_parts, com_document):
        monkeypatch.setattr(reader, "as_iface", lambda obj, _name: obj)
    monkeypatch.setattr("sw2robot.exporter.mesh.as_iface", lambda obj, _name: obj)
    monkeypatch.setattr(com_document, "extract_components", lambda *a, **k: [])
    monkeypatch.setattr(com_document, "build_mate_graph", lambda *a, **k: ([], []))
    monkeypatch.setattr(com_document, "resolve_sw2urdf_pids",
                        lambda _doc, xml: {"platform-1@slider_module": "platform-1"}
                        if xml else {})


def test_a_sub_assembly_attribute_is_extracted():
    sub_doc = _SubDocument([_folder(), _attribute(MARKER, PAYLOAD)])
    top = _Assembly([_Component("slider_group-1", sub_doc)])
    annotations = {}
    subgraphs = extract_subgraphs(top, [_Comp()], sw2urdf_out=annotations)
    assert SLIDER in subgraphs
    assert annotations[SLIDER] == {
        "marker": MARKER, "config_xml": PAYLOAD,
        "pid_names": {"platform-1@slider_module": "platform-1"}}


def test_a_sub_assembly_without_an_attribute_records_none():
    sub_doc = _SubDocument([_folder("Origin")])
    top = _Assembly([_Component("slider_group-1", sub_doc)])
    annotations = {}
    extract_subgraphs(top, [_Comp()], sw2urdf_out=annotations)
    assert SLIDER not in annotations


class _MultiConfigDocument(_SubDocument):
    def __init__(self, features):
        super().__init__(features)
        self.switch_requests = []

    def ShowConfiguration2(self, configuration):
        self.switch_requests.append(configuration)
        return False


@pytest.mark.parametrize(("configuration", "active", "expected"), [
    ("Folded", "Default", "<Link>folded</Link>"),
    ("Missing", "Missing", "<Link>shared</Link>"),
    ("Missing", "Default", "<Link>shared</Link>"),
])
def test_subgraph_annotation_uses_instance_configuration(configuration, active, expected):
    default = _add_in_attribute("<Link>default</Link>")
    folded = _add_in_attribute("<Link>folded</Link>", name="Folded")
    shared = _add_in_attribute("<Link>shared</Link>", name="Legacy")
    shared.Name = default.Name
    default.GetID = lambda: 1
    folded.GetID = lambda: 2
    shared.GetID = lambda: 3
    folder = _Feature("URDF Export Configuration", "FtrFolder",
                      _ConfigurationFolder([default, folded]))
    # The flat scan can return separate wrappers for the same folder features.
    sub_doc = _MultiConfigDocument([folder, copy(default), copy(folded), shared])
    sub_doc.ConfigurationManager = SimpleNamespace(
        ActiveConfiguration=SimpleNamespace(Name=active))
    top = _Assembly([_Component("slider_group-1", sub_doc)])
    comp = _Comp()
    comp.configuration = configuration
    annotations = {}

    subgraphs = extract_subgraphs(top, [comp], sw2urdf_out=annotations)
    graph = to_graph_state(
        [], [], [], "fixture", "fixture.SLDASM", subassemblies=subgraphs,
        subassembly_sw2urdf=annotations)

    assert graph.subassemblies[SLIDER].sw2urdf_config_xml == expected
    assert sub_doc.switch_requests == ([] if active == configuration else [configuration])


def test_the_graph_keeps_every_nested_annotation():
    graph = to_graph_state(
        [], [], [], "line", "line.SLDASM",
        subassemblies={SLIDER: ([], [], [])},
        subassembly_sw2urdf={SLIDER: {
            "marker": MARKER, "config_xml": PAYLOAD,
            "pid_names": {"platform-1@slider_module": "platform-1"}}},
        part_sw2urdf_config_xml={r"C:\cad\sensor.SLDPRT": PAYLOAD})
    sub = graph.subassemblies[SLIDER]
    assert sub.sw2urdf_config_xml == PAYLOAD
    assert sub.sw2urdf_pid_names == {"platform-1@slider_module": "platform-1"}
    assert graph.part_sw2urdf_config_xml == {r"C:\cad\sensor.SLDPRT": PAYLOAD}
    # and it survives a save/load round trip
    again = GraphState.model_validate_json(graph.model_dump_json())
    assert again.subassemblies[SLIDER].sw2urdf_config_xml == PAYLOAD
    assert again.part_sw2urdf_config_xml == graph.part_sw2urdf_config_xml



def test_part_feature_scan_reads_and_clears_the_annotation():
    from sw2robot.exporter.model import extract_part_reference_geometry

    path = "sensor.SLDPRT"
    annotations = {}
    annotated = _Document([_attribute(MARKER, PAYLOAD)])
    assert extract_part_reference_geometry(
        annotated, sw2urdf_out=annotations, part_path=path) == ([], [])
    assert annotations == {path: PAYLOAD}

    extract_part_reference_geometry(
        _Document([_folder("Origin")]), sw2urdf_out=annotations, part_path=path)
    assert annotations == {}
