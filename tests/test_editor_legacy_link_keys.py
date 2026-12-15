"""Legacy joints.yaml link keys in the web editor."""

import numpy as np
import pytest

from sw2robot.editor.webserver import _link_names_inverse
from sw2robot.exporter.model import Component, to_graph_state
from sw2robot.exporter.names import package_names


def _component(name, link_name, *, fixed=False):
    return Component(
        name=name, link_name=link_name, part_path=None, is_subassembly=False,
        world=np.eye(4), fixed=fixed, dof=0,
        sw_mass=1.0, sw_com=[0, 0, 0], sw_inertia=[1, 0, 0, 1, 0, 1],
    )


def test_package_names_resolve_legacy_link_keys(tmp_path):
    base = _component("Base-1", "base_link", fixed=True)
    arm = _component("座標系1-3", "ZuoBiaoXi1_3")
    graph = to_graph_state([base, arm], {}, [base.name], "demo", "demo.SLDASM")
    graph.save(str(tmp_path / "graph.json"))
    txt = (
        "link_names: {c_1_3: distal}\n"
        "joints:\n"
        "  - parent: base_link\n"
        "    child: c_1_3\n"
        "    type: fixed\n"
    )

    inverse = package_names(txt, tmp_path).link_keys
    assert inverse["distal"] == "ZuoBiaoXi1_3"
    assert inverse["c_1_3"] == "ZuoBiaoXi1_3"
    assert package_names(txt, tmp_path).link_row_refs["distal"] == "c_1_3"
    assert package_names(txt).link_keys["distal"] == "c_1_3"


@pytest.mark.parametrize(("cad_name", "link_name", "legacy_key"), [
    ("座標系A-3", "ZuoBiaoXiA_3", "A_3"),
    ("測試零件2-3", "CeShiLingJian2_3", "c_2_3"),
])
def test_link_names_inverse_resolves_legacy_link_keys(
        tmp_path, cad_name, link_name, legacy_key):
    base = _component("Base-1", "base_link", fixed=True)
    arm = _component(cad_name, link_name)
    graph = to_graph_state([base, arm], {}, [base.name], "demo", "demo.SLDASM")
    graph.save(str(tmp_path / "graph.json"))
    txt = (
        f"link_names: {{{legacy_key}: distal}}\n"
        "joints:\n"
        "  - parent: base_link\n"
        f"    child: {legacy_key}\n"
        "    type: fixed\n"
    )

    inverse = _link_names_inverse(txt, tmp_path)
    assert inverse["distal"] == link_name
    assert inverse[legacy_key] == link_name
    assert _link_names_inverse(txt, tmp_path, joint_entries=True)["distal"] == legacy_key
    assert _link_names_inverse(txt)["distal"] == legacy_key
