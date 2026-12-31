"""Synthetic checks for SolidWorks solving and concentric lock rotation."""
import hashlib
import xml.etree.ElementTree as ET
from types import SimpleNamespace

import pytest
from test_classify_geo import O, Z, coinc_planes, conc, dup
from test_expand import _comp, _edge, make_graph
from urdf_provenance import without_link_key_stamps

from sw2robot.exporter import report
from sw2robot.exporter.cad_motion import inventory, read_overrides
from sw2robot.exporter.jointcfg import ConfigError, validate
from sw2robot.exporter.mate_relation import (
    LOOSE,
    RIGID,
    mate_records,
    mate_relation,
)
from sw2robot.exporter.model import (
    build_mate_graph,
    build_model,
    capture_deep_worlds,
    extract_components,
    to_graph_state,
)
from sw2robot.exporter.state import GraphState, MateGeo, SubGraph
from sw2robot.exporter.urdf_writer import write_urdf
from sw2robot.exporter.variant import build_variant


def test_extraction_records_solving_per_instance(monkeypatch, tmp_path):
    monkeypatch.setattr("sw2robot.exporter.modelparts.com_parts.as_iface", _no_wrap)
    parts = [SimpleNamespace(Name2=name, GetPathName=path, Solving=mode)
             for name, path, mode in [
                 ("rigid", "unit.SLDASM", 0), ("flexible", "unit.SLDASM", 1),
                 ("unknown", "unit.SLDASM", -1), ("part", "pin.SLDPRT", -1),
             ]]
    doc = SimpleNamespace(GetComponents=lambda _: parts)
    graph = to_graph_state(extract_components(doc), {}, set(), "test", "t.SLDASM")
    path = tmp_path / "graph.json"
    graph.save(str(path))
    reloaded = GraphState.load(str(path))
    assert {c.name: c.model_dump().get("solving") for c in reloaded.components} == {
        "rigid": "rigid", "flexible": "flexible", "unknown": None, "part": None,
    }


def test_extraction_records_solving_in_root_context(monkeypatch, tmp_path):
    monkeypatch.setattr("sw2robot.exporter.modelparts.com_document.as_iface", _no_wrap)
    parts = [SimpleNamespace(Name2=name, Solving=mode, Visible=True)
             for name, mode in [("a-1/inner-1", 0), ("a-2/inner-1", 1),
                                ("a-1/inner-1/part-1", -1)]]
    solving = {}
    capture_deep_worlds(SimpleNamespace(GetComponents=lambda _: parts),
                        solving_out=solving)
    graph = to_graph_state([], {}, set(), "test", "t.SLDASM", deep_solving=solving)
    path = tmp_path / "graph.json"
    graph.save(str(path))
    assert GraphState.load(str(path)).deep_solving == {
        "a-1/inner-1": "rigid", "a-2/inner-1": "flexible",
    }


@pytest.mark.parametrize("locked", [True, False])
def test_extraction_records_concentric_lock(monkeypatch, tmp_path, locked):
    # GetMates' IMate2 has no feature data: the option is read from the
    # mate feature and matched to the mate by its entities
    monkeypatch.setattr("sw2robot.exporter.modelparts.com_parts.as_iface", _no_wrap)
    a, b = (SimpleNamespace(Name2=name) for name in ("a", "b"))

    def entities(axis_x):
        return [SimpleNamespace(ReferenceComponent=c, ReferenceType=4,
                                EntityParams=[axis_x, 0, 0, 0, 0, 1, 0.01])
                for c in (a, b)]

    hinge = SimpleNamespace(Type=1, GetMateEntityCount=lambda: 2,
                            MateEntity=entities(0.0).__getitem__)
    pin = SimpleNamespace(Type=1, GetMateEntityCount=lambda: 2,
                          MateEntity=entities(0.05).__getitem__)

    def feature(mate, lock, nxt=None):
        return SimpleNamespace(
            GetTypeName2="MateConcentric", GetSpecificFeature2=mate,
            GetDefinition=SimpleNamespace(LockRotation=lock),
            GetNextSubFeature=nxt)

    group = SimpleNamespace(
        GetTypeName2="MateGroup",
        GetFirstSubFeature=feature(pin, False, feature(hinge, locked)),
        GetNextFeature=None)
    a.GetMates = b.GetMates = lambda: [hinge, pin]
    adjacency, ground = build_mate_graph(
        SimpleNamespace(GetComponents=lambda _: [a, b], FirstFeature=group),
        [SimpleNamespace(name=name) for name in ("a", "b")],
    )
    graph = to_graph_state([], adjacency, ground, "test", "t.SLDASM")
    path = tmp_path / "graph.json"
    graph.save(str(path))
    edge, = GraphState.load(str(path)).edges
    by_x = {m.points[0][0]: m.lock_rotation for m in edge.mates}
    assert by_x == {0.0: locked, 0.05: False}


def _graph(solving=None, locked=None):
    data = make_graph().model_dump()
    if solving:
        data["components"][1]["solving"] = solving
    if locked is not None:
        sub, = data["subassemblies"].values()
        for mate in sub["edges"][0]["mates"]:
            if mate["type"] == "CONCENTRIC":
                mate["lock_rotation"] = locked
    return GraphState.model_validate(data)


@pytest.mark.parametrize(("solving", "locked", "movable"), [
    ("rigid", None, False), ("flexible", None, True), ("flexible", True, False),
    ("flexible", False, True), (None, None, True),
])
def test_native_and_variant_auto(solving, locked, movable):
    graph = _graph(solving, locked)
    switches = {"honor_solve_as_rigid": solving is not None, "honor_lock_rotation": locked is not None}
    model = build_model(graph, config={"base": "plate-1", **switches})
    assert any(j.jtype == "revolute" for j in model.joints) is movable
    assert any(c.name == "servo-1/horn-1" for c in model.components) is movable

    model, _ = build_variant(graph, {
        "base": "plate-1", **switches, "variants": {"v": {"default": "auto"}},
    }, "v")
    assert any(j.jtype == "revolute" for j in model.joints) is movable
    assert bool(model.lumped_links) is not movable


@pytest.mark.parametrize(("solving", "locked"), [("rigid", None), ("flexible", True)])
def test_explicit_expansion_keeps_internal_joint_fixed(solving, locked):
    graph = _graph(solving, locked)
    model = build_model(graph, config={"base": "plate-1", "expand": ["servo-1"],
                                       "honor_solve_as_rigid": True,
                                       "honor_lock_rotation": locked is not None})
    assert any(c.name == "servo-1/horn-1" for c in model.components)
    joint, = [j for j in model.joints if j.child == "servo_1__horn_1"]
    assert joint.jtype == "fixed"


def test_auto_uses_each_nested_occurrences_solving_mode():
    graph = make_graph()
    plate, servo = graph.components
    wrapper_path = "wrapper.SLDASM"
    graph.subassemblies[wrapper_path] = SubGraph(
        components=[servo], edges=[], ground=[servo.name],
    )
    graph.components = [plate,
                        _comp("wrapper-1", "wrapper_1", sub=True, path=wrapper_path),
                        _comp("wrapper-2", "wrapper_2", sub=True, path=wrapper_path)]
    graph.edges = []
    graph.deep_solving = {
        "wrapper-1/servo-1": "rigid",
        "wrapper-2/servo-1": "flexible",
    }
    model = build_model(graph, config={"base": "plate-1", "honor_solve_as_rigid": True})
    assert {c.name for c in model.components} == {
        "plate-1", "wrapper-1", "wrapper-2/servo-1/case-1", "wrapper-2/servo-1/horn-1",
    }
    assert [j.child for j in model.joints if j.jtype == "revolute"] == [
        "wrapper_2__servo_1__horn_1",
    ]


@pytest.mark.parametrize(("outer", "expected"), [("rigid", "fixed"), ("flexible", "revolute")])
def test_expanded_wrapper_constrains_its_flexible_servo(outer, expected):
    graph = make_graph()
    plate, servo = graph.components
    path = "wrapper.SLDASM"
    graph.subassemblies[path] = SubGraph(components=[servo], edges=[], ground=[servo.name])
    wrapper = _comp("wrapper-1", "wrapper_1", sub=True, path=path)
    wrapper.solving = outer
    graph.components = [plate, wrapper]
    graph.edges = []
    graph.deep_solving = {"wrapper-1/servo-1": "flexible"}
    model = build_model(graph, config={"base": "plate-1", "honor_solve_as_rigid": True,
                                       "expand": ["wrapper-1", "servo-1"]})
    horn, = [j for j in model.joints if j.child == "wrapper_1__servo_1__horn_1"]
    assert horn.jtype == expected


def test_expanded_rigid_unit_can_rotate_at_its_external_mate():
    graph = _graph(solving="rigid")
    graph.edges = [_edge("plate-1", "servo-1", dup(conc(O, Z), coinc_planes(O, Z)),
                         owners_of={0: "plate-1", 1: "servo-1/case-1"})]
    model = build_model(graph, config={"base": "plate-1", "honor_solve_as_rigid": True,
                                       "expand": ["servo-1"]})
    assert {j.child: j.jtype for j in model.joints} == {
        "servo_1__case_1": "revolute", "servo_1__horn_1": "fixed",
    }


def test_legacy_urdf_only_drops_bodiless_case_inertia(tmp_path):
    legacy_json = make_graph().model_dump_json(exclude_none=True, exclude={"deep_solving"})
    graph = GraphState.model_validate_json(legacy_json)
    model = build_model(graph, config={"base": "plate-1"})
    path = tmp_path / "legacy.urdf"
    write_urdf(model, str(path))
    urdf = path.read_bytes()
    # Upstream now keeps a fixed, empty child as a frame. Restore its former
    # placeholder in a control export to check every other byte against main.
    root = ET.fromstring(urdf)
    case = root.find("link[@name='servo_1__case_1']")
    assert case is not None and case.find("inertial") is None
    child = next(c for c in model.components if c.link_name == "servo_1__case_1")
    assert child.bodiless and child.frame_only
    child.frame_only = False
    write_urdf(model, str(path))
    urdf = path.read_bytes()
    assert hashlib.sha256(without_link_key_stamps(urdf)).hexdigest() == (
        "a9b653aa0acbfd53a5cd90f2650a50bcec63d137f4be3a7ab70cbe2e0a632d23"
    )


@pytest.mark.parametrize(("block", "key", "value"), [
    ("solving", "servo-1", "rigid"),
    ("lock_rotation", '["servo-1","case-1","horn-1",1]', True),
])
def test_motion_override_removes_inferred_rotation(block, key, value, tmp_path):
    graph = _graph("flexible", False)
    source = graph.model_dump_json()
    cfg = {"base": "plate-1"}

    def urdf(config):
        model = build_model(graph, config=config)
        path = tmp_path / "t.urdf"
        write_urdf(model, str(path))
        return path.read_bytes()

    before = urdf(cfg)
    assert b'type="revolute"' in before
    assert b'type="revolute"' not in urdf({**cfg, block: {key: value}})
    assert urdf({**cfg, block: {}}) == before
    assert graph.model_dump_json() == source


def test_motion_overrides_can_enable_rotation():
    graph = _graph("rigid", True)
    cfg = {**HONOR, "base": "plate-1", "solving": {"servo-1": "flexible"},
           "lock_rotation": {'["servo-1","case-1","horn-1",1]': False}}
    assert not any(j.jtype == "revolute" for j in build_model(graph, config=HONOR).joints)
    model, _ = build_variant(graph, {
        **cfg, "variants": {"v": {"default": "auto"}},
    }, "v")
    assert [j.child for j in model.joints if j.jtype == "revolute"] == [
        "servo_1__horn_1",
    ]


@pytest.mark.parametrize("kind", ["solving", "lock_rotation"])
def test_motion_overrides_are_per_nested_instance(kind):
    graph = _graph("flexible", False)
    plate, servo = graph.components
    wrapper = "wrapper.SLDASM"
    graph.subassemblies[wrapper] = SubGraph(
        components=[servo], edges=[], ground=[servo.name],
    )
    graph.components = [
        plate, _comp("left-1", "left_1", sub=True, path=wrapper),
        _comp("right-1", "right_1", sub=True, path=wrapper),
    ]
    graph.edges[0].mates = None
    graph.edges[0].b = "left-1"
    rows = inventory(graph, read_overrides({}))[kind]
    key = next(row["key"] for row in rows
               if row["key"] == "left-1/servo-1" or row.get("instance") == "left-1/servo-1")
    value = "rigid" if kind == "solving" else True
    config = {"base": "plate-1", kind: {key: value}}
    assert inventory(graph, read_overrides(config))["stale_overrides"] == {
        "solving": {}, "lock_rotation": {},
    }
    model = build_model(graph, config=config)
    assert [j.child for j in model.joints if j.jtype == "revolute"] == [
        "right_1__servo_1__horn_1",
    ]


HONOR = {"honor_solve_as_rigid": True, "honor_lock_rotation": True}


def test_explicit_switches_control_inventory_and_build():
    graph = _graph("rigid", True)
    overrides = read_overrides({})
    off = dict.fromkeys(HONOR, False)
    rows = inventory(graph, overrides, off)
    assert rows["solving"][0]["effective"] == "flexible"
    lock = next(r for r in rows["lock_rotation"] if r["instance"] == "servo-1")
    assert lock["cad"] is True and lock["effective"] is False
    assert any(j.jtype == "revolute" for j in build_model(graph, config={"base": "plate-1", **off}).joints)
    rows = inventory(graph, overrides, HONOR)
    assert rows["solving"][0]["effective"] == "rigid"
    assert next(r for r in rows["lock_rotation"] if r["key"] == lock["key"])["effective"] is True


def _no_wrap(obj, _iface, **_kw):
    return obj


@pytest.mark.parametrize(("solving", "locked"), [
    ("rigid", True), ("rigid", False), ("flexible", True)])
def test_switches_can_be_turned_off(tmp_path, solving, locked):
    # Explicit opt-out must give the same URDF as a graph without CAD settings.
    def urdf(graph, name):
        path = tmp_path / name
        write_urdf(build_model(graph, config={"base": "plate-1", **dict.fromkeys(HONOR, False)}), str(path))
        return path.read_bytes()

    graph = _graph(solving, locked)
    model = build_model(graph, config={"base": "plate-1", **dict.fromkeys(HONOR, False)})
    assert any(j.jtype == "revolute" for j in model.joints)
    assert urdf(graph, "flags.urdf") == urdf(make_graph(), "plain.urdf")


@pytest.mark.parametrize("key", list(HONOR))
def test_abnormal_switch_without_recorded_setting_keeps_legacy_motion(key):
    with report.collecting() as notes:
        model = build_model(make_graph(), config={"base": "plate-1", key: True})
    assert any(j.jtype == "revolute" for j in model.joints)
    assert any(key in n.message for n in notes)


def test_switch_with_some_settings_unknown_notes_them():
    graph = _graph("flexible", True)
    sub, = graph.subassemblies.values()
    sub.edges[0].mates[0].lock_rotation = None
    with report.collecting() as notes:
        build_model(graph, config={"base": "plate-1", **HONOR})
    assert any("honor_lock_rotation" in n.message for n in notes)


@pytest.mark.parametrize("value", ["yes", 1, [True]])
def test_switch_must_be_a_boolean(value):
    cfg = {"base": "plate-1", "honor_lock_rotation": value}
    assert any("honor_lock_rotation" in p for p in validate(cfg))
    with pytest.raises(ConfigError, match="honor_lock_rotation"):
        build_model(_graph("flexible", True), config=cfg)


@pytest.mark.parametrize(("nested", "movable"),
                         [("rigid", False), ("flexible", True)])
def test_auto_does_not_look_into_a_nested_rigid_unit(nested, movable):
    graph = make_graph()
    plate, servo = graph.components
    wrapper_path = "wrapper.SLDASM"
    graph.subassemblies[wrapper_path] = SubGraph(
        components=[servo.model_copy(update={"solving": nested})],
        edges=[], ground=[servo.name],
    )
    graph.components = [plate, _comp("wrapper-1", "wrapper_1", sub=True,
                                     path=wrapper_path)]
    graph.edges = []
    model = build_model(graph, config={"base": "plate-1",
                                       "honor_solve_as_rigid": True})
    assert any(j.jtype == "revolute" for j in model.joints) is movable
    assert any(c.name == "wrapper-1/servo-1/horn-1"
               for c in model.components) is movable


def test_lock_rotation_stops_the_turn_and_the_slide():
    mates = [MateGeo(**m, lock_rotation=True) for m in dup(conc(O, Z))]
    free = mate_relation({"types": ["CONCENTRIC"] * 2, "axis": None,
                          "mates": mate_records(mates)})
    locked = mate_relation({"types": ["CONCENTRIC"] * 2, "axis": None,
                            "mates": mate_records(mates, lock_rotation=True)})
    assert free.dof == LOOSE and free.jtype == "revolute"
    assert locked.dof == RIGID and locked.jtype == "fixed"


def test_extraction_records_nested_solving_in_root_context(monkeypatch,
                                                          tmp_path):
    # the root assembly may solve a nested instance apart from the default
    # its parent document saves: record what the root says, per instance
    for module in ("com_parts", "com_document"):
        monkeypatch.setattr(f"sw2robot.exporter.modelparts.{module}.as_iface",
                            _no_wrap)
    comps = [SimpleNamespace(Name2=name, GetPathName=path, Solving=mode,
                             Visible=True)
             for name, path, mode in [
                 ("a-1/inner-1", "inner.SLDASM", 0),
                 ("a-2/inner-1", "inner.SLDASM", 1),
                 ("a-1/inner-1/part-1", "part.SLDPRT", 0),
                 ("a-1", "a.SLDASM", 1)]]
    solving = {}
    capture_deep_worlds(SimpleNamespace(GetComponents=lambda _: comps),
                        solving_out=solving)
    graph = to_graph_state([], {}, set(), "test", "t.SLDASM",
                           deep_solving=solving)
    path = tmp_path / "graph.json"
    graph.save(str(path))
    assert GraphState.load(str(path)).deep_solving == {
        "a-1/inner-1": "rigid", "a-2/inner-1": "flexible"}


def test_root_assembly_mode_of_a_nested_instance_wins():
    # the servo's parent document saves it rigid; the root assembly solves
    # one placed instance flexible and leaves the other rigid
    graph = make_graph()
    plate, servo = graph.components
    wrapper_path = "wrapper.SLDASM"
    graph.subassemblies[wrapper_path] = SubGraph(
        components=[servo.model_copy(update={"solving": "rigid"})],
        edges=[], ground=[servo.name])
    graph.components = [
        plate,
        _comp("wrapper-1", "wrapper_1", sub=True, path=wrapper_path),
        _comp("wrapper-2", "wrapper_2", sub=True, path=wrapper_path)]
    graph.edges = []
    graph.deep_solving = {"wrapper-1/servo-1": "flexible",
                          "wrapper-2/servo-1": "rigid"}
    model = build_model(graph, config={"base": "plate-1",
                                       "honor_solve_as_rigid": True})
    assert [j.child for j in model.joints if j.jtype == "revolute"] == [
        "wrapper_1__servo_1__horn_1"]
    assert "wrapper-2" in {c.name for c in model.components}


# --- joints: rows on parts a switch keeps whole or welds -------------------

Y = [0.0, 1.0, 0.0]
X = [1.0, 0.0, 0.0]
SERVO = "X:/fake/servo_y.SLDASM"
WRAPPER = "X:/fake/wrapper.SLDASM"
HINGE_ROWS = [
    {"parent": "plate-1", "child": "servo-1/case-1", "type": "fixed"},
    {"parent": "servo-1/case-1", "child": "servo-1/horn-1",
     "type": "revolute", "lower": -1.0, "upper": 1.0},
]


def _servo_sub(locked=False, solving=None):
    # the horn turns about +Y on a shaft 12 mm off the case's origin, so
    # neither the axis nor the origin is the +Z default through the horn
    mates = [MateGeo(**m) for m in dup(conc([0, 0, 0.012], Y),
                                       coinc_planes([0, 0.02, 0], Y))]
    for m in mates:
        if m.type == "CONCENTRIC":
            m.lock_rotation = locked
    hinge = _edge("case-1", "horn-1", [])
    hinge.types = [m.type for m in mates]
    hinge.mates = mates
    hinge.axis_point, hinge.axis_dir = [0, 0, 0.012], Y
    servo = _comp("servo-1", "servo_1", sub=True, path=SERVO)
    servo.solving = solving
    sub = SubGraph(components=[_comp("case-1", "case_1"),
                               _comp("horn-1", "horn_1", xyz=(0, 0.02, 0))],
                   edges=[hinge], ground=["case-1"])
    return servo, sub


def _servo_graph(locked=False, solving=None):
    servo, sub = _servo_sub(locked, solving)
    servo.world[3] = 0.1
    mount = _edge("plate-1", "servo-1",
                  dup(conc([0.11, 0, 0], Z), conc([0.09, 0, 0], Z),
                      coinc_planes([0.1, 0, 0], Z)),
                  owners_of={0: "plate-1", 1: "servo-1/case-1"})
    return GraphState(robot_name="t", source_assembly="t.SLDASM",
                      components=[_comp("plate-1", "plate_1"), servo],
                      edges=[mount], ground=["plate-1"],
                      subassemblies={SERVO: sub})


def _moving(model):
    return {j.child: (j.jtype, [round(a, 6) for a in j.axis],
                      [round(v, 6) for v in j.xyz], j.lower, j.upper)
            for j in model.joints if j.jtype != "fixed"}


def _kept_whole_notes(notes):
    return [n.message for n in notes if "keeps whole" in n.message]


@pytest.mark.parametrize(("extra", "why"), [
    ({"honor_lock_rotation": True},
     "honor_lock_rotation: true, and the Lock rotation"),
    ({"no_expand": ["servo-1"]}, "no_expand: names it"),
])
def test_rows_inside_a_kept_whole_unit_are_reported(extra, why):
    graph = _servo_graph(locked=True)
    config = {"base": "servo-1/case-1", "joints": HINGE_ROWS, **extra}
    with report.collecting() as notes:
        model = build_model(graph, config=config)
    assert not _moving(model)
    rows, base = _kept_whole_notes(notes)
    # one message for the unit, naming the row as written, the link that
    # holds its parts, why it is whole and what uses the row
    assert "'servo-1/case-1->servo-1/horn-1' (revolute)" in rows
    assert "plate-1->servo-1/case-1" not in rows
    assert "link 'servo_1'" in rows and why in rows
    assert "expand: [servo-1] uses them" in rows
    assert base.startswith("base: 'servo-1/case-1' lies inside "
                           "sub-assembly 'servo-1'") and why in base
    # following the advice gives the hinge the row asks for
    with report.collecting() as notes:
        model = build_model(graph, config={**config, "expand": ["servo-1"],
                                           "no_expand": []})
    assert not _kept_whole_notes(notes)
    assert _moving(model) == {
        "servo_1__horn_1": ("revolute", Y, [0.0, 0.02, 0.012], -1.0, 1.0)}


def test_a_row_takes_the_mates_of_a_pair_solved_as_rigid():
    plain = _moving(build_model(_servo_graph(), config={
        "base": "plate-1", "joints": HINGE_ROWS}))
    assert plain == {
        "servo_1__horn_1": ("revolute", Y, [0.0, 0.02, 0.012], -1.0, 1.0)}
    rigid = _servo_graph(solving="rigid")
    config = {"base": "plate-1", "joints": HINGE_ROWS,
              "honor_solve_as_rigid": True, "expand": ["servo-1"]}
    with report.collecting() as notes:
        model = build_model(rigid, config=config)
    assert _moving(model) == plain
    assert not any("no CAD axis" in n.message for n in notes)
    # without a row the pair stays welded
    model = build_model(rigid, config={**config, "joints": HINGE_ROWS[:1]})
    assert not _moving(model)
    # a build variant expands it as well
    variant, _ = build_variant(rigid, {
        **config, "variants": {"v": {"default": "expand"}}}, "v")
    assert _moving(variant) == plain


def test_a_row_on_a_rigid_pair_without_a_mate_keeps_the_default(capsys):
    graph = _servo_graph(solving="rigid")
    graph.subassemblies[SERVO].edges = []
    graph.subassemblies[SERVO].ground = ["case-1", "horn-1"]
    build_model(graph, config={"base": "plate-1", "joints": HINGE_ROWS,
                               "honor_solve_as_rigid": True,
                               "expand": ["servo-1"]})
    assert "revolute: no CAD axis, defaulting to world +Z" in \
        capsys.readouterr().out


def test_rows_inside_nested_rigid_units_take_their_mates():
    # a bracket in a rigid wrapper turns the horn of a rigid servo inside
    # it about X; the horn turns on the case about Y
    servo, sub = _servo_sub(solving="rigid")
    bracket = _comp("bracket-1", "bracket_1", xyz=(0, 0.03, 0))
    crank = _edge("bracket-1", "servo-1", dup(conc([0, 0.03, 0.0], X)),
                  owners_of={0: "bracket-1", 1: "servo-1/horn-1"})
    wrapper = SubGraph(components=[bracket, servo], edges=[crank],
                       ground=[servo.name])
    top = _comp("wrapper-1", "wrapper_1", sub=True, path=WRAPPER)
    top.solving = "rigid"
    mount = _edge("plate-1", "wrapper-1",
                  dup(conc([0.01, 0, 0], Z), conc([-0.01, 0, 0], Z),
                      coinc_planes([0, 0, 0], Z)),
                  owners_of={0: "plate-1", 1: "wrapper-1/servo-1/case-1"})
    graph = GraphState(robot_name="t", source_assembly="t.SLDASM",
                       components=[_comp("plate-1", "plate_1"), top],
                       edges=[mount], ground=["plate-1"],
                       subassemblies={SERVO: sub, WRAPPER: wrapper})
    rows = [{"parent": "plate-1", "child": "wrapper-1/servo-1/case-1"},
            {"parent": "wrapper-1/servo-1/case-1",
             "child": "wrapper-1/servo-1/horn-1", "type": "revolute"},
            {"parent": "wrapper-1/servo-1/horn-1",
             "child": "wrapper-1/bracket-1", "type": "revolute"}]
    config = {"base": "plate-1", "joints": rows,
              "expand": ["wrapper-1", "servo-1"]}
    plain = _moving(build_model(graph, config=config))
    assert {k: v[1] for k, v in plain.items()} == {
        "wrapper_1__servo_1__horn_1": Y, "wrapper_1__bracket_1": X}
    rigid = build_model(graph, config={**config,
                                       "honor_solve_as_rigid": True})
    assert _moving(rigid) == plain
