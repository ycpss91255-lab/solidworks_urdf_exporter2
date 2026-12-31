"""CAD marker metadata through the build and export paths."""
import json
import xml.etree.ElementTree as ET
from zipfile import ZipFile

import numpy as np
import pytest
from test_expand import make_graph
from test_reference_axis_override import _welded_graph
from test_sw2urdf_config import _graph as sw2urdf_graph

from sw2robot.exporter.model import build_model
from sw2robot.exporter.state import ReferenceAxisState
from sw2robot.exporter.urdf_writer import render_urdf
from sw2robot.exporter.variant import (
    JointSpec,
    LinkSpec,
    VariantSpec,
    _pose_matrix,
    expanded_model,
    parse_variant,
    plan_variant,
    variant_model,
)


def _axis(name, point, direction):
    return ReferenceAxisState(name=name, document_point=point,
                              document_direction=direction)


def _urdf(model, tmp_path):
    text, _ = render_urdf(model, tmp_path / "urdf" / "robot.urdf")
    return ET.fromstring(text, parser=ET.XMLParser(
        target=ET.TreeBuilder(insert_comments=True)))


def _comments(node, key):
    prefix = f"sw2robot-{key}: "
    return [json.loads(child.text.strip()[len(prefix):]) for child in node
            if child.tag is ET.Comment and child.text.strip().startswith(prefix)]


@pytest.fixture
def nested_graph():
    graph = make_graph()
    instance = graph.components[1]
    rotate = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])
    pose = instance.world_matrix()
    pose[:3, :3] = rotate
    instance.world = pose.ravel().tolist()
    sub = graph.subassemblies[instance.part_path]
    sub.reference_axes = [_axis("housing", [0, 0.025, 0], [1, 0, 0])]
    part = sub.components[0]
    part.part_path = "housing.SLDPRT"
    pose = part.world_matrix()
    pose[:3, :3] = rotate
    part.world = pose.ravel().tolist()
    graph.part_reference_axes[part.part_path] = [
        _axis("bearing--guide", [0.01, 0, 0], [1, 0, 0])]
    return graph


def test_nested_part_and_subassembly_axes_follow_their_instance(nested_graph):
    model = expanded_model(nested_graph, base_hint="plate-1")
    axes = {label: (link, point, direction)
            for link, label, point, direction in model.reference_axes}
    component = next(c for c in model.components if c.name == "servo-1/case-1")
    joint = next(j for j in model.joints if j.child == component.link_name)
    assert joint.parent == model.base_link
    origin = _pose_matrix(joint.xyz, joint.rpy)
    for label, point, direction in [
            ("housing <servo-1>", [0.075, 0, 0], [0, 1, 0]),
            ("bearing--guide <servo-1/case-1>", [0.09, 0, 0], [-1, 0, 0])]:
        link, local_point, local_direction = axes[label]
        assert link == component.link_name
        np.testing.assert_allclose(origin[:3, :3] @ local_point + origin[:3, 3],
                                   point, atol=1e-8)
        np.testing.assert_allclose(origin[:3, :3] @ local_direction,
                                   direction, atol=1e-8)


def test_lumped_link_axes_keep_their_world_pose(nested_graph, tmp_path):
    model = expanded_model(nested_graph, base_hint="plate-1")
    before = _urdf(model, tmp_path)
    carrier, label, point, direction = next(
        axis for axis in _comments(before, "cad-axis") if axis[1].startswith("bearing"))
    assert carrier != model.root_link_name
    joint = before.find(f"joint/child[@link='{carrier}']/../origin")
    pose = _pose_matrix([float(x) for x in joint.get("xyz").split()],
                        [float(x) for x in joint.get("rpy").split()])
    model.lumped_links = [carrier]
    axes = []
    text, _ = render_urdf(model, tmp_path / "urdf" / "robot.urdf", cad_axes=axes)
    after = ET.fromstring(text)
    assert after.find(f"link[@name='{carrier}']") is None
    owner, _, new_point, new_direction = next(
        axis for axis in axes if axis[1] == label)
    assert owner == model.root_link_name
    np.testing.assert_allclose(new_point, pose[:3, :3] @ point + pose[:3, 3],
                               atol=1e-8)
    np.testing.assert_allclose(new_direction, pose[:3, :3] @ direction,
                               atol=1e-8)


def test_variant_axis_labels_move_to_the_collapsed_link(nested_graph, tmp_path):
    model = expanded_model(nested_graph, base_hint="plate-1")
    spec = parse_variant("compact", {"subassemblies": {"servo-1": "no_expand"}})
    plan = plan_variant(model, nested_graph, spec)
    variant = variant_model(model, plan)
    axes = _comments(_urdf(variant, tmp_path), "cad-axis")
    assert {(owner, label) for owner, label, *_ in axes} == {
        ("servo_1", "housing <servo-1>"),
        ("servo_1", "bearing--guide <servo-1/case-1>"),
    }
    frame = plan.frames["servo_1"]
    _, _, point, direction = next(axis for axis in axes if axis[1].startswith("bearing"))
    np.testing.assert_allclose(frame[:3, :3] @ point + frame[:3, 3],
                               [0.09, 0, 0], atol=1e-8)
    np.testing.assert_allclose(frame[:3, :3] @ direction, [-1, 0, 0], atol=1e-8)


@pytest.mark.parametrize("axis_dir", [None, [0, 0, 1]])
def test_sw2urdf_joint_row_only_identifies_the_axis_it_uses(axis_dir, tmp_path):
    row = {"parent": "base_link-1", "child": "hip_link-1", "type": "revolute"}
    if axis_dir is not None:
        row["axis_dir"] = axis_dir
    model = build_model(sw2urdf_graph(), config={"joints": [row]})
    joint = _urdf(model, tmp_path).find("joint[@name='hip_y']")
    assert _comments(joint, "joint-axis") == (["hip_y"] if axis_dir is None else [])
    if axis_dir is not None:
        assert joint.find("axis").get("xyz") == "0 0 1"


@pytest.mark.parametrize(("joint", "sources"), [
    (JointSpec(), ["elbow"]),
    (JointSpec(axis_reference="elbow"), ["elbow"]),
    (JointSpec(axis=[1, 0, 0]), []),
])
def test_variant_joint_source_matches_the_selected_axis(joint, sources, tmp_path):
    graph = _welded_graph()
    graph.reference_axes = [_axis("elbow", [0, 0, 0], [0, 0, 1])]
    config = {"axis_joints": [{"axis": "elbow", "parent": "frame-1", "child": "arm-1"}]}
    model = build_model(graph, config=config)
    spec = VariantSpec(name="checked", links={"arm_1": LinkSpec(joint=joint)})
    variant = variant_model(model, plan_variant(model, graph, spec))
    result = _urdf(variant, tmp_path).find("joint[child]")
    assert _comments(result, "joint-axis") == sources


def test_cached_solve_keeps_the_selected_reference_axis(tmp_path):
    graph = _welded_graph()
    graph.reference_axes = [_axis("elbow", [0, 0, 0], [1, 0, 0])]
    config = {"axis_joints": [{"axis": "elbow", "parent": "frame-1", "child": "arm-1"}]}
    for _ in range(3):
        model = build_model(graph, config=config)
        assert _comments(_urdf(model, tmp_path).find("joint[child]"), "joint-axis") == ["elbow"]


def test_configured_row_axis_precedence_and_marker_provenance(tmp_path):
    graph = _welded_graph()
    graph.reference_axes = [_axis("elbow", [0, 0, 0], [1, 0, 0])]
    row = {"parent": "frame-1", "child": "arm-1", "type": "revolute"}
    config = {"joints": [row]}

    def check_axis(expected):
        joint = _urdf(build_model(graph, config=config), tmp_path).find("joint[child]")
        assert joint.get("type") == "revolute"
        assert joint.find("axis").get("xyz") == expected
        # The row does not declare a marker source, even when it inherits the axis.
        assert _comments(joint, "joint-axis") == []

    check_axis("0 0 1")
    config["axis_joints"] = [{"axis": "elbow", "parent": "frame-1", "child": "arm-1"}]
    check_axis("1 0 0")
    row["axis_dir"] = [0, 1, 0]
    check_axis("0 1 0")


def test_ros_package_keeps_reference_axes_in_working_folder(tmp_path):
    import shutil
    from pathlib import Path

    from sw2robot.editor.core import build_urdf, load_module
    from sw2robot.exporter.ros_export import build_ros_description
    from sw2robot.exporter.state import GraphState
    from sw2robot.exporter.urdf_writer import write_urdf

    example = Path(__file__).resolve().parents[1] / "examples" / "fingertip"
    working = tmp_path / "fingertip"
    shutil.copytree(example, working)
    graph = GraphState.load(working / "graph.json")
    graph.reference_axes = [_axis("Inspection--axis", [0, 0, 0], [1, 0, 0])]
    model = build_model(graph)
    urdf_path = working / "urdf" / "fingertip.urdf"
    write_urdf(model, urdf_path)
    assert "sw2robot-cad-axis:" not in urdf_path.read_text(encoding="utf-8")
    preview, _ = render_urdf(model, urdf_path)
    files = dict(build_ros_description(working, "fingertip", ros_version=2))
    files.update(build_ros_description(
        working, "fingertip", pkg_name="preview", ros_version=2, urdf_text=preview))

    xacros = [contents for name, contents in files.items() if name.endswith(".xacro")]
    assert xacros
    assert all(b"sw2robot-cad-axis:" not in contents for contents in xacros)
    assert not any(Path(name).name.startswith("cad_axes.") for name in files)
    axes = json.loads((working / "cad_axes.fingertip.json").read_text(encoding="utf-8"))["axes"]
    assert len(axes) == 1
    assert axes[0][1] == "Inspection--axis"

    state = load_module(urdf_path)
    assert "sw2robot-cad-axis:" in build_urdf(state, cad_axis_markers=True)
    assert "sw2robot-cad-axis:" not in build_urdf(state)

    model.reference_axes = []
    write_urdf(model, urdf_path)
    assert json.loads((working / "cad_axes.fingertip.json").read_text(encoding="utf-8"))["axes"] == []
    assert "sw2robot-cad-axis:" not in build_urdf(state, cad_axis_markers=True)


@pytest.mark.parametrize("ros_version", [1, 2])
def test_exported_package_has_no_cad_marker_comments(tmp_path, ros_version):
    from sw2robot.editor.core import (
        build_urdf,
        export_ros_package,
        load_module,
        register_module,
    )
    from sw2robot.editor.webserver import _rename_in_urdf
    from sw2robot.exporter.ros_export import build_ros_description
    from sw2robot.exporter.urdf_writer import read_cad_markers, write_urdf

    graph = _welded_graph()
    graph.reference_axes = [_axis("ElbowAxis", [0, 0, 0], [0, 0, 1])]
    model = build_model(graph, config={
        "axis_joints": [{"axis": "ElbowAxis", "parent": "frame-1", "child": "arm-1"}],
    })
    model.components[0].cad_frame = "InspectionMount"
    master_note = "; mimic master x1 (four-bar loop closure)"
    next(joint for joint in model.joints if joint.reference_axis).geo_note += master_note
    path = tmp_path / "urdf" / "robot.urdf"
    legacy, _ = render_urdf(model, path)
    markers = [f"sw2robot-{kind}:" for kind in ("cad-axis", "joint-axis", "cad-frame")]
    assert all(marker in legacy for marker in markers)
    write_urdf(model, path)
    assert all(marker not in path.read_text(encoding="utf-8") for marker in markers)
    owner = read_cad_markers(path)["axes"][0][0]
    assert _rename_in_urdf(tmp_path, "urdf/robot.urdf", "link", owner, "renamed_link")
    joint = next(iter(read_cad_markers(path)["joint_axes"]))
    assert _rename_in_urdf(tmp_path, "urdf/robot.urdf", "joint", joint, "renamed_joint")
    view = ET.fromstring(build_urdf(load_module(path), cad_axis_markers=True),
                         parser=ET.XMLParser(target=ET.TreeBuilder(insert_comments=True)))
    assert _comments(view, "cad-axis")[0][0] == "renamed_link"
    assert _comments(view.find("link[@name='renamed_link']"), "cad-frame") == ["InspectionMount"]
    assert _comments(view.find("joint[@name='renamed_joint']"), "joint-axis") == ["ElbowAxis"]
    for source in (None, legacy):
        files = dict(build_ros_description(
            tmp_path, "robot", ros_version=ros_version, urdf_text=source))
        assert any(name.endswith(".urdf") for name in files)
        if ros_version == 2:
            entry = ET.fromstring(files["robot_description/urdf/robot_description.urdf.xacro"])
            macro = entry.find("{http://ros.org/wiki/xacro}macro[@name='robot_description']")
            assert macro is not None
        assert not any("cad_axes." in name for name in files)
        assert all(marker.encode() not in data
                   for name, data in files.items() for marker in markers), [
                       name for name, data in files.items()
                       if any(marker.encode() in data for marker in markers)]
        assert all(b"ElbowAxis" not in data for data in files.values())
        assert any(master_note.encode() in data for data in files.values())

    if ros_version == 2:
        registered = register_module(load_module(path), tmp_path / "registry")
        assert read_cad_markers(registered) == read_cad_markers(path)
        path.write_text(legacy, encoding="utf-8")
        output = export_ros_package(load_module(path), tmp_path / "robot.zip")
        with ZipFile(output) as archive:
            descriptions = [archive.read(name) for name in archive.namelist()
                            if name.endswith((".urdf", ".xacro"))]
        assert descriptions
        assert all(marker.encode() not in data
                   for data in descriptions for marker in [*markers, "ElbowAxis"])
