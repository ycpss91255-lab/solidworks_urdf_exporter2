"""Light unit coverage for the post-build dropped-geometry validator's pure
helpers (the full geometry check needs trimesh+scipy+skrobot + a real package
and is exercised end-to-end by the pipeline tests), then the full check on the
bundled examples and small hand-made packages: which part it aligns the CAD
scene on."""
import json
import shutil
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

from sw2robot.exporter.validate import _load_glb_verts, _origin_mat


def test_origin_mat_none_is_identity():
    assert np.allclose(_origin_mat(None), np.eye(4))


def test_origin_mat_reads_xyz_and_rpy():
    el = ET.fromstring('<origin xyz="1 2 3" rpy="0 0 0"/>')
    T = _origin_mat(el)
    assert np.allclose(T[:3, :3], np.eye(3))
    assert np.allclose(T[:3, 3], [1.0, 2.0, 3.0])


def test_origin_mat_applies_rotation():
    # 90 deg about Z: x-axis maps to +y
    el = ET.fromstring(f'<origin xyz="0 0 0" rpy="0 0 {np.pi / 2}"/>')
    T = _origin_mat(el)
    assert np.allclose(T[:3, :3] @ [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], atol=1e-9)


def test_load_glb_verts_missing_returns_none():
    assert _load_glb_verts("does_not_exist_anywhere.glb") is None


# ------------------------------------------ aligning the CAD scene on a part

EXAMPLES = Path(__file__).resolve().parent.parent / "examples"


def _package(tmp_path, example, extra_yaml="", shift=None):
    """``examples/<example>`` built with its joints.yaml plus ``extra_yaml``,
    the whole CAD assembly first moved by ``shift`` (metres) so the base no
    longer sits at the CAD origin.  The check is left for the test to run."""
    from sw2robot.exporter.export import build

    src = EXAMPLES / example
    pkg = tmp_path / example
    (pkg / "meshes").mkdir(parents=True)
    for mesh in (src / "meshes").glob("*.3dxml"):
        shutil.copy(mesh, pkg / "meshes" / mesh.name)
    graph = json.loads((src / "graph.json").read_text(encoding="utf-8"))
    if shift is not None:
        def moved(world):
            world = np.array(world, float).reshape(4, 4)
            world[:3, 3] += shift
            return list(world.flatten())
        for comp in graph["components"]:
            comp["world"] = moved(comp["world"])
        graph["deep_worlds"] = {k: moved(v)
                                for k, v in graph["deep_worlds"].items()}
        for edge in graph["edges"]:
            edge["axis_point"] = list(np.add(edge["axis_point"], shift))
            for mate in edge["mates"]:
                mate["points"] = [list(np.add(pt, shift))
                                  for pt in mate["points"]]
    (pkg / "graph.json").write_text(json.dumps(graph), encoding="utf-8")
    yml = pkg / f"{example}.joints.yaml"
    yml.write_text((src / yml.name).read_text(encoding="utf-8") + extra_yaml,
                   encoding="utf-8")
    build(str(pkg), config_path=str(yml), check_geometry=False)
    return pkg


_MIRROR = """
mirror_limbs:
- {root: thigh_1, plane: xz, prefix: mirrored_}
"""
_SHIFT = (0.3, 0.2, 0.1)


def test_package_reads_utf8_fixtures_under_cp950(tmp_path, monkeypatch):
    read_text = Path.read_text
    fixture = EXAMPLES / "quadruped"

    def read_with_cp950_default(path, encoding=None, **kwargs):
        if path.parent == fixture and encoding is None:
            encoding = "cp950"
        return read_text(path, encoding=encoding, **kwargs)

    monkeypatch.setattr(Path, "read_text", read_with_cp950_default)
    pkg = _package(tmp_path, "quadruped")
    assert (pkg / "urdf" / "quadruped.urdf").is_file()


def _check(pkg, drop=(), lump=()):
    """The parts the check reports MISSING on the built URDF, after the links
    in ``lump`` are lumped into their parent the way an SW2URDF config's
    members are, and the visuals in ``drop`` (link names, or mesh file names
    in a link) are removed: parts really lost."""
    from skrobot.urdf import merge_fixed_links

    from sw2robot.exporter.validate import warn_dropped_geometry

    tree = ET.parse(pkg / "urdf" / f"{pkg.name}.urdf")
    if lump:
        merge_fixed_links(tree.getroot(), only=list(lump))
    for link in tree.getroot().findall("link"):
        for visual in link.findall("visual"):
            mesh = visual.find("geometry/mesh").get("filename")
            if link.get("name") in drop or Path(mesh).name in drop:
                link.remove(visual)
    checked = pkg / "urdf" / "checked.urdf"
    tree.write(checked)
    graph = json.loads((pkg / "graph.json").read_text())
    return warn_dropped_geometry(str(pkg), str(checked), graph)


_RENAMED_FINGERTIP = """
link_names:
  fingertip_front_2: front_tip
  fingertip_back_1: back_tip
"""


def test_renamed_links_are_aligned_on_their_parts(tmp_path):
    """The fingertip's base is not at the CAD origin.  With its two other links
    renamed, no link name matched a part, the check fell back to no alignment,
    and all three parts read as missing."""
    pkg = _package(tmp_path, "fingertip", _RENAMED_FINGERTIP)
    assert _check(pkg) == []
    assert _check(pkg, drop={"front_tip"}) == ["fingertip_front-2"]


def test_renamed_links_off_the_cad_origin(tmp_path):
    """The tutorial quadruped renames every link but the root; moved off the
    CAD origin, its nine parts read as missing."""
    pkg = _package(tmp_path, "quadruped", shift=_SHIFT)
    assert _check(pkg) == []
    assert _check(pkg, drop={"front_left_shin"}) == ["shin-1"]


def test_a_mirrored_link_is_not_taken_for_its_source(tmp_path):
    """A `mirror_limbs:` prefix keeps the source link's name, so
    ``mirrored_thigh_1`` was the one link whose name matched a part (thigh-1).
    Aligned on its reflected pose, seven parts read as missing, and thigh-1,
    landing on its own reflection, went unreported when really lost."""
    pkg = _package(tmp_path, "quadruped", _MIRROR, shift=_SHIFT)
    assert _check(pkg) == []
    assert _check(pkg, drop={"front_left_thigh"}) == ["thigh-1"]


@pytest.mark.parametrize("example, lost", [
    ("quadruped", {"base_link": "body-1"}),
    ("hook_robot", {"base_link": "body-1", "arm_1": "arm-1",
                    "arm_2": "arm-2"}),
])
def test_a_lost_part_sharing_vertices_with_its_neighbours(tmp_path, example,
                                                          lost):
    """Parts that touch share vertices: the quadruped's hip axles sit in its
    thighs' holes, so 41% of the body's vertices are also thigh vertices.
    Matched against every visual, a lost body met the 15% a part needs to
    read as drawn, and so did three of hook_robot's four parts (#374).  A
    neighbouring part's own mesh file cannot be drawing it."""
    pkg = _package(tmp_path, example)
    assert _check(pkg) == []
    for link, part in lost.items():
        assert _check(pkg, drop={link}) == [part], link


def test_a_link_drawing_another_part(tmp_path):
    """A link can carry another part's visual: an SW2URDF config lumps its
    members into one link.  Here the front tip is lumped into the base link,
    and the base's own part and the back tip are lost, so the lumped visual is
    the only one left to align on.  Its mesh file says it is the front tip,
    whatever link holds it."""
    pkg = _package(tmp_path, "fingertip", _RENAMED_FINGERTIP)
    lost = {"back_tip", "screwlock_male_hard_jointbase_v4_1.3dxml"}
    assert _check(pkg, drop=lost, lump={"front_tip"}) == [
        "fingertip_back-1", "screwlock_male_hard_jointbase_v4-1"]


_TWO_INSTANCES_URDF = """<robot name="two">
  <link name="base_link"/>
  <link name="{right_link}"><visual><origin xyz="0.2 0 0"/>
    <geometry><mesh filename="../meshes/{right}.glb"/></geometry></visual></link>
  <link name="{left_link}"><visual><origin xyz="-0.2 0 0"/>
    <geometry><mesh filename="../meshes/{left}.glb"/></geometry></visual></link>
  <joint name="a" type="fixed"><parent link="base_link"/>
    <child link="{right_link}"/></joint>
  <joint name="b" type="fixed"><parent link="base_link"/>
    <child link="{left_link}"/></joint>
</robot>
"""


@pytest.mark.parametrize("left_first", [True, False])
@pytest.mark.parametrize("case", ["one file", "a file each", "path names",
                                  "path names ending alike"])
def test_a_part_name_in_two_sub_assemblies(tmp_path, case, left_first):
    """Two sub-assembly instances each hold a `shared-part-1`.  On one mesh
    file, with links named after the part alone, the first link's name
    matches both, so it cannot say which one that link draws: taking one
    anyway put the other on empty space, depending on the graph's order (main
    took the last listed).  The root, with no geometry, then sits at the CAD
    origin.  Wherever the root is, a file each says which, and so does an
    expanded instance's link name, which carries the instance's path, even
    when one instance's name ends with the other's (`bright-1`, `right-1`)."""
    import trimesh

    from sw2robot.exporter.validate import warn_dropped_geometry

    (tmp_path / "meshes").mkdir()
    (tmp_path / "urdf").mkdir()
    own = case == "a file each"
    files = {"left-1": "left" if own else "box",
             "right-1": "right" if own else "box"}
    left_name = "bright-1" if case == "path names ending alike" else "left-1"
    links = ({"left-1": f"{left_name.replace('-', '_')}__shared_part_1",
              "right-1": "right_1__shared_part_1"}
             if case.startswith("path names")
             else {"left-1": "shared_part_1_2", "right-1": "shared_part_1"})
    for name in set(files.values()):
        trimesh.creation.box(extents=(0.05, 0.03, 0.02)).export(
            tmp_path / "meshes" / f"{name}.glb")
    urdf = tmp_path / "urdf" / "two.urdf"
    urdf.write_text(_TWO_INSTANCES_URDF.format(
        left=files["left-1"], right=files["right-1"],
        left_link=links["left-1"], right_link=links["right-1"]))
    root_x = 0.0 if case == "one file" else 1.0

    def at(x):
        world = np.eye(4)
        world[0, 3] = root_x + x
        return list(world.flatten())

    sides = [("left-1", -0.2), ("right-1", 0.2)]
    if not left_first:
        sides.reverse()
    named = {"left-1": left_name, "right-1": "right-1"}
    graph = {
        "components": [{"name": named[side], "is_subassembly": True,
                        "part_path": f"{side}.SLDASM"} for side, _x in sides],
        "subassemblies": {f"{side}.SLDASM": {"components": [
            {"name": "shared-part-1",
             "mesh_file": f"meshes/{files[side]}.glb"}]} for side, _x in sides},
        "deep_worlds": {key: at(x) for side, x in sides
                        for key in (named[side],
                                    f"{named[side]}/shared-part-1")},
    }
    assert warn_dropped_geometry(str(tmp_path), str(urdf), graph) == []
    tree = ET.parse(urdf)                    # and the left one really lost
    left = tree.getroot().find(f"link[@name='{links['left-1']}']")
    left.remove(left.find("visual"))
    tree.write(urdf)
    assert warn_dropped_geometry(str(tmp_path), str(urdf), graph) == [
        "shared-part-1"]


@pytest.mark.parametrize("cad_y", [0.0, 10000.0])
def test_a_part_the_build_moves_is_not_trusted(tmp_path, cad_y):
    """The build moves a part saved off its mate axis (a sibling instance
    shows where it belongs) back onto the axis; graph.json keeps the saved
    pose.  Aligned on that part, the base here and the first visual whose
    file names its part, the other parts read as missing and parts really
    lost went unreported.  The alignment most visuals agree on wins, also
    with only two visuals left (the one whose link is named after its part)
    and far from the CAD origin; the moved part itself still reads as
    missing, as on main."""
    import trimesh

    from sw2robot.exporter.export import build
    from sw2robot.exporter.validate import warn_dropped_geometry

    (tmp_path / "meshes").mkdir()
    # The 30 mm offset must clear the mate correction's 20 mm threshold.
    at = {"slider_off": (0.1, 0.03, 0), "slider_on": (0, 0, 0),
          "partner_a": (0, 0, 0.1), "partner_b": (0.1, 0, 0.1),
          "lost_part": (0, 0.03, 0)}
    shift = np.array([0.0, cad_y, 0.0])
    components = []
    for i, (name, xyz) in enumerate(at.items()):
        world = np.eye(4)
        world[:3, 3] = np.add(xyz, shift)
        components.append({
            "name": name, "link_name": name,
            "world": list(world.flatten()), "mesh_file": f"meshes/{name}.glb",
            "part_path": name.split("_")[0] + ".SLDPRT", "configuration": name})
        trimesh.creation.box(extents=(0.008 + 0.001 * i, 0.008, 0.008)).export(
            tmp_path / "meshes" / f"{name}.glb")
    concentric = [{"a": slider, "b": partner, "types": ["CONCENTRIC"],
                   "axis_point": list(shift), "axis_dir": [1, 0, 0],
                   "force_fixed": True,
                   "mates": [{"type": "CONCENTRIC", "owners": [slider],
                              "points": [list(shift)], "dirs": [[1, 0, 0]]}]}
                  for slider, partner in (("slider_on", "partner_a"),
                                          ("slider_off", "partner_b"))]
    coincident = [{"a": "partner_a", "b": other, "types": ["COINCIDENT"],
                   "force_fixed": True} for other in ("partner_b", "lost_part")]
    graph = {"robot_name": "snap", "source_assembly": "snap.SLDASM",
             "components": components, "edges": concentric + coincident,
             "ground": ["slider_off"],
             "deep_worlds": {c["name"]: c["world"] for c in components}}
    (tmp_path / "graph.json").write_text(json.dumps(graph))
    yml = tmp_path / "snap.joints.yaml"
    yml.write_text("base: slider_off\n")
    build(str(tmp_path), config_path=str(yml), check_geometry=False)

    def check(lost):
        tree = ET.parse(tmp_path / "urdf" / "snap.urdf")
        for link in tree.getroot().findall("link"):
            if link.get("name") in lost:
                link.remove(link.find("visual"))
        checked = tmp_path / "urdf" / "checked.urdf"
        tree.write(checked)
        return warn_dropped_geometry(str(tmp_path), str(checked), graph)

    assert check({"lost_part"}) == ["slider_off", "lost_part"]
    assert check({"partner_a", "lost_part"}) == [
        "slider_off", "partner_a", "lost_part"]
    assert check({"partner_a", "partner_b", "lost_part"}) == [
        "slider_off", "partner_a", "partner_b", "lost_part"]

def test_links_renamed_from_zero_over_parts_numbered_from_one(tmp_path):
    """A row of identical modules on one mesh file, with links renamed from 0
    over parts numbered from 1 (`module_0` draws `module-1`): each link's name
    picks its neighbour, and all those guesses agree with one another.  The
    visuals whose file names their part (the base and the head) outweigh
    them, however many modules there are, with the root off the CAD origin."""
    import trimesh

    from sw2robot.exporter.validate import warn_dropped_geometry

    (tmp_path / "meshes").mkdir()
    (tmp_path / "urdf").mkdir()
    for name, size in (("module", (0.03, 0.03, 0.02)),
                       ("base_plate", (0.4, 0.1, 0.01)),
                       ("head", (0.05, 0.05, 0.05))):
        trimesh.creation.box(extents=size).export(
            tmp_path / "meshes" / f"{name}_1.glb")
    at = {"base_plate-1": (0, 0, 0), "head-1": (0.25, 0, 0.05)}
    at.update({f"module-{i}": (-0.15 + 0.05 * (i - 1), 0, 0.02)
               for i in range(1, 7)})
    links = {"base_plate-1": "base_link", "head-1": "head_1"}
    links.update({f"module-{i}": f"module_{i - 1}" for i in range(1, 7)})

    def world(xyz):
        world = np.eye(4)
        world[:3, 3] = np.add((0.3, 0.2, 0.1), xyz)  # root off the CAD origin
        return list(world.flatten())

    graph = {"components": [{"name": name, "mesh_file":
                             f"meshes/{name.split('-')[0]}_1.glb"}
                            for name in at],
             "deep_worlds": {name: world(xyz) for name, xyz in at.items()}}

    def check(lost=()):
        body = [f'<link name="{links[name]}">' + (
            "" if name in lost else
            f'<visual><geometry><mesh filename="../meshes/'
            f'{name.split("-")[0]}_1.glb"/></geometry></visual>') + "</link>"
            for name in at]
        body += [f'<joint name="j{i}" type="fixed"><parent link="base_link"/>'
                 f'<child link="{links[name]}"/><origin xyz="{x} {y} {z}"/>'
                 f"</joint>" for i, (name, (x, y, z)) in enumerate(at.items())
                 if name != "base_plate-1"]
        urdf = tmp_path / "urdf" / "row.urdf"
        urdf.write_text(f'<robot name="row">{"".join(body)}</robot>')
        return warn_dropped_geometry(str(tmp_path), str(urdf), graph)

    assert check() == []
    assert check(lost={"module-2"}) == ["module-2"]


if __name__ == "__main__":
    raise SystemExit(pytest.main([__file__, "-v"]))


def test_load_glb_verts_reads_3dxml_in_metres():
    # a .3dxml is tessellated in millimetres; the check places vertices with
    # metre poses, so they must come back in metres (the foot is ~13 cm long)
    foot = EXAMPLES / "jefy" / "meshes" / "leg_left_krs__foot_left_krs_1.3dxml"
    verts = _load_glb_verts(str(foot))
    assert verts is not None
    extents = verts.max(axis=0) - verts.min(axis=0)
    assert 0.1 < extents.max() < 0.2


_MODULE_URDF = """<robot name="module">
  <link name="base_link"><visual>
    <geometry><mesh filename="../meshes/base.glb"/></geometry></visual></link>
  <link name="module_1"><visual>
    <geometry><mesh filename="../meshes/module_composed.glb"/></geometry></visual>
  </link>
  <joint name="module" type="fixed"><parent link="base_link"/>
    <child link="module_1"/><origin xyz="0 0 0.1"/></joint>
</robot>
"""


@pytest.mark.parametrize("hidden, unreported", [
    (["module-1/plate-1"], ["plate-1"]),
    (["module-1/bracket-1"], ["insert-1"]),
])
def test_hidden_components_are_not_reported_missing(tmp_path, hidden,
                                                    unreported):
    """A component hidden in SolidWorks is left out of the build on purpose,
    like the SolidWorks render: a kept-whole sub-assembly's composed mesh
    omits it.  The check reported it -- and every part under a hidden
    sub-assembly instance -- as MISSING and told the user to add its parent
    to `expand:`, which cannot bring it back (#50).  A part lost that way
    without being hidden is still reported."""
    import trimesh

    from sw2robot.exporter.export import build_model, dropped_geometry_exempt
    from sw2robot.exporter.state import GraphState
    from sw2robot.exporter.validate import warn_dropped_geometry

    (tmp_path / "meshes").mkdir()
    (tmp_path / "urdf").mkdir()
    at = {"frame-1": (0.0, 0.0, 0.0), "plate-1": (0.2, 0.0, 0.0),
          "block-1": (-0.2, 0.0, 0.0), "bracket-1/insert-1": (0.0, 0.2, 0.0)}
    sizes = {"frame-1": (0.10, 0.04, 0.02), "plate-1": (0.03, 0.03, 0.03),
             "block-1": (0.01, 0.01, 0.04), "bracket-1/insert-1": (0.02, 0.05, 0.01)}

    def box(name):
        b = trimesh.creation.box(extents=sizes[name])
        b.apply_translation(at[name])
        return b

    def file_of(name):
        return f"meshes/{name.split('/')[-1].replace('-', '_')}.glb"

    for name in at:                                  # each part's own file
        b = trimesh.creation.box(extents=sizes[name])
        b.export(tmp_path / file_of(name))
    base = trimesh.creation.box(extents=(0.3, 0.3, 0.01))
    base.export(tmp_path / "meshes" / "base.glb")
    # the composed mesh holds the frame only: the plate or the bracket
    # sub-assembly is hidden in the CAD; the block is really lost
    box("frame-1").export(tmp_path / "meshes" / "module_composed.glb")
    urdf = tmp_path / "urdf" / "module.urdf"
    urdf.write_text(_MODULE_URDF)

    def world(xyz):
        w = np.eye(4)
        w[:3, 3] = xyz
        return list(w.flatten())

    graph = {
        "robot_name": "module", "source_assembly": "module.SLDASM",
        "components": [
            {"name": "base", "link_name": "base_link", "part_path": "base.SLDPRT",
             "world": world((0, 0, -0.1)), "mesh_file": "meshes/base.glb"},
            {"name": "module-1", "link_name": "module_1", "is_subassembly": True,
             "part_path": "module.SLDASM", "world": world((0, 0, 0)),
             "mesh_file": "meshes/module_composed.glb"}],
        "edges": [{"a": "base", "b": "module-1", "types": ["COINCIDENT"],
                   "force_fixed": True}],
        "ground": ["base"],
        "subassemblies": {"module.SLDASM": {"components": [
            {"name": n.split("/")[0], "link_name": n.split("/")[0],
             "part_path": n.split("/")[0] + ".SLDPRT",
             "world": world(at[n]), "mesh_file": file_of(n)}
            for n in ("frame-1", "plate-1", "block-1")]}},
        "deep_worlds": {"base": world((0, 0, -0.1)), "module-1": world((0, 0, 0)),
                        "module-1/bracket-1": world((0, 0.2, 0)),
                        **{f"module-1/{n}": world(xyz) for n, xyz in at.items()}},
        "hidden": hidden,
    }
    model = build_model(GraphState.model_validate(graph))
    exempt = dropped_geometry_exempt(model, graph)
    # the bracket's insert is a part of a nested sub-assembly: the check finds its
    # mesh file by its part name (it is added after the build, which reads
    # the module's own parts only)
    graph["subassemblies"]["module.SLDASM"]["components"].append(
        {"name": "insert-1", "mesh_file": file_of("bracket-1/insert-1")})
    missing = warn_dropped_geometry(str(tmp_path), str(urdf), graph,
                                    skip_components=exempt)
    assert "block-1" in missing
    for name in unreported:
        assert name not in missing
