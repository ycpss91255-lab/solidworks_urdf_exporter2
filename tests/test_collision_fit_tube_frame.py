"""Regression fixtures for rectangular frames and ordinary CAD parts."""

from pathlib import Path

import numpy as np
import pytest
import trimesh

from sw2robot.exporter import collision_fit
from sw2robot.exporter.collision_fit import fit_multi_box, union_signed_distance


def _tube(length, center, *, upright=False):
    outer = trimesh.creation.box([length, 0.10, 0.10])
    bore = trimesh.creation.box([length + 0.02, 0.08, 0.08])
    tube = trimesh.boolean.difference([outer, bore], engine="manifold")
    if upright:
        tube.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [0, 0, 1]))
    return tube.apply_translation(center)


@pytest.mark.parametrize(("welded", "columns", "hole_sides", "max_boxes", "max_overreach"), [
    pytest.param(False, 1, 0, 5, 1.01, id="separate"),
    pytest.param(True, 1, 0, 8, 1.25, id="welded"),
    pytest.param(True, 1, 32, 8, 1.25, id="ladder-with-hole"),
    pytest.param(True, 2, 32, 16, 1.30, id="four-openings-round-hole"),
    pytest.param(True, 2, 4, 16, 1.30, id="four-openings-square-hole"),
])
def test_multi_box_tube_ladder_keeps_openings_free(
    welded, columns, hole_sides, max_boxes, max_overreach,
):
    rail_x = (-0.35, 0.35) if columns == 1 else (-0.70, 0, 0.70)
    rung_x = (0,) if columns == 1 else (-0.35, 0.35)
    rung_y = (-0.65, 0, 0.65) if columns == 1 else (-0.70, 0, 0.70)
    rails = [_tube(1.5, [x, 0, 0], upright=True) for x in rail_x]
    rungs = [_tube(0.62, [x, y, 0]) for x in rung_x for y in rung_y]
    members = rails + rungs
    mesh = (trimesh.boolean.union(members, engine="manifold")
            if welded else trimesh.util.concatenate(members))
    if hole_sides:
        drill = trimesh.creation.cylinder(radius=0.008, height=0.12, sections=hole_sides)
        drill.apply_translation([rail_x[0], 0.20, 0])
        undrilled_volume = mesh.volume
        mesh = trimesh.boolean.difference([mesh, drill], engine="manifold")
        assert undrilled_volume - mesh.volume > 2e-6
    assert sum(part.volume > 0 for part in mesh.split()) == (1 if welded else 5)

    boxes = fit_multi_box(mesh)
    opening_height = rung_y[-1] - 0.10
    centers = np.array([[x, y / 2, 0] for x in rung_x for y in (rung_y[0], rung_y[-1])])
    # Probe the entire passage through the frame, inset 10 mm from its edges.
    grid = np.stack(np.meshgrid(
        np.linspace(-0.29, 0.29, 25),
        np.linspace(0.01 - opening_height / 2, opening_height / 2 - 0.01, 25),
        np.linspace(-0.05, 0.05, 5), indexing="ij"), axis=-1).reshape(-1, 3)
    clearance = union_signed_distance(boxes, (centers[:, None] + grid).reshape(-1, 3))
    clear_passages = np.all(clearance.reshape(len(centers), -1) > 0, axis=1).sum()
    largest = max((np.sort(box.size)[::-1] for box in boxes), key=np.prod)
    # Sum box volumes, counting overlaps, against the outer member envelopes.
    overreach = sum(np.prod(box.size) for box in boxes) / (len(rails) * 1.5 + len(rungs) * 0.62) / 0.01
    print(f"{len(boxes)=}, {largest=}, {overreach=:.4f}, "
          f"clear passages: {clear_passages}/{len(centers)}")
    assert clear_passages == len(centers), "a fitted box intrudes into a frame opening"
    assert 5 <= len(boxes) <= max_boxes
    assert largest[1] <= 0.12
    assert overreach <= max_overreach
    assert np.max(union_signed_distance(boxes, mesh.vertices)) <= 1e-6


def test_multi_box_welded_ladder_rejects_degenerate_strips():
    def bar(size, center):
        return trimesh.creation.box(size).apply_translation(center)

    eps = 1e-6
    rails = [bar([0.1, 1.5, 0.1], [x, 0, 0]) for x in (-0.35, 0.35)]
    rungs = [bar([0.62, 0.1, 0.1], [0, y, 0]) for y in (0, 0.7)]
    bottom = bar([0.8 + 2 * eps, 0.1, 0.1], [0, -0.7 - eps, 0])
    mesh = trimesh.boolean.union([*rails, *rungs, bottom], engine="manifold")

    boxes = fit_multi_box(mesh)
    shortest_sides = [min(box.size) for box in boxes]
    print(f"{len(boxes)} boxes, smallest side: {min(shortest_sides):.9g} m")
    assert min(shortest_sides) > 0.01, f"shortest sides (m): {shortest_sides}"


@pytest.mark.parametrize(("dimensions", "bore", "max_overreach"), [
    pytest.param((0.3, 0.2, 0.01), 0, 1.00001, id="solid-plate"),
    pytest.param((0.1, 0.08, 0.06), 0.01, 1.013, id="block-with-square-bore"),
])
def test_multi_box_solid_part_limits(dimensions, bore, max_overreach):
    mesh = trimesh.creation.box(dimensions)
    if bore:
        cutter = trimesh.creation.box((bore, bore, dimensions[2] + 0.02))
        mesh = trimesh.boolean.difference([mesh, cutter], engine="manifold")
    boxes = fit_multi_box(mesh)
    overreach = sum(np.prod(box.size) for box in boxes) / mesh.volume
    print(f"{len(boxes)=}, {overreach=:.6f}")
    assert len(boxes) == 1
    assert overreach <= max_overreach
    assert np.max(union_signed_distance(boxes, mesh.vertices)) <= 1e-6


@pytest.mark.parametrize("name", [
    "leg_right_krs__foot_right_krs_1",
    "body_servo_krs_1",
])
def test_multi_box_preserves_jefy_box_counts(name, monkeypatch):
    mesh_dir = Path(__file__).resolve().parents[1] / "examples" / "jefy" / "meshes"
    loaded = trimesh.load(mesh_dir / f"{name}.3dxml")
    mesh = loaded.to_geometry() if isinstance(loaded, trimesh.Scene) else loaded
    # Compare with one box per component using the same component decomposition.
    # Vertex welding can change component counts independently of frame partitioning.
    with monkeypatch.context() as baseline:
        baseline.setattr(collision_fit, "_frame_box_points", lambda component, axes: [component.vertices])
        component_boxes = fit_multi_box(mesh)
    boxes = fit_multi_box(mesh)
    # Use the original 3DXML mesh units (millimetres) for both fits.
    baseline_thin_count = sum(min(box.size) <= 1e-6 for box in component_boxes)
    thin_count = sum(min(box.size) <= 1e-6 for box in boxes)
    print(f"{name}: boxes {len(component_boxes)} -> {len(boxes)}, "
          f"thin boxes {baseline_thin_count} -> {thin_count}")
    assert len(boxes) == len(component_boxes)
    assert thin_count <= baseline_thin_count
