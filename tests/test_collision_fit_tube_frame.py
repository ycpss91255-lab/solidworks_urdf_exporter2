"""Regression fixture for a welded square-tube ladder frame."""

import numpy as np
import pytest
import trimesh

from sw2robot.exporter.collision_fit import fit_multi_box, union_signed_distance


def _tube(length, center, *, upright=False):
    outer = trimesh.creation.box([length, 0.10, 0.10])
    bore = trimesh.creation.box([length + 0.02, 0.08, 0.08])
    tube = trimesh.boolean.difference([outer, bore], engine="manifold")
    if upright:
        tube.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [0, 0, 1]))
    return tube.apply_translation(center)


@pytest.mark.parametrize("welded", [False, True], ids=["separate", "welded"])
def test_multi_box_tube_ladder_keeps_openings_free(welded):
    rails = [_tube(1.5, [x, 0, 0], upright=True) for x in (-0.35, 0.35)]
    rungs = [_tube(0.62, [0, y, 0]) for y in (-0.65, 0, 0.65)]
    members = rails + rungs
    mesh = (trimesh.boolean.union(members, engine="manifold")
            if welded else trimesh.util.concatenate(members))
    assert sum(part.volume > 0 for part in mesh.split()) == (1 if welded else 5)

    boxes = fit_multi_box(mesh)
    opening = np.array([0.60, 0.55, 0.10])
    centers = np.array([[0, -0.325, 0], [0, 0.325, 0]])
    # Probe the entire passage through the frame, inset 10 mm from its edges.
    grid = np.stack(np.meshgrid(
        np.linspace(-0.29, 0.29, 25), np.linspace(-0.265, 0.265, 25),
        np.linspace(-0.05, 0.05, 5), indexing="ij"), axis=-1).reshape(-1, 3)
    clearance = union_signed_distance(boxes, (centers[:, None] + grid).reshape(-1, 3))
    largest = max((np.sort(box.size)[::-1] for box in boxes), key=np.prod)
    # Sum box volumes, counting overlaps, against the outer member envelopes.
    overreach = sum(np.prod(box.size) for box in boxes) / (2 * 1.5 + 3 * 0.62) / 0.01
    print(f"{len(boxes)=}, {largest=}, {opening=}, {overreach=:.4f}, "
          f"opening kept free: {np.all(clearance > 0)}")
    assert np.all(clearance > 0), "a fitted box intrudes into a ladder opening"
    assert len(boxes) == 5 if not welded else 5 <= len(boxes) <= 8
    assert largest[1] <= 0.12
    assert overreach <= (1.25 if welded else 1.01)
    assert np.max(union_signed_distance(boxes, mesh.vertices)) <= 1e-6
