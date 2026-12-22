"""Multi-box fitting of square tubes with duplicated seam vertices."""

import numpy as np
import pytest
import trimesh

from sw2robot.exporter.collision_fit import fit_multi_box, union_signed_distance


def _square_tube(length, seamed):
    # Four rings trace the outer wall, end, inner wall and opposite end.
    corners = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]])
    vertices = np.concatenate([
        np.column_stack((np.full(4, x), corners * width))
        for x, width in [
            (-length / 2, 0.05), (length / 2, 0.05),
            (length / 2, 0.04), (-length / 2, 0.04),
        ]
    ])
    sides = []
    for side in range(4):
        faces = []
        for ring in range(4):
            start = 4 * ring
            end = 4 * ((ring + 1) % 4)
            next_side = (side + 1) % 4
            a, b, c, d = start + side, end + side, end + next_side, start + next_side
            faces.extend([(a, b, c), (a, c, d)])
        sides.append(faces)
    if seamed:
        # Reindex each side independently, as a mesh exporter can do at seams.
        pieces = []
        for faces in sides:
            indices, inverse = np.unique(faces, return_inverse=True)
            pieces.append(trimesh.Trimesh(
                vertices[indices], inverse.reshape(-1, 3), process=False,
            ))
        return trimesh.util.concatenate(pieces)
    return trimesh.Trimesh(vertices, np.concatenate(sides), process=False)


def _tube_frame(seamed):
    rails = [_square_tube(1.2, seamed).apply_translation((0, y, 0)) for y in (-0.4, 0.4)]
    crossbars = [
        _square_tube(0.69, seamed)
        .apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, (0, 0, 1)))
        .apply_translation((x, 0, 0))
        for x in (-0.55, 0, 0.55)
    ]
    return trimesh.util.concatenate([*rails, *crossbars])


def _assert_tube_sizes(sizes):
    # All tubes share a square section. Match by length before applying
    # the tolerance to all three dimensions of each individual box.
    by_length = sorted((sorted(size) for size in sizes), key=lambda size: size[-1])
    assert by_length == pytest.approx(
        np.array([[0.1, 0.1, length] for length in (0.69, 0.69, 0.69, 1.2, 1.2)]),
        abs=1e-6,
    )


@pytest.mark.parametrize("reverse", [False, True])
def test_tube_sizes_ignore_cross_section_roundoff(reverse):
    # A slightly wider crossbar must still match a short tube, even when
    # the long rails have smaller widths and different local axis order.
    width = np.nextafter(0.1, np.inf)
    sizes = [(1.2, 0.1, 0.1)] * 2 + [(width, 0.69, width)] * 3
    _assert_tube_sizes(sizes[::-1] if reverse else sizes)


@pytest.mark.parametrize("bad", [(0.1, 0.1, 1.2), (0.100002, 0.1, 0.69), (0.1, np.nan, 0.69)])
def test_tube_sizes_reject_wrong_dimensions(bad):
    with pytest.raises(AssertionError):
        _assert_tube_sizes([(0.1, 0.1, 1.2)] * 2 + [(0.1, 0.1, 0.69)] * 2 + [bad])


@pytest.mark.parametrize("seamed", [False, True], ids=["welded", "duplicated-seams"])
def test_multi_box_fits_one_box_per_tube(seamed):
    reference_solids = _tube_frame(False).split()
    assert len(reference_solids) == 5
    mesh = _tube_frame(seamed)
    original_vertices, original_faces = mesh.vertices.copy(), mesh.faces.copy()
    boxes = fit_multi_box(mesh)

    # Treat each tube's outer envelope as solid so filled tube bores are allowed.
    envelope_volume = sum(np.prod(solid.extents) for solid in reference_solids)
    overreach_ratio = sum(np.prod(box.size) for box in boxes) / envelope_volume
    passage = trimesh.util.grid_arange(
        [[0.06, -0.34, -0.05], [0.49, 0.34, 0.055]], step=0.01,
    )
    opening_points = np.concatenate([passage, passage * [-1, 1, 1]])
    blocked_fraction = np.mean(union_signed_distance(boxes, opening_points) <= 0)
    print(f"boxes={len(boxes)}, overreach={overreach_ratio:.6f}, blocked={blocked_fraction:.6f}")

    assert len(boxes) == len(reference_solids)
    assert overreach_ratio <= 1.01
    assert blocked_fraction <= 0.001
    assert union_signed_distance(boxes, mesh.vertices).max() <= 1e-6
    _assert_tube_sizes([box.size for box in boxes])
    np.testing.assert_array_equal(mesh.vertices, original_vertices)
    np.testing.assert_array_equal(mesh.faces, original_faces)


def test_multi_box_preserves_coincident_welded_solids():
    box = trimesh.creation.box(extents=(0.1, 0.1, 0.1))
    shifted = box.copy().apply_translation((0.3, 0, 0))
    mesh = trimesh.util.concatenate([box, shifted, shifted])

    boxes = fit_multi_box(mesh)

    assert len(boxes) == 3
    assert union_signed_distance(boxes, [[0.15, 0, 0]])[0] == pytest.approx(0.1)
