"""Fitting collision primitives to a mesh, on a synthetic hook: a torus
section (a tube bent 240 degrees round a centre).  A robot hangs from the
inside of that arc, so a fit must keep it open: the hook's centre stays
outside every fitted primitive, while the primitives cover the hook's
surface and reach out of it by a bounded amount."""
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest
import trimesh

from sw2robot.exporter.collision import CAPSULE, SPHERE, Primitive, parse_link_collision
from sw2robot.exporter.collision_fit import (
    FitError,
    crop_to_box,
    fit_capsule_chain,
    fit_report,
    fit_single_primitive,
    fit_spheres,
    link_mesh,
    union_signed_distance,
)

HOOK_RADIUS = 0.05            # arc radius (m)
TUBE_RADIUS = 0.008           # the hook's wire
HOOK_SWEEP = np.deg2rad(240)
HOOK_CENTRE = np.zeros((1, 3))
# a surface point may sit this far outside the fitted primitives (the fits
# enclose: only sampling noise)
MAX_UNCOVERED = 1e-6


@pytest.mark.parametrize("scale", ["0 1 1", "1 0 1", "1 1 -0"])
def test_link_mesh_rejects_zero_scale(scale):
    package = Path(__file__).resolve().parents[1] / "examples" / "fingertip"
    root = ET.fromstring(f"""
        <robot name="fingertip">
          <link name="front">
            <visual><geometry>
              <mesh filename="../meshes/fingertip_front_2.3dxml" scale="{scale}"/>
            </geometry></visual>
          </link>
        </robot>
    """)

    with pytest.raises(FitError, match="link 'front': mesh scale must be nonzero"):
        link_mesh(root, str(package), "front")


@pytest.mark.parametrize(("scale", "expected_bounds"), [
    ("0.001 0.002 0.003", [[1, 2, 3], [1.4, 2.1, 3.9]]),
    ("-0.001 0.002 0.003", [[1, 1.9, 3], [1.4, 2, 3.9]]),
])
def test_box_fit_uses_stl_scale_before_visual_origin(tmp_path, scale, expected_bounds):
    mesh = trimesh.creation.box(extents=(100, 200, 300))
    mesh.apply_translation((50, -100, 150))
    (tmp_path / "urdf").mkdir()
    mesh.export(tmp_path / "urdf" / "box.stl")
    root = ET.fromstring(f"""
        <robot name="synthetic">
          <link name="base">
            <visual>
              <origin xyz="1 2 3" rpy="0 0 1.5707963267948966"/>
              <geometry><mesh filename="box.stl" scale="{scale}"/></geometry>
            </visual>
          </link>
        </robot>
    """)

    scaled_mesh = link_mesh(root, str(tmp_path), "base")
    assert scaled_mesh.bounds == pytest.approx(np.asarray(expected_bounds))
    assert scaled_mesh.volume == pytest.approx(0.036)

    fitted = fit_single_primitive(scaled_mesh, "box")
    assert sorted(fitted.size) == pytest.approx([0.1, 0.4, 0.9])

    corners = trimesh.bounds.corners(expected_bounds)
    assert np.max(union_signed_distance([fitted], corners)) <= MAX_UNCOVERED


@pytest.mark.parametrize(("kind", "dimensions", "volume"), [
    ("box", {"size": (2, 3, 4)}, 24),
    ("sphere", {"radius": 1}, 4 * np.pi / 3),
    ("cylinder", {"radius": 1, "length": 2}, 2 * np.pi),
    ("capsule", {"radius": 1, "length": 2}, 10 * np.pi / 3),
])
def test_fit_report_volume_ratio(kind, dimensions, volume):
    mesh = trimesh.creation.box(extents=(1, 1, 2))
    prim = Primitive("fit", kind, **dimensions)
    assert fit_report(mesh, [prim])["volume_ratio"] == pytest.approx(volume / 2)


@pytest.mark.parametrize("invalidity", ["open", "winding", "inverted", "multiple"])
def test_fit_report_omits_unavailable_volume_ratio(invalidity):
    mesh = trimesh.creation.box()
    prims = [Primitive("fit", "box", size=(1, 1, 1))]
    if invalidity == "open":
        mesh.update_faces(np.arange(len(mesh.faces) - 1))
    elif invalidity == "winding":
        mesh.faces[0] = mesh.faces[0][::-1]
    elif invalidity == "inverted":
        mesh.invert()
    else:
        prims.append(Primitive("overlap", "sphere", radius=1))
    assert "volume_ratio" not in fit_report(mesh, prims)


def make_hook(n_major=72, n_minor=24):
    """A watertight torus section with flat end caps, centred on the origin
    in the XY plane, sweeping from +X counter-clockwise."""
    th = np.linspace(0.0, HOOK_SWEEP, n_major + 1)
    ph = np.linspace(0.0, 2 * np.pi, n_minor, endpoint=False)
    T, P = np.meshgrid(th, ph, indexing="ij")
    ring = HOOK_RADIUS + TUBE_RADIUS * np.cos(P)
    verts = np.stack([ring * np.cos(T), ring * np.sin(T),
                      TUBE_RADIUS * np.sin(P)], -1).reshape(-1, 3)

    def idx(i, j):
        return i * n_minor + (j % n_minor)

    faces = []
    for i in range(n_major):
        for j in range(n_minor):
            a, b, c, d = idx(i, j), idx(i + 1, j), idx(i + 1, j + 1), idx(i, j + 1)
            faces += [[a, b, c], [a, c, d]]
    c0 = len(verts)
    verts = np.vstack([verts, [HOOK_RADIUS, 0, 0],
                       [HOOK_RADIUS * np.cos(HOOK_SWEEP),
                        HOOK_RADIUS * np.sin(HOOK_SWEEP), 0]])
    for j in range(n_minor):
        faces.append([c0, idx(0, j + 1), idx(0, j)])
        faces.append([c0 + 1, idx(n_major, j), idx(n_major, j + 1)])
    mesh = trimesh.Trimesh(verts, faces, process=True)
    trimesh.repair.fix_normals(mesh)
    assert mesh.is_watertight
    return mesh


@pytest.fixture(scope="module")
def hook():
    return make_hook()


def _check_hook_fit(hook, prims, max_overreach):
    report = fit_report(hook, prims)
    assert report["uncovered"] <= MAX_UNCOVERED
    assert report["overreach"] <= max_overreach
    # the inner arc stays open: the centre is well clear of every primitive
    clearance = float(union_signed_distance(prims, HOOK_CENTRE)[0])
    assert clearance > HOOK_RADIUS - TUBE_RADIUS - max_overreach
    return report


def test_sphere_fit_keeps_the_hook_open(hook):
    tol = 0.002
    prims = fit_spheres(hook, max_error=tol)
    assert all(p.type == SPHERE for p in prims)
    # compute_fitted_spheres' bound: tol plus up to two grid cells
    cell = float(np.max(hook.extents)) / 64
    report = _check_hook_fit(hook, prims, tol + 2 * cell)
    assert report["count"] == len(prims) > 10


def test_sphere_fit_to_a_target_count(hook):
    prims = fit_spheres(hook, count=24)
    assert 1 <= len(prims) <= 24
    # fewer spheres reach further out, but the arc still stays open
    _check_hook_fit(hook, prims, 2 * TUBE_RADIUS)
    assert [p.name for p in prims[:2]] == ["fit_sphere_0", "fit_sphere_1"]


def test_capsule_chain_follows_the_arc(hook):
    prims = fit_capsule_chain(hook, segments=6)
    assert [p.type for p in prims] == [CAPSULE] * 6
    _check_hook_fit(hook, prims, TUBE_RADIUS)
    # every capsule's axis runs along the arc: its end-sphere centres sit
    # on the hook's centre line, within a fraction of the wire's radius
    for p in prims[1:-1]:
        M = p.matrix()
        for end in (M[:3, 3] + s * p.length / 2 * M[:3, 2] for s in (1, -1)):
            assert abs(np.linalg.norm(end[:2]) - HOOK_RADIUS) < TUBE_RADIUS / 2
            assert abs(end[2]) < TUBE_RADIUS / 2


def test_capsule_chain_to_a_max_error(hook):
    prims = fit_capsule_chain(hook, max_error=0.006)
    report = _check_hook_fit(hook, prims, 0.006)
    assert report["count"] == len(prims) >= 2


def test_fit_a_region_only(hook):
    """Cropped to the upper half-plane, the chain stays in it."""
    region = crop_to_box(hook, [0, 0.03, 0], [0.06, 0.03, 0.02])
    assert region.is_watertight
    prims = fit_capsule_chain(region, segments=4)
    for p in prims:
        assert p.xyz[1] > -TUBE_RADIUS
    _check_hook_fit(region, prims, TUBE_RADIUS)


def test_fitted_primitives_are_config_primitives(hook):
    """A fit lands in the joint config like a hand-made primitive does."""
    prims = fit_capsule_chain(hook, segments=3, taken={"fit_capsule_0"})
    assert [p.name for p in prims] == ["fit_capsule_1", "fit_capsule_2",
                                       "fit_capsule_3"]
    entry = {"primitives": [p.to_config() for p in prims]}
    assert parse_link_collision(entry, "collision.hook").primitives == tuple(
        prims)


@pytest.mark.parametrize("kwargs", [{}, {"max_error": 0.01, "count": 3},
                                    {"count": 0}, {"max_error": -1}])
def test_sphere_fit_rejects(hook, kwargs):
    with pytest.raises(FitError):
        fit_spheres(hook, **kwargs)


def test_crop_needs_a_watertight_mesh_and_a_region(hook):
    open_mesh = hook.copy()
    open_mesh.update_faces(np.arange(len(open_mesh.faces) - 10))
    with pytest.raises(FitError, match="watertight"):
        crop_to_box(open_mesh, [0, 0, 0], [1, 1, 1])
    with pytest.raises(FitError, match="none of the mesh"):
        crop_to_box(hook, [5, 5, 5], [0.01, 0.01, 0.01])
