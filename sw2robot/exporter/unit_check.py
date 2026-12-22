"""Advisory comparisons of inertial, visual and collision lengths in the built URDF."""
import lzma
import math
import os
import struct
import zlib
from contextlib import contextmanager
from contextvars import ContextVar
from zipfile import BadZipFile

import numpy as np

from . import report
from .collision_fit import mesh_placements
from .inertia import INERTIA_KEYS

_build_vertices = ContextVar("sw2robot_build_vertices", default=None)


@contextmanager
def collect_vertices():
    """Share unplaced metre coordinates only within this build, including on error."""
    vertices = {}
    token = _build_vertices.set(vertices)
    try:
        yield vertices
    finally:
        _build_vertices.reset(token)


def remember_vertices(src, points):
    """Keep validation or conversion vertices for the final working URDF check."""
    vertices = _build_vertices.get()
    if vertices is not None:
        vertices.setdefault(os.path.abspath(src), np.asarray(points))


def _radius(link):
    mass = link.find("inertial/mass")
    tensor = link.find("inertial/inertia")
    if mass is None or tensor is None:
        return None
    m = float(mass.get("value", "nan"))
    values = {key: float(tensor.get(key, "nan")) for key in INERTIA_KEYS}
    diagonal = [values[key] for key in ("ixx", "iyy", "izz")]
    if not all(map(math.isfinite, (m, *values.values()))) or min(m, *diagonal) <= 0:
        return None
    # Trace is invariant under rotation of the COM frame.
    return math.sqrt(sum(diagonal) / 2 / m)


def _placements(link, tag):
    """Identify exact copies so the default collision needs no second mesh read."""
    placements = []
    for element in link.findall(tag):
        mesh = element.find("geometry/mesh")
        if mesh is None:
            if tag == "visual":
                return None  # a partial visual bound would be misleading
            continue  # only mesh collisions are in scope
        origin = element.find("origin")
        placements.append((mesh.get("filename"), mesh.get("scale"),
                           origin.get("xyz") if origin is not None else None,
                           origin.get("rpy") if origin is not None else None))
    return placements


def _half_diagonal(link, pkg_dir, tag, vertices):
    from .ros_export import _load_mesh_metres

    try:
        # Transform the points, not the corners of their unrotated bounding box.
        # Union each instance's bounds without copying faces or concatenating meshes.
        with np.errstate(over="raise", invalid="raise", divide="raise"):
            low, high = np.inf, -np.inf
            for src, scale, pose in mesh_placements(link, pkg_dir, tag):
                key = os.path.abspath(src)
                if key not in vertices:
                    vertices[key] = np.asarray(_load_mesh_metres(src).vertices)
                points = vertices[key]
                if scale is not None:
                    points = points * scale
                placed = points @ pose[:3, :3].T + pose[:3, 3]
                low = np.minimum(low, placed.min(axis=0))
                high = np.maximum(high, placed.max(axis=0))
            # As with mesh transforms, reject extents whose squared length
            # overflows instead of reporting a scale factor for unusable geometry.
            h = float(np.linalg.norm(high - low)) / 2
    # Mesh readers also report malformed archives, binary headers and XML
    # (including a trimesh assertion on the 3DXML colour type).
    except (OSError, ValueError, ArithmeticError, LookupError, TypeError,
            AttributeError, EOFError, BadZipFile, zlib.error, lzma.LZMAError,
            SyntaxError, struct.error,
            AssertionError, ImportError, RuntimeError) as exc:
        return None, f"invalid {tag} mesh ({type(exc).__name__})"
    if not h or not math.isfinite(h):
        return None, f"invalid {tag} extent"
    return h, None


def _inertial_check(link, h):
    try:
        k = _radius(link)
    except ValueError:
        k = None
    if not k or not math.isfinite(k):
        return {"status": "not_checked", "reason": "missing or invalid mass or inertia"}
    ratio = k / h
    if not ratio or not math.isfinite(ratio):
        return {"status": "not_checked", "reason": "invalid visual extent or ratio"}
    result = {"status": "checked", "k_m": k, "h_m": h, "ratio": ratio}
    # Public examples span 0.45-0.69. Leave room for concentrated mass,
    # approximate tensors and hidden parts, far from a three-decade shift.
    if ratio < 0.01 or ratio > 10:
        factor = 1000 if ratio < 0.01 else 0.001
        result.update(status="warning", likely_mesh_factor=factor,
                      display={"k": f"{k:.6g}", "h": f"{h:.6g}"})
        name = link.get("name")
        report.note("physics", f"{name}: unit check: k={k:.6g} m, h={h:.6g} m. "
                    f"Size mismatch (possible mm/m factor {factor:g}x). "
                    "Check mass, inertia and visual scale.",
                    subject=name, unit_check=result)
    return result


def _collision_check(link, pkg_dir, visuals, h, vertices):
    collisions = _placements(link, "collision")
    if not collisions:
        return {"status": "not_checked", "reason": "no collision mesh"}
    c = h
    if collisions != visuals:
        c, reason = _half_diagonal(link, pkg_dir, "collision", vertices)
        if reason:
            return {"status": "not_checked", "reason": reason}
    ratio = c / h
    if not ratio or not math.isfinite(ratio):
        return {"status": "not_checked", "reason": "invalid collision ratio"}
    result = {"status": "checked", "collision_h_m": c, "h_m": h, "ratio": ratio}
    # The hook's convex hull preserves h within 1e-5 relative error. Allow
    # one decade either way for proxies that omit or extend geometry.
    if ratio < 0.1 or ratio > 10:
        result.update(status="warning", likely_mesh_factor=ratio,
                      display={"c": f"{c:.6g}", "h": f"{h:.6g}", "ratio": f"{ratio:.6g}"})
        name = link.get("name")
        report.note("physics", f"{name}: unit check: collision h={c:.6g} m, "
                    f"visual h={h:.6g} m. Size mismatch "
                    f"(collision/visual={ratio:.6g}x). Check both scales.",
                    subject=name, unit_check=result)
    return result


def check_units(root, pkg_dir, vertices=None):
    """Return one result per emitted link, in URDF order. Never repair a value."""
    if vertices is None:
        vertices = {}
    rows = []
    for link in root.findall("link"):
        visuals = _placements(link, "visual")
        if visuals is None:
            reason = "non-mesh visual geometry"
        elif not visuals:
            reason = "missing visual mesh"
        else:
            h, reason = _half_diagonal(link, pkg_dir, "visual", vertices)
        if reason:
            inertial = collision = {"status": "not_checked", "reason": reason}
        else:
            inertial = _inertial_check(link, h)
            collision = _collision_check(link, pkg_dir, visuals, h, vertices)
        rows.append({"link": link.get("name"), **inertial, "collision": collision})
    skipped = sum(row["status"] == "not_checked" for row in rows)
    collision_skipped = sum(row["collision"]["status"] == "not_checked" for row in rows)
    if skipped or collision_skipped:
        print(f"      unit check: {skipped} inertial and {collision_skipped} collision "
              "comparisons not checked (see build report for reasons)")
    return rows
