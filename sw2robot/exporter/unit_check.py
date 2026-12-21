"""Advisory comparisons of inertial, visual and collision lengths in the built URDF."""
import math
import struct
from zipfile import BadZipFile

import numpy as np

from . import report
from .collision_fit import placed_mesh
from .inertia import INERTIA_KEYS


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
                return []  # a partial visual bound would be misleading
            continue  # only mesh collisions are in scope
        origin = element.find("origin")
        placements.append((mesh.get("filename"), mesh.get("scale"),
                           origin.get("xyz") if origin is not None else None,
                           origin.get("rpy") if origin is not None else None))
    return placements


def _half_diagonal(link, pkg_dir, tag):
    try:
        # Use all vertices after scale and origin, including folded fixed links.
        with np.errstate(over="raise", invalid="raise", divide="raise"):
            mesh = placed_mesh(link, pkg_dir, tag)
            h = math.hypot(*np.ptp(mesh.vertices, axis=0)) / 2
    # Mesh readers also report malformed archives, binary headers and XML
    # (including a trimesh assertion on the 3DXML colour type).
    except (OSError, ValueError, ArithmeticError, LookupError, TypeError,
            AttributeError, EOFError, BadZipFile, SyntaxError, struct.error,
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
        result.update(status="warning", likely_mesh_factor=factor)
        name = link.get("name")
        report.note("physics", f"{name}: unit check: k={k:.6g} m, h={h:.6g} m. "
                    f"visual mesh likely {factor:g}x relative to inertia (mm/m).",
                    subject=name, unit_check=result)
    return result


def _collision_check(link, pkg_dir, visuals, h):
    collisions = _placements(link, "collision")
    if not collisions:
        return {"status": "not_checked", "reason": "no collision mesh"}
    c = h
    if collisions != visuals:
        c, reason = _half_diagonal(link, pkg_dir, "collision")
        if reason:
            return {"status": "not_checked", "reason": reason}
    ratio = c / h
    if not ratio or not math.isfinite(ratio):
        return {"status": "not_checked", "reason": "invalid collision ratio"}
    result = {"status": "checked", "collision_h_m": c, "h_m": h, "ratio": ratio}
    # Allow for simplified collision shapes, in either direction.
    if ratio < 0.01 or ratio > 100:
        factor = 1000 if ratio > 100 else 0.001
        result.update(status="warning", likely_mesh_factor=factor)
        name = link.get("name")
        report.note("physics", f"{name}: unit check: collision h={c:.6g} m, "
                    f"visual h={h:.6g} m. Collision mesh likely {factor:g}x "
                    "relative to visual (mm/m).", subject=name, unit_check=result)
    return result


def check_units(root, pkg_dir):
    """Return one result per emitted link, in URDF order. Never repair a value."""
    rows = []
    for link in root.findall("link"):
        visuals = _placements(link, "visual")
        h, reason = (_half_diagonal(link, pkg_dir, "visual") if visuals
                     else (None, "missing visual mesh"))
        if reason:
            inertial = collision = {"status": "not_checked", "reason": reason}
        else:
            inertial = _inertial_check(link, h)
            collision = _collision_check(link, pkg_dir, visuals, h)
        row = {"link": link.get("name"), **inertial, "collision": collision}
        if row["status"] == "not_checked":
            print(f"      unit check: {row['link']} not checked ({row['reason']})")
        if not reason and collision["status"] == "not_checked":
            print(f"      unit check: {row['link']} collision not checked ({collision['reason']})")
        rows.append(row)
    return rows
