"""Advisory comparison of inertial and visual length scales in the built URDF."""
import math
import struct
from zipfile import BadZipFile

import numpy as np

from . import report
from .collision_fit import link_mesh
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


def _measure(root, pkg_dir, link):
    try:
        k = _radius(link)
    except ValueError:
        k = None
    if not k or not math.isfinite(k):
        return {"status": "not_checked", "reason": "missing or invalid mass or inertia"}
    visuals = link.findall("visual")
    if not visuals or any(v.find("geometry/mesh") is None for v in visuals):
        return {"status": "not_checked", "reason": "missing visual mesh"}
    try:
        # Use all vertices after scale and origin, including folded fixed links.
        with np.errstate(over="raise", invalid="raise", divide="raise"):
            mesh = link_mesh(root, pkg_dir, link.get("name"))
            h = math.hypot(*np.ptp(mesh.vertices, axis=0)) / 2
    # Mesh readers also report malformed archives, binary headers and XML
    # (including a trimesh assertion on the 3DXML colour type).
    except (OSError, ValueError, ArithmeticError, LookupError, TypeError,
            AttributeError, EOFError, BadZipFile, SyntaxError, struct.error,
            AssertionError, ImportError, RuntimeError) as exc:
        return {"status": "not_checked", "reason": f"invalid visual mesh ({type(exc).__name__})"}
    ratio = k / h if h else None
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


def check_units(root, pkg_dir):
    """Return one result per emitted link, in URDF order. Never repair a value."""
    rows = []
    for link in root.findall("link"):
        row = {"link": link.get("name"), **_measure(root, pkg_dir, link)}
        if row["status"] == "not_checked":
            print(f"      unit check: {row['link']} not checked ({row['reason']})")
        rows.append(row)
    return rows
