"""Fit one box (or cylinder, for round members) per connected member of each
link's mesh, in the link frame.

usage: fit.py <built pkg with mesh URDF> <joints.yaml in> <joints.yaml out> <colours.json out>
"""
import collections
import json
import sys
import xml.etree.ElementTree as ET

import numpy as np
import trimesh
import yaml

from sw2robot.exporter import collision_fit as F

MIN_MEMBER_M = 0.005        # slivers smaller than this are tessellation noise
ROUND_FILL = (0.70, 0.86)   # hull/OBB volume of a cylinder is pi/4 = 0.785
ROUND_SECTION_TOL = 0.05    # the two short extents of a round member agree


def rpy_of(R):
    M = np.eye(4)
    M[:3, :3] = R
    return [float(a) for a in trimesh.transformations.euler_from_matrix(M, "sxyz")]


def fit_member(comp, idx):
    obb = comp.bounding_box_oriented.primitive
    T = np.asarray(obb.transform)
    ext = np.asarray(obb.extents, dtype=float)
    R = T[:3, :3]
    if np.linalg.det(R) < 0:
        R = R.copy()
        R[:, 0] = -R[:, 0]
    xyz = [float(v) for v in T[:3, 3]]
    order = np.argsort(ext)          # short, short, long
    a, b, c = ext[order]
    try:
        fill = comp.convex_hull.volume / float(np.prod(ext))
    except Exception:
        fill = 1.0
    colour = collections.Counter(
        map(tuple, np.asarray(comp.visual.face_colors)[:, :4])).most_common(1)[0][0]
    colour = [round(int(v) / 255.0, 4) for v in colour]
    if (abs(a - b) <= ROUND_SECTION_TOL * max(a, b)
            and ROUND_FILL[0] <= fill <= ROUND_FILL[1] and c > a):
        # cylinder along the long axis: columns (short0, short1, long) as x, y, z
        Rc = R[:, order]
        if np.linalg.det(Rc) < 0:
            Rc[:, 0] = -Rc[:, 0]
        prim = {"name": f"cyl_{idx}", "type": "cylinder", "xyz": xyz,
                "rpy": rpy_of(Rc), "radius": float((a + b) / 4.0),
                "length": float(c)}
    else:
        prim = {"name": f"box_{idx}", "type": "box", "xyz": xyz,
                "rpy": rpy_of(R), "size": [float(v) for v in ext]}
    return prim, colour


def main(pkg, yin, yout, cout):
    root = ET.parse(pkg + "/urdf/push_back_shelf.urdf").getroot()
    cache = {}
    collision, colours = {}, {}
    for link in root.findall("link"):
        vis = link.find("visual")
        if vis is None or vis.find("geometry/mesh") is None:
            continue
        name = link.get("name")
        o = vis.find("origin")
        key = (vis.find("geometry/mesh").get("filename"),
               o.get("xyz") if o is not None else "", o.get("rpy") if o is not None else "")
        if key not in cache:
            mesh = F.link_mesh(root, pkg, name)
            m = mesh.copy()
            m.merge_vertices(digits_vertex=5)
            comps = [c for c in m.split(only_watertight=False)
                     if c.bounding_box_oriented.primitive.extents.max() >= MIN_MEMBER_M]
            fitted = [fit_member(c, i) for i, c in enumerate(comps)]
            kinds = collections.Counter(p["type"] for p, _ in fitted)
            print(f"{name:16s} {key[0]:28s} members={len(comps):3d} {dict(kinds)}", flush=True)
            cache[key] = fitted
        fitted = cache[key]
        collision[name] = {"combine": "replace", "primitives": [p for p, _ in fitted]}
        colours[name] = {p["name"]: c for p, c in fitted}
    cfg = yaml.safe_load(open(yin, encoding="utf-8"))
    # the base component is renamed base_link in the URDF; key it by its SW name
    if "base_link" in collision:
        collision[cfg["base"]] = collision.pop("base_link")
    cfg["collision"] = collision
    with open(yout, "w", encoding="utf-8") as f:
        yaml.safe_dump(cfg, f, allow_unicode=True, sort_keys=False, width=200)
    with open(cout, "w", encoding="utf-8") as f:
        json.dump(colours, f, ensure_ascii=False, indent=1)


if __name__ == "__main__":
    main(*sys.argv[1:5])
