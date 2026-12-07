"""Rebuild the colour table of an existing primitive URDF from another mesh
package (same CAD, new colours); the primitive geometry is not touched.

Each primitive takes the majority face colour of the mesh member (connected
component) whose OBB centre is nearest to the primitive's centre, in the link
frame.  Links are matched by name, else by the nearest link-frame origin in
the world (for a re-export whose link names changed).

usage: recolour.py <primitive urdf> <mesh pkg dir> <colours.json out>
"""
import collections
import glob
import json
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np

from sw2robot.exporter import collision_fit as F
from sw2robot.exporter.geometry import urdf_origin_matrix

MIN_MEMBER_M = 0.005


def world_poses(root):
    child = {j.find("child").get("link"): j for j in root.findall("joint")}
    cache = {}

    def pose(n):
        if n not in cache:
            j = child.get(n)
            cache[n] = (np.eye(4) if j is None else
                        pose(j.find("parent").get("link")) @ urdf_origin_matrix(j.find("origin")))
        return cache[n]
    return {l.get("name"): pose(l.get("name")) for l in root.findall("link")}


def members(mesh):
    m = mesh.copy()
    m.merge_vertices(digits_vertex=5)
    out = []
    for c in m.split(only_watertight=False):
        obb = c.bounding_box_oriented.primitive
        if obb.extents.max() < MIN_MEMBER_M:
            continue
        col = collections.Counter(
            map(tuple, np.asarray(c.visual.face_colors)[:, :4])).most_common(1)[0][0]
        out.append((np.asarray(obb.transform)[:3, 3],
                    [round(int(v) / 255.0, 4) for v in col]))
    return out


def main(prim_urdf, pkg, out):
    P = ET.parse(prim_urdf).getroot()
    urdfs = sorted(glob.glob(os.path.join(pkg, "urdf", "*.urdf")))
    M = ET.parse(urdfs[0]).getroot()
    mesh_links = {l.get("name") for l in M.findall("link")
                  if l.find("visual/geometry/mesh") is not None}
    pw, mw = world_poses(P), world_poses(M)
    table, cache, worst = {}, {}, (0.0, "")
    for link in P.findall("link"):
        vis = link.findall("visual")
        if not vis:
            continue
        name = link.get("name")
        src = name if name in mesh_links else min(
            mesh_links, key=lambda n: np.linalg.norm(mw[n][:3, 3] - pw[name][:3, 3]))
        mv = next(l for l in M.findall("link") if l.get("name") == src).find("visual")
        key = (mv.find("geometry/mesh").get("filename"),
               tuple(sorted(mv.find("origin").attrib.items())))
        if key not in cache:
            cache[key] = members(F.link_mesh(M, pkg, src))
        mem = cache[key]
        centres = np.array([c for c, _ in mem])
        table[name] = {}
        for v in vis:
            xyz = np.array([float(s) for s in v.find("origin").get("xyz").split()])
            d = np.linalg.norm(centres - xyz, axis=1)
            i = int(d.argmin())
            table[name][v.get("name")] = mem[i][1]
            if d[i] > worst[0]:
                worst = (float(d[i]), f"{name}/{v.get('name')} <- {src}")
    with open(out, "w", encoding="utf-8") as f:
        json.dump(table, f, ensure_ascii=False, indent=1)
    used = collections.Counter(tuple(c) for t in table.values() for c in t.values())
    print(f"wrote {out}: {len(table)} links; colours {dict(used)}")
    print(f"largest primitive-to-member centre distance: {worst[0] * 1000:.3f} mm ({worst[1]})")


if __name__ == "__main__":
    main(*sys.argv[1:4])
