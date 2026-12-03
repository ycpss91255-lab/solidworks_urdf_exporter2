"""Checks of the primitive URDF against the mesh build.

usage: check.py <primitive urdf> <mesh pkg dir> <original 88-link urdf>
"""
import sys
import xml.etree.ElementTree as ET

import numpy as np
import trimesh

from sw2robot.exporter import collision_fit as F

prim_path, mesh_pkg, orig_path = sys.argv[1:4]
text = open(prim_path, encoding="utf-8").read()
print("'<mesh' count:", text.count("<mesh"))
P = ET.parse(prim_path).getroot()
O = ET.parse(orig_path).getroot()
M = ET.parse(mesh_pkg + "/urdf/push_back_shelf.urdf").getroot()
for tag, r in (("primitive", P), ("original", O)):
    js = r.findall("joint")
    print(f"{tag}: links={len(r.findall('link'))} prismatic="
          f"{sum(j.get('type') == 'prismatic' for j in js)} fixed="
          f"{sum(j.get('type') == 'fixed' for j in js)}")
print("same link names as original:",
      sorted(l.get("name") for l in P.findall("link")) ==
      sorted(l.get("name") for l in O.findall("link")))
# Z up: the root rotation sits on the base's first-level placement; compare
# every joint origin with the original export
diff = 0
for j in O.findall("joint"):
    pj = next(x for x in P.findall("joint") if x.get("name") == j.get("name"))
    for t in ("origin", "axis", "limit", "parent", "child"):
        a, b = j.find(t), pj.find(t)
        if (a is None) != (b is None) or (a is not None and a.attrib != b.attrib):
            diff += 1
            print("  DIFF", j.get("name"), t, a.attrib if a is not None else None,
                  b.attrib if b is not None else None)
print("joint origin/axis/limit/parent/child differences vs original:", diff)
for j in P.findall("joint"):
    if j.get("type") == "prismatic":
        print("  prismatic", j.get("name"), "axis", j.find("axis").get("xyz"),
              "limit", j.find("limit").get("lower"), j.find("limit").get("upper"))
        break


def link_world(root):
    """link -> 4x4 world pose from the joint tree."""
    from sw2robot.exporter.geometry import urdf_origin_matrix
    child = {j.find("child").get("link"): j for j in root.findall("joint")}
    cache = {}

    def pose(n):
        if n in cache:
            return cache[n]
        j = child.get(n)
        T = np.eye(4) if j is None else pose(j.find("parent").get("link")) @ urdf_origin_matrix(j.find("origin"))
        cache[n] = T
        return T
    return pose


pose = link_world(P)
# world bounding box of the whole robot from primitives (Z up check)
from sw2robot.exporter.collision import Primitive
from sw2robot.exporter.geometry import urdf_origin_matrix


def prim_meshes(link):
    out = []
    for v in link.findall("visual"):
        g = v.find("geometry")[0]
        if g.tag == "box":
            m = trimesh.creation.box(extents=[float(x) for x in g.get("size").split()])
        elif g.tag == "cylinder":
            m = trimesh.creation.cylinder(radius=float(g.get("radius")), height=float(g.get("length")))
        else:
            m = trimesh.creation.icosphere(radius=float(g.get("radius")))
        m.apply_transform(urdf_origin_matrix(v.find("origin")))
        out.append(m)
    return trimesh.util.concatenate(out) if out else None


allw = []
rows = []
cache = {}
for link in P.findall("link"):
    pm = prim_meshes(link)
    if pm is None:
        continue
    name = link.get("name")
    w = pm.copy()
    w.apply_transform(pose(name))
    allw.append(w.bounds)
    mv = next(l for l in M.findall("link") if l.get("name") == name).find("visual")
    key = (mv.find("geometry/mesh").get("filename"), mv.find("origin").attrib.get("rpy"))
    if key not in cache:
        cache[key] = F.link_mesh(M, mesh_pkg, name).bounds
    mb = cache[key]
    off = np.abs(pm.bounds - mb)
    rows.append((off.max(), name, key[0].split("/")[-1], pm.bounds, mb))
b = np.array(allw)
lo, hi = b[:, 0].min(0), b[:, 1].max(0)
print("whole robot world AABB (m): min", np.round(lo, 3), "max", np.round(hi, 3),
      "-> extent", np.round(hi - lo, 3))
rows.sort(key=lambda r: -r[0])
print("worst 5 primitive-vs-mesh AABB offsets (link frame, max over the 6 faces):")
for off, name, f, pb, mb in rows[:5]:
    print(f"  {name:16s} {f:20s} {off * 1000:8.3f} mm  prim {np.round(pb, 4).tolist()}  mesh {np.round(mb, 4).tolist()}")
print("links compared:", len(rows))
