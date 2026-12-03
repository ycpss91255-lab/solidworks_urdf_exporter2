"""Replace every mesh <visual> with the link's collision primitives, coloured
by the CAD colour of the member each primitive was fitted to.

usage: visuals.py <urdf in> <colours.json> <urdf out>
"""
import json
import re
import sys

src, colours_path, dst = sys.argv[1:4]
text = open(src, encoding="utf-8").read()
colours = json.load(open(colours_path, encoding="utf-8"))
mats = {}


def mat_name(rgba):
    key = tuple(rgba)
    if key not in mats:
        mats[key] = "cad_%02x%02x%02x" % tuple(round(v * 255) for v in rgba[:3])
    return mats[key]


link_re = re.compile(r'(  <link name="([^"]+)">\n)(.*?)(  </link>)', re.S)
vis_re = re.compile(r"    <visual>\n.*?    </visual>\n", re.S)
col_re = re.compile(
    r'    <collision name="([^"]+)">\n(      <origin[^\n]*\n)'
    r'      <geometry>\n(        <(?:box|cylinder|sphere)[^\n]*\n)      </geometry>\n'
    r'    </collision>\n')


def fix(m):
    head, name, body, tail = m.groups()
    if "<visual>" not in body:
        return m.group(0)
    base = colours.get(name) or colours.get("base_link" if name == "base_link" else name)
    prims = col_re.findall(body)
    if not prims or base is None:
        raise SystemExit(f"link {name}: mesh visual but no primitives/colours")
    vis = []
    for pname, origin, geom in prims:
        rgba = base[pname]
        vis.append(
            f'    <visual name="{pname}">\n{origin}      <geometry>\n{geom}'
            f'      </geometry>\n      <material name="{mat_name(rgba)}">\n'
            f'        <color rgba="{" ".join(f"{v:g}" for v in rgba)}"/>\n'
            f"      </material>\n    </visual>\n")
    body = vis_re.sub(lambda _m: "".join(vis), body, count=1)
    return head + body + tail


# base_link colours were keyed by the URDF name in colours.json
text = link_re.sub(fix, text)
open(dst, "w", encoding="utf-8", newline="\n").write(text)
print(f"wrote {dst}; materials: {sorted(mats.values())}")
