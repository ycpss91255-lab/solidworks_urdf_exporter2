import json
import os
import posixpath
import re
import xml.etree.ElementTree as ET

GLB_CACHE_SUFFIX = ".v2.glb"  # v1 (.glb) truncated 3DXML channels


def link_mirror_sources(root):
    """Read generated link provenance from a URDF parsed with comments."""
    sources = {}
    for link in root.findall("link"):
        name = link.get("name")
        if not name:
            continue
        for node in link:
            if node.tag is not ET.Comment:
                continue
            match = re.search(r'mirrored_from="([^"]*)"', node.text or "")
            if match:
                sources[name] = match.group(1)
    return sources


def graph_origin(pkg_dir):
    """``(source CAD file, configuration)`` this package was extracted from.

    The file is None unless it is still reachable -- that is what a re-extract
    would re-open, so an unreachable one must not offer the choice.  The
    configuration is None on packages from before it was recorded; re-extracting
    those falls back to the file's saved-active one, as they were built."""
    try:
        with open(os.path.join(pkg_dir or "", "graph.json"),
                  encoding="utf-8") as f:
            g = json.load(f)
        src, cfg = g.get("source_assembly"), g.get("configuration")
    except (OSError, ValueError, TypeError):
        return None, None
    return (src if src and os.path.isfile(src) else None), cfg


def cad_robot_name(pkg_dir):
    """The robot a CAD package builds: graph.json's ``robot_name``.

    ``build`` writes that robot to ``urdf/<robot_name>.urdf`` and a variant
    of it to ``urdf/<robot_name>_<variant>.urdf``; the editor reads its
    joint config from ``<robot_name>.joints.yaml``.

    Parameters
    ----------
    pkg_dir : str
        A package directory holding graph.json.

    Returns
    -------
    str
        The robot name.

    Raises
    ------
    ValueError
        When graph.json cannot be read or names no robot.
    """
    gj = os.path.join(pkg_dir, "graph.json")
    try:
        with open(gj, encoding="utf-8") as f:
            name = json.load(f).get("robot_name")
    except (OSError, ValueError, AttributeError) as e:
        raise ValueError(f"cannot read the robot name from {gj}: {e}") from e
    if not isinstance(name, str) or not name.strip():
        raise ValueError(f"{gj} names no robot (robot_name: {name!r})")
    return name


def resolve_package(path):
    """Accept a package dir, a dir containing urdf/, or a .urdf path; return
    ``(pkg_dir, urdf_rel)`` or raise ValueError.

    A CAD package (one with graph.json) is the robot graph.json names:
    ``urdf/<robot_name>.urdf``, whichever other URDFs (build variants)
    ``urdf/`` holds, and whether or not that one has been built yet.  Any other directory opens its
    alphabetically first URDF."""
    path = os.path.abspath(os.path.expanduser(str(path).strip().strip('"')))
    if os.path.isfile(path) and path.lower().endswith(".urdf"):
        urdf_dir = os.path.dirname(path)
        pkg = os.path.dirname(urdf_dir) \
            if os.path.basename(urdf_dir).lower() == "urdf" else urdf_dir
        return pkg, os.path.relpath(path, pkg).replace("\\", "/")
    if os.path.isdir(path):
        for sub in ("urdf", "."):
            d = os.path.normpath(os.path.join(path, sub))
            if os.path.isdir(d):
                # skip dotfiles -- e.g. the hidden .<name>.live.urdf overlay copy
                urdfs = sorted(f for f in os.listdir(d)
                               if f.lower().endswith(".urdf")
                               and not f.startswith("."))
                if urdfs:
                    if cad_mode(path):
                        return path, posixpath.join(
                            "urdf", cad_robot_name(path) + ".urdf")
                    rel = os.path.relpath(os.path.join(d, urdfs[0]), path)
                    return path, rel.replace("\\", "/")
        raise ValueError(f"no *.urdf under {path}")
    raise ValueError(f"not a package dir or .urdf file: {path}")


def cad_mode(pkg_dir):
    """True when the package has a CAD graph (the joints.yaml + build() path);
    False for a plain URDF opened directly (the overlay path)."""
    return bool(pkg_dir) and os.path.exists(os.path.join(pkg_dir, "graph.json"))
