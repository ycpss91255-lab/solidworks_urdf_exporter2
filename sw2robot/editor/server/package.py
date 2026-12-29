"""Read what a package folder holds: its URDF, links, masses, notes and colours."""
import logging
import posixpath
from sw2robot.exporter import sectioncfg
from sw2robot.exporter.package_file import PackageFileError
from sw2robot.exporter.sectioncfg import colors_map, frame_only_set
from .yamldoc import _yaml_config
import json
import os
import re
import urllib.parse
from pathlib import Path

from sw2robot.exporter.jointcfg_text import (
    effective_joint_config as _effective_joint_config,
)
from sw2robot.exporter.names import (
    config_link_index,
    config_link_keys,
    package_names,
    rename_inverse,
    served_link_index,
    served_urdf_path,
)
from sw2robot.exporter.package_paths import cad_mode as _cad_mode
from sw2robot.exporter.package_paths import link_mirror_sources
from sw2robot.exporter.package_paths import resolve_package as _resolve_package

from .commit import JointsYamlRefused, _rebuild_cad
from .yamldoc import (
    _ROOT_CAD_FRAME_KEYS,
    _package_joint_settings,
    _read_cfg,
)

# the sidecar mesh.py writes next to the meshes, recording which
# (part file, configuration) produced each one


logger = logging.getLogger(__name__)


def _graph_origin(pkg_dir):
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


def _cad_robot_name(pkg_dir):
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


def _resolve_package(path):
    """Accept a package dir, a dir containing urdf/, or a .urdf path; return
    ``(pkg_dir, urdf_rel)`` or raise ValueError.

    A CAD package (one with graph.json) is the robot graph.json names:
    ``urdf/<robot_name>.urdf``, whichever other URDFs (build variants)
    ``urdf/`` holds, and whether or not that one has been built yet (see
    :func:`_build_missing_base_urdf`).  Its other ``.urdf`` files are
    refused (:func:`_require_cad_robot_urdf`).  Any other directory opens
    its alphabetically first URDF."""
    path = os.path.abspath(os.path.expanduser(str(path).strip().strip('"')))
    if path.lower().endswith(".urdf") and not os.path.isdir(path):
        urdf_dir = os.path.dirname(path)
        pkg = os.path.dirname(urdf_dir) \
            if os.path.basename(urdf_dir).lower() == "urdf" else urdf_dir
        rel = os.path.relpath(path, pkg).replace("\\", "/")
        if not os.path.isfile(path) and not _cad_mode(pkg):
            raise ValueError(f"not a package dir or .urdf file: {path}")
        if _cad_mode(pkg):
            # the base robot's URDF opens before it is built, as the folder
            # does (_build_missing_base_urdf)
            _require_cad_robot_urdf(pkg, rel)
            # the base robot's own path, as the folder opens it
            return pkg, posixpath.join("urdf", _cad_robot_name(pkg) + ".urdf")
        return pkg, rel
    if os.path.isdir(path):
        for sub in ("urdf", "."):
            d = os.path.normpath(os.path.join(path, sub))
            if os.path.isdir(d):
                # skip dotfiles -- e.g. the hidden .<name>.live.urdf overlay copy
                urdfs = sorted(f for f in os.listdir(d)
                               if f.lower().endswith(".urdf")
                               and not f.startswith("."))
                if urdfs:
                    if _cad_mode(path):
                        return path, posixpath.join(
                            "urdf", _cad_robot_name(path) + ".urdf")
                    rel = os.path.relpath(os.path.join(d, urdfs[0]), path)
                    return path, rel.replace("\\", "/")
        raise ValueError(f"no *.urdf under {path}")
    raise ValueError(f"not a package dir or .urdf file: {path}")


def _package_variant_names(pkg_dir, urdf_rel):
    """The build variants the joint config of ``urdf_rel``'s robot defines.

    Raises
    ------
    PackageFileError
        When the joint config exists but cannot be read.
    ValueError
        When it is not a valid joint config.
    """
    from sw2robot.exporter.variant import variant_names

    yml = _joints_yaml_path(pkg_dir, urdf_rel)
    try:
        with open(yml, encoding="utf-8") as f:
            txt = f.read()
    except FileNotFoundError:
        txt = ""
    except OSError as e:
        raise PackageFileError(yml, e) from e
    return variant_names(_yaml_config(txt))


def _require_cad_robot_urdf(pkg_dir, urdf_rel):
    """Refuse a ``.urdf`` of a CAD package that is not the robot graph.json
    names: the editor works from the graph and that robot's joint config,
    so any other file (a build variant's URDF, a stray copy) would show one
    robot and edit and export another.

    ``urdf/<robot_name>.urdf`` passes, built or not (file names compared
    the way the file system does, so case alone differs on Windows only).

    Raises
    ------
    ValueError
        For any other file; for a variant the joint config defines, the
        message gives the command and the editor steps that open it.
    """
    robot = _cad_robot_name(pkg_dir)
    base = posixpath.join("urdf", robot + ".urdf")
    if os.path.normcase(urdf_rel) == os.path.normcase(base):
        return
    full = os.path.join(pkg_dir, *urdf_rel.split("/"))
    stem = os.path.splitext(os.path.basename(urdf_rel))[0]
    if posixpath.dirname(urdf_rel) == "urdf":
        for name in _package_variant_names(pkg_dir, base):
            if os.path.normcase(stem) == os.path.normcase(f"{robot}_{name}"):
                raise ValueError(
                    f"{full} is the build variant {name!r} of robot "
                    f"{robot!r}; the editor opens it from its package: "
                    f"sw2robot-web \"{pkg_dir}\" --variant {name}  (or open "
                    f"{pkg_dir}, click 'sub-assemblies', choose variant "
                    f"{name!r}, then 'preview collapse' and 'preview robot')")
    raise ValueError(
        f"{full} is not the robot of its package: {pkg_dir} holds robot "
        f"{robot!r} (graph.json), opened as {base} or as the folder itself")


def _cad_mode(pkg_dir):
    """True when the package has a CAD graph (the joints.yaml + build() path);
    False for a plain URDF opened directly (the overlay path)."""
    return bool(pkg_dir) and os.path.exists(os.path.join(pkg_dir, "graph.json"))


def _load_graph(pkg_dir):
    """The package's CAD graph (graph.json); None when there is no package or
    no graph.json.  The one place the editor reads it as a whole and tells a
    missing graph from a broken one.

    Raises
    ------
    PackageFileError
        The file exists but cannot be read or is not a valid graph.
    """
    if not pkg_dir:
        return None
    from sw2robot.exporter.state import GraphState
    gj = os.path.join(pkg_dir, "graph.json")
    try:
        return GraphState.load(gj)
    except FileNotFoundError:
        return None
    except (OSError, ValueError, KeyError, TypeError, AttributeError) as e:
        raise PackageFileError(gj, e) from e


def _joints_yaml_path(pkg_dir, urdf_rel):
    """The package's ``<robot>.joints.yaml`` path, None without a package."""
    if not pkg_dir or not urdf_rel:
        return None
    name = os.path.splitext(os.path.basename(urdf_rel))[0]
    return os.path.join(pkg_dir, name + ".joints.yaml")


def _joint_cfg_of_text(txt, where="joints.yaml"):
    """The joint config held by ``txt`` (``{}`` for an empty one).

    Raises
    ------
    ConfigError
        The text is not valid YAML, repeats a key, or is not a mapping; the
        message names ``where``.
    """
    import yaml

    from sw2robot.exporter import jointcfg as _jointcfg
    try:
        cfg = _jointcfg.loads(txt or "")
    except (yaml.YAMLError, _jointcfg.ConfigError) as e:
        raise _jointcfg.ConfigError(f"{where} cannot be read: {e}") from e
    if not isinstance(cfg, dict):
        raise _jointcfg.ConfigError(
            f"{where} cannot be read: it holds a {type(cfg).__name__}, "
            "not a mapping")
    return cfg


def _load_joint_cfg(pkg_dir, urdf_rel):
    """The package's joint config; ``{}`` when there is no package or no
    joints.yaml.  The one place the readers below load it from.

    Raises
    ------
    ConfigError
        The file exists but cannot be read or is invalid (names the path).
    """
    yml = _joints_yaml_path(pkg_dir, urdf_rel)
    if yml is None:
        return {}
    try:
        with open(yml, encoding="utf-8") as f:
            txt = f.read()
    except FileNotFoundError:
        return {}
    except OSError as e:
        from sw2robot.exporter import jointcfg as _jointcfg
        raise _jointcfg.ConfigError(f"{yml} cannot be read: {e}") from e
    return _joint_cfg_of_text(txt, yml)


def _load_urdf_root(pkg_dir, urdf_rel, comments=False):
    """The root element of the package's built URDF; None when there is no
    package or no such file.  ``comments`` keeps the XML comments (the
    build's notes live there).

    Raises
    ------
    PackageFileError
        The file exists but cannot be read or parsed.
    """
    import xml.etree.ElementTree as ET
    if not pkg_dir or not urdf_rel:
        return None
    path = os.path.join(pkg_dir, urdf_rel)
    parser = (ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
              if comments else None)
    try:
        return ET.parse(path, parser=parser).getroot()
    except FileNotFoundError:
        return None
    except (OSError, ET.ParseError) as e:
        raise PackageFileError(path, e) from e


def _link_table(pkg_dir, urdf_rel):
    """The table of the served URDF: which components each link holds, which
    row made each joint (:mod:`sw2robot.exporter.link_table`), as its build
    wrote it, or rebuilt from graph.json and joints.yaml for a package built
    before the table existed.  Empty without a URDF or a graph.json.

    Parameters
    ----------
    pkg_dir, urdf_rel : str
        The package and its served URDF.

    Returns
    -------
    dict
    """
    from sw2robot.exporter.link_table import package_table

    if not pkg_dir or not urdf_rel:
        return {}
    return package_table(pkg_dir, served_urdf_path(pkg_dir, urdf_rel)) or {}


def _link_mirror_signs(pkg_dir, urdf_rel):
    """``{URDF link name: per-axis signs}`` of the links ``mirror_limbs:``
    generated, as the build recorded them in the served URDF's table
    (:func:`_link_table`): the reflection of the source's link frame into
    the copy's, which a source's ``inertial:`` entry reaches the copy by
    (:func:`~sw2robot.exporter.link_settings.effective_link_settings`)."""
    return {name: tuple(entry["mirror_signs"])
            for name, entry in (_link_table(pkg_dir, urdf_rel).get("links")
                                or {}).items()
            if entry.get("mirror_signs")}


def _link_nodes(pkg_dir, urdf_rel, graph):
    """``{URDF link name: (key, instance nodes)}`` of the served URDF's
    links, as its table (:func:`_link_table`) says; the nodes are the CAD
    components the link holds, its own first and then the parts folded
    into it (an SW2URDF add-in link of several parts), empty for a link no
    component of ``graph`` is behind (generated by ``mirror_limbs:``, a
    frame or a port).

    Parameters
    ----------
    pkg_dir, urdf_rel : str
        The package and its served URDF.
    graph : GraphState

    Returns
    -------
    dict
    """
    return _table_nodes(_link_table(pkg_dir, urdf_rel), graph)


def _table_nodes(table, graph):
    """``{URDF link name: (key, instance nodes)}`` as the link table
    ``table`` says (see :func:`_link_nodes`)."""
    from sw2robot.exporter.instance_tree import InstanceTree

    tree = InstanceTree(graph)
    out = {}
    for name, entry in ((table or {}).get("links") or {}).items():
        paths = entry.get("components") or []
        nodes = [tree.find(p) for p in paths]
        if not nodes or nodes[0] is None:
            nodes = []
        out[name] = (entry.get("key") or name,
                     [n for n in nodes if n is not None])
    return out


def _root_link_masses(root):
    """``{link name -> mass (kg)}`` of the parsed URDF ``root``'s
    ``<inertial>`` (see :func:`_urdf_link_masses`)."""
    out = {}
    for ln in root.findall("link"):
        mass = ln.find("inertial/mass")
        if mass is None:
            continue
        try:
            out[ln.get("name")] = float(mass.get("value"))
        except (TypeError, ValueError):
            pass
    return out


def _config_inertial_entries(index, cfg):
    """``{link key: entry}`` of the joint config's ``inertial:`` section,
    resolved as the build resolves it; an entry that is not a mapping is
    left out."""
    raw = sectioncfg.link_map(cfg, sectioncfg.INERTIAL)
    return {key: value for key, value
            in index.resolve_map(raw, "inertial", report=None).items()
            if isinstance(value, dict)}


def _root_link_mesh_bytes(pkg_dir, urdf_rel, root):
    """:func:`_urdf_link_mesh_bytes` of the parsed URDF ``root``, served as
    ``urdf_rel`` (its relative mesh paths resolve from there)."""
    from ..package_uri import resolve_package_uri
    path = os.path.join(pkg_dir, urdf_rel)
    urdf_dir = os.path.dirname(path)
    sizes, missing = {}, []
    for ln in root.findall("link"):
        name = ln.get("name")
        total, ok, any_mesh = 0, True, False
        for mesh in ln.findall("visual/geometry/mesh"):
            any_mesh = True
            fn = mesh.get("filename") or ""
            if fn.startswith("package://"):
                local = resolve_package_uri(fn, pkg_dir)
            elif fn.startswith("file://"):
                from urllib.request import url2pathname
                local = url2pathname(urllib.parse.urlsplit(fn).path)
            else:
                local = os.path.join(urdf_dir, fn) if fn else None
            if not local or not os.path.isfile(local):
                ok = False
                continue
            total += os.path.getsize(local)
        if not any_mesh:
            continue
        if ok:
            sizes[name] = total
        else:
            missing.append(name)
    return sizes, missing


def _urdf_view_tables(pkg_dir, urdf_rel, served_rel, urdf_text, model):
    """The per-link tables the editor's views (mass total, heat map) read,
    of a URDF of the package other than the built one -- a variant's
    preview, rendered in memory as ``urdf_text`` from ``model`` and served
    as ``served_rel`` -- by the rules ``/api/components`` gives the built
    URDF ``urdf_rel``'s (whose config the overrides come from).

    Returns
    -------
    dict
        ``urdf_masses``, ``urdf_mesh_bytes``, ``urdf_mesh_missing`` and
        ``default_mass_links``, as ``/api/components`` names them.
    """
    import xml.etree.ElementTree as ET

    from sw2robot.exporter.link_table import link_table

    root = ET.fromstring(urdf_text)
    table = link_table(model, urdf_text)
    mesh_bytes, mesh_missing = _root_link_mesh_bytes(pkg_dir, served_rel,
                                                     root)
    flagged = _default_mass_links(pkg_dir, urdf_rel, view=(root, table))
    return {"urdf_masses": _root_link_masses(root),
            "urdf_mesh_bytes": mesh_bytes,
            "urdf_mesh_missing": mesh_missing,
            "default_mass_links": _default_mass_names(
                pkg_dir, urdf_rel, flagged, table=table)}


_MESH_MANIFEST = "cache_manifest.json"


def _clear_mesh_cache(pkg_dir):
    """Invalidate the package's mesh cache; return (meshes invalidated, bytes).

    It does NOT delete the meshes -- it deletes only
    ``meshes/cache_manifest.json``, the record of which (part, configuration)
    each mesh came from.  Without a record a mesh is of unknown configuration,
    which ``mesh._cache_holds_config`` refuses to reuse, so the next extract
    re-exports every one of them from SolidWorks -- the whole point of the
    button -- while the existing meshes stay on disk.

    That difference matters: the re-extract can fail (SolidWorks busy, the
    assembly's references unresolvable), and deleting first would leave the
    user with a package that renders nothing and no way back.  This way a
    failed re-extract costs time, not data.

    graph.json (the extraction result) and <name>.joints.yaml (the user's joint
    edits) are not cache and are never touched."""
    meshes = os.path.join(pkg_dir, "meshes")
    if not os.path.isdir(meshes):
        return 0, 0
    n = size = 0
    for f in os.listdir(meshes):
        p = os.path.join(meshes, f)
        if os.path.isfile(p) and f != _MESH_MANIFEST:
            try:
                size += os.path.getsize(p)
                n += 1
            except OSError:
                pass
    manifest = os.path.join(meshes, _MESH_MANIFEST)
    try:
        os.remove(manifest)
    except FileNotFoundError:
        pass                      # already invalid; the re-extract redoes them
    except OSError as e:
        print(f"[sw2robot.web] could not invalidate the mesh cache: {e!r}")
        return 0, 0
    return n, size


def _build_missing_base_urdf(pkg_dir, urdf_rel):
    """Build a CAD package's robot URDF when only its variants were built.

    The editor shows ``urdf_rel`` and rebuilds it on every edit, so a
    package where ``build --variant`` wrote only ``<robot>_<variant>.urdf``
    gets its robot built from its joint config before it is opened.

    Parameters
    ----------
    pkg_dir, urdf_rel : str
        :func:`_resolve_package`'s result.

    Returns
    -------
    bool
        True when the URDF was built, False when there was nothing to do
        (it exists, or the package has no CAD graph to build from).

    Raises
    ------
    ValueError
        When the build fails or does not write ``urdf_rel``.
    """
    full = os.path.join(pkg_dir, *urdf_rel.split("/"))
    if os.path.isfile(full) or not _cad_mode(pkg_dir):
        return False
    stem = os.path.splitext(os.path.basename(urdf_rel))[0]
    yml = os.path.join(pkg_dir, stem + ".joints.yaml")
    config = yml if os.path.exists(yml) else None
    print(f"[sw2robot.web] {urdf_rel} has not been built; building it from "
          f"graph.json{' and ' + yml if config else ''}")
    try:
        _rebuild_cad(pkg_dir, config_path=config, check_geometry=False)
    except Exception as e:
        raise ValueError(f"could not build {full}: {e}") from e
    if not os.path.isfile(full):
        raise ValueError(f"the build of {pkg_dir} did not write {full}")
    return True


def _dir_is_package(path):
    """True when :func:`_resolve_package` would open ``path``: a ``*.urdf``
    sits DIRECTLY in ``path/urdf/`` or in ``path`` itself.  A bare ``urdf/``
    subdirectory is not enough -- CAD folders often carry an unrelated
    ``urdf/`` tree (e.g. an old export one level deeper), and flagging them
    as packages makes the file browser open them instead of navigating."""
    for sub in ("urdf", "."):
        d = os.path.normpath(os.path.join(path, sub))
        try:
            names = os.listdir(d)
        except OSError:
            continue
        if any(n.lower().endswith(".urdf") and not n.startswith(".")
               for n in names):
            return True
    return False


def _root_frame_metadata(pkg_dir, urdf_rel):
    """Read the mapping recorded by the build that produced this URDF."""
    from sw2robot.exporter.export import ROOT_FRAME_FILE

    try:
        with open(os.path.join(pkg_dir, ROOT_FRAME_FILE), encoding="utf-8") as f:
            metadata = json.load(f)
    except (OSError, ValueError):
        return {}
    if isinstance(metadata, dict) and metadata.get("urdf") == os.path.basename(urdf_rel):
        return metadata
    return {}


# --- joint/link rename overlay (joints.yaml link_names / joint_names) --------
_VALID_NAME = re.compile(r"^[A-Za-z_][0-9A-Za-z_]*$")


def _link_components(graph, cfg, pkg_dir=None):
    """The components the build makes links of: the graph's top-level ones
    plus the parts of every sub-assembly it expands, each keyed by its
    ``link_name`` (the key a URDF link is stamped with).

    Parameters
    ----------
    graph : GraphState
    cfg : dict
        The joint config (its ``exclude:`` / ``expand:`` / ``no_expand:``).
    pkg_dir : str, optional
        The package, whose meshes decide what the build decides from them
        (a copy mated through another feature of its part keeps its pose).

    Returns
    -------
    list of Component
        Top-level components first; an expanded part follows them.
    """
    import contextlib
    import io

    from sw2robot.exporter import model as _M

    with contextlib.redirect_stdout(io.StringIO()):
        built, _adjacency, _ground = _M.from_graph(
            graph, exclude=list(cfg.get("exclude") or []),
            expand=cfg.get("expand"), no_expand=cfg.get("no_expand"),
            pkg_dir=pkg_dir)
    seen = {c.link_name for c in graph.components}
    return list(graph.components) + [c for c in built
                                      if c.link_name not in seen]


def _refuse_shapeless_with_collision(pkg_dir, urdf_rel, txt, keys, which):
    """Refuse to make the links ``keys`` ``which`` (``frame_only`` or
    ``mass_only``) when a ``collision:`` entry names one: such a link has
    no geometry, and the build refuses a collision for it.

    Parameters
    ----------
    pkg_dir, urdf_rel : str
        The package and its served URDF.
    txt : str
        joints.yaml as it is now.
    keys : iterable of str
        The links' keys.
    which : str
        The setting, for the message.

    Raises
    ------
    JointsYamlRefused
        A ``collision:`` entry names one of ``keys``; nothing is written.
    """
    from sw2robot.exporter.state import GraphState

    cfg = _read_cfg(txt)
    if not cfg.get("collision"):
        return
    graph = GraphState.load(os.path.join(pkg_dir, "graph.json"))
    index = config_link_index(pkg_dir, urdf_rel, graph.components)
    busy = sorted(set(keys) & config_link_keys(index, cfg, ("collision",)))
    if busy:
        raise JointsYamlRefused([
            f"collision: link {k!r} has a collision: entry, and {which} "
            f"drops its geometry; remove the collision: entry first"
            for k in busy])


def _urdf_link_keys(pkg_dir):
    """``{URDF link name -> canonical key}`` from the ``key=`` stamps of the
    package's built URDF (see urdf_writer._provenance_comment).  Empty when
    there is no URDF or none of its links is stamped (an older build)."""
    import xml.etree.ElementTree as ET

    from sw2robot.exporter.pbr import provenance

    path = served_urdf_path(pkg_dir)
    if path is None:
        return {}
    try:
        parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
        root = ET.parse(path, parser=parser).getroot()
    except (OSError, ET.ParseError):
        return {}
    out = {}
    for link in root.findall("link"):
        key = provenance(link).get("key")
        if key and link.get("name"):
            out[link.get("name")] = key
    return out


def _names_inverse(txt, key, pkg_dir):
    return rename_inverse(_effective_joint_config(txt, pkg_dir), key)


def _link_names_inverse(yml_txt, pkg_dir=None, *, joint_entries=False):
    """``{URDF (display) link name -> component key}`` for an edit request.

    The built URDF's ``key=`` stamps say exactly which link each emitted name
    is -- after the writer's sanitising, de-duplication and the root's
    ``base_link`` -- so with ``pkg_dir`` they are the map.  Without them (no
    package, an unbuilt or older URDF) it is the inverse of ``link_names:``
    plus ``base_link -> base:``."""
    inv = _names_inverse(yml_txt, "link_names", pkg_dir)
    try:
        cfg = _effective_joint_config(yml_txt, pkg_dir)
    except (OSError, ValueError, TypeError):
        return inv
    base = cfg.get("base")
    root_name = cfg.get("root_link_name", "base_link")
    if base and root_name:
        inv[root_name] = base
    if not pkg_dir:
        return inv
    stamped = _urdf_link_keys(pkg_dir)
    if stamped:
        inv = stamped

    from sw2robot.exporter.model import legacy_link_aliases
    from sw2robot.exporter.state import GraphState

    try:
        graph = GraphState.load(os.path.join(pkg_dir, "graph.json"))
    except (OSError, ValueError):
        return inv
    aliases = {old: comp.link_name
               for old, comp in legacy_link_aliases(graph.components).items()}
    if not aliases and not stamped:
        # no non-ASCII part had an old key: nothing to translate
        return inv
    current = {name: c.link_name for c in graph.components
               for name in (c.name, c.link_name)}
    current.update(aliases)
    explicit = cfg.get("link_names") or {}
    inv = {display: current.get(key, key) for display, key in inv.items()
           if key not in aliases or aliases[key] not in explicit
           or display == root_name}
    for old, key in aliases.items():
        inv.setdefault(old, key)

    if joint_entries:
        # A row is looked up by its child as the row spells it.
        stored = {}
        for entry in cfg.get("joints") or []:
            between = entry.get("between") or []
            child = entry.get("child") or (between[1] if len(between) == 2 else None)
            if child in current:
                stored[current[child]] = child
        inv = {display: stored.get(key, key) for display, key in inv.items()}
        for key, child in stored.items():
            inv.setdefault(key, child)
    return inv


def _read_frame_only(pkg_dir, urdf_rel):
    """The component names listed under ``frame_only:`` in the package's
    joints.yaml; empty set when there is no package/config/block."""
    if not pkg_dir or not urdf_rel:
        return set()
    name = os.path.splitext(os.path.basename(urdf_rel))[0]
    yml = os.path.join(pkg_dir, name + ".joints.yaml")
    if not os.path.exists(yml):
        return set()
    try:
        cfg = _package_joint_settings(yml, pkg_dir)
    except (OSError, ValueError, TypeError):
        return set()
    return {str(x) for x in (cfg.get("frame_only") or [])}


def _read_colors(pkg_dir, urdf_rel):
    """``{component link name -> '#RRGGBB'}`` from the package's joints.yaml
    ``colors:`` block; empty when there is no package/config/block."""
    if not pkg_dir or not urdf_rel:
        return {}
    name = os.path.splitext(os.path.basename(urdf_rel))[0]
    yml = os.path.join(pkg_dir, name + ".joints.yaml")
    if not os.path.exists(yml):
        return {}
    try:
        cfg = _package_joint_settings(yml, pkg_dir)
    except (OSError, ValueError, TypeError):
        return {}
    colors = cfg.get("colors")
    return colors if isinstance(colors, dict) else {}


def _viewer_colors(pkg_dir, urdf_rel):
    """``{URDF link name -> '#RRGGBB'}``: the ``colors:`` block resolved to
    the links it means (see :class:`~sw2robot.exporter.linkref.LinkIndex`)
    and keyed by the name the viewer shows them under.  An entry naming no
    single link is left out, as the export leaves it out; the build reports
    it.  Without a built URDF, the block as stored."""
    raw = _read_colors(pkg_dir, urdf_rel)
    index = (served_link_index(pkg_dir, served_urdf_path(pkg_dir, urdf_rel))
             if raw else None)
    if index is None:
        return raw
    by_key = index.resolve_map(raw, "colors", report=None)
    return {name: by_key[key] for name, key in index.outputs().items()
            if key in by_key}


# SolidWorks uses this density (kg/m^3) when a part has no material assigned, so
# a mass computed from it is a silent guess -- see _default_mass_links.
_DEFAULT_SW_DENSITY = 1000.0


def _links_without_inertial(pkg_dir, urdf_rel):
    """Names of the built URDF's links that have no ``<inertial>``."""
    import xml.etree.ElementTree as ET

    try:
        root = ET.parse(os.path.join(pkg_dir, urdf_rel)).getroot()
    except (OSError, ET.ParseError):
        return []
    return [link.get("name") for link in root.findall("link")
            if link.find("inertial") is None]


def _default_mass_links(pkg_dir, urdf_rel):
    """Link names whose mass looks like an unreviewed SolidWorks *default*.

    A part with no material assigned still gets a mass from SolidWorks' default
    density (~1000 kg/m^3), which then flows into the URDF labelled as an exact
    value -- a silent error. A link with an inertial in the built URDF is flagged
    when its material is unset OR its density is the SW default, UNLESS the user
    has resolved it: a per-link mass
    (`masses:`) or density (`densities:`) override, a manual SolidWorks mass
    override (``sw_mass_overridden``), or an explicit acknowledgement
    (`mass_reviewed:`).  A mirror copy that already took its source part's mass
    properties (``mass_inherited_from``) is resolved too -- its material really
    is unset, but the weight it carries is the source's real one, not a
    default.  A sub-assembly link never carries a material of its own -- its
    SolidWorks mass is the sum of its parts' -- so it is judged by those parts
    (recursively) when their extract is available. Returns an empty set when
    the CAD graph or built URDF is unavailable or unreadable."""
    if not pkg_dir or not urdf_rel:
        return set()
    gj = os.path.join(pkg_dir, "graph.json")
    if not os.path.exists(gj):
        return set()
    from sw2robot.exporter.instance_tree import InstanceTree
    from sw2robot.exporter.state import GraphState
    try:
        gs = GraphState.load(gj)
    except (OSError, ValueError, TypeError):
        return set()
    name = os.path.splitext(os.path.basename(urdf_rel))[0]
    yml = os.path.join(pkg_dir, name + ".joints.yaml")
    txt = ""
    cfg = {}
    if os.path.exists(yml):
        try:
            txt = Path(yml).read_text(encoding="utf-8")
            cfg = _read_cfg(txt, pkg_dir)
        except (OSError, ValueError, TypeError):
            cfg = {}
    index = config_link_index(pkg_dir, urdf_rel, gs.components)
    inverse = _cad_inertial_link_keys(pkg_dir, urdf_rel, txt if cfg else "")
    inertial_links = {inverse.get(name, index.match(name).key or name)
                      for name in _urdf_link_inertials(pkg_dir, urdf_rel)}
    inertial = cfg.get("inertial") or {}
    # override / acknowledgement keys name a link as any per-link key does
    settled = config_link_keys(
        config_link_index(pkg_dir, urdf_rel, gs.components), cfg,
        ("densities", "masses", "mass_reviewed"))
    if isinstance(inertial, dict):
        settled.update(key for key, fields in index.resolve_map(
            inertial, "inertial", report=None).items()
            if isinstance(fields, dict) and fields.get("mass") is not None)

    def _resolved(c, link):
        if link not in inertial_links or link in settled:
            return True
        if getattr(c, "mass_inherited_from", None):
            return True
        return bool(getattr(c, "sw_mass_overridden", False))

    # a link generated by `mirror_limbs:` has no component here at all, so it can
    # never be flagged -- but say so explicitly rather than leaving it to the
    # fact that the loop below only walks gs.components

    def _default_mass(node):
        c = node.record
        if node.is_subassembly:
            # default only if one of its parts is (config overrides name URDF
            # links, so inside a collapsed sub-assembly only the SolidWorks-side
            # resolutions apply).  Internals that were not extracted -- or a
            # cyclic reference -- cannot be judged, so they stay flagged.
            if node.subgraph is None or not node.children:
                return True
            return any(
                _default_mass(p) for p in node.children
                if not (getattr(p.record, "mass_inherited_from", None)
                        or getattr(p.record, "sw_mass_overridden", False)))
        material_unset = not c.material
        density_default = (c.density is not None
                           and abs(c.density - _DEFAULT_SW_DENSITY) < 1.0)
        return material_unset or density_default

    # a link without an <inertial> (frame-only) carries no mass to review
    index = config_link_index(pkg_dir, urdf_rel, gs.components)
    massless = config_link_keys(
        index, {"links": _links_without_inertial(pkg_dir, urdf_rel)}, ("links",))

    # a sub-assembly the build expanded is no URDF link: its parts are, so
    # they are judged (and resolved by their own keys) one by one
    urdf_links = {inverse.get(name, index.match(name).key or name)
                  for name in _urdf_link_names(pkg_dir, urdf_rel)}

    flagged = set()

    def _visit(node, link):
        # Nested expansions may emit only grandchildren. _resolved filters
        # out descendants with no emitted inertial.
        if node.is_subassembly and link not in urdf_links:
            for ch in node.children:
                if ch.link_name is not None:
                    _visit(ch, ch.link_name)
            return
        if link in massless or _resolved(node.record, link):
            return
        if _default_mass(node):
            flagged.add(link)

    for node in InstanceTree(gs).roots:
        _visit(node, node.record.link_name)
    return flagged


def _urdf_link_names(pkg_dir, urdf_rel):
    """Every ``<link name=...>`` in the built URDF, in document order.

    ``_urdf_link_masses`` only reports links that HAVE an ``<inertial>``, so a
    frame-only link would vanish from the editor's per-link metadata (and with
    it the checkbox that turns it back on).  Empty on any parse failure."""
    if not pkg_dir or not urdf_rel:
        return []
    path = os.path.join(pkg_dir, urdf_rel)
    if not os.path.exists(path):
        return []
    import xml.etree.ElementTree as ET
    try:
        root = ET.parse(path).getroot()
    except (OSError, ET.ParseError, ValueError):
        return []
    return [ln.get("name") for ln in root.findall("link") if ln.get("name")]


def _link_cad_paths(graph, names, inv, *, hidden_paths=None):
    """The CAD instance path of every built link, for the editor's tree view.

    The side panel groups link rows by the sub-assembly they come from, as in
    the FeatureManager tree.  This only describes where each link's part sits
    in the CAD assembly; it never changes the build.

    Parameters
    ----------
    graph : GraphState
        The package's extracted CAD graph.
    names : list of str
        The built URDF's link names (display names).
    inv : dict
        Display link name -> graph component key (link name or Name2), as
        ``_link_names_inverse`` returns it.

    Returns
    -------
    dict
        Display link name -> list of SolidWorks Name2 segments from the top
        assembly down to the link's own component, for example
        ``["leg-1", "foot-1", "horn-1"]``.  A link that names no component at
        any depth (a coordinate-system frame, a generated link) is left out;
        the editor places it next to its kinematic parent.
    """
    from sw2robot.exporter.model import safe_name

    by_link, by_name = {}, {}
    hidden = set(graph.hidden)
    subs = graph.subassemblies or {}

    def walk(comps, prefix, link_prefix, depth):
        for c in comps:
            path = [*prefix, c.name]
            if hidden_paths is not None and "/".join(path) in hidden:
                # Preserve duplicate occurrences so navigation can reject ambiguity.
                hidden_paths.append("/".join(path))
            # the build names an expanded child "<instance link>__<child link>"
            # (model._expand_one), so the same rule finds it here
            link = (safe_name(f"{link_prefix}__{c.link_name}")
                    if link_prefix else c.link_name)
            by_link.setdefault(link, path)
            by_name.setdefault("/".join(path), path)
            sub = subs.get(c.part_path) if c.is_subassembly else None
            if sub is not None and depth < 32:
                walk(sub.components, path, link, depth + 1)

    walk(graph.components, [], "", 0)
    longest_first = sorted(by_link, key=len, reverse=True)
    out = {}
    for dl in names:
        key = str(inv.get(dl, dl))
        path = by_link.get(key) or by_name.get(key) or by_link.get(dl)
        if path is None:
            # a link the build named below a component (a merged or renamed
            # child whose exact name the walk above cannot predict) sits in
            # that component's group
            owner = next((ln for ln in longest_first
                          if key.startswith(ln + "__")), None)
            if owner is not None:
                path = [*by_link[owner], key]
        if path is not None:
            out[dl] = list(path)
    return out


def _urdf_link_masses(pkg_dir, urdf_rel):
    return {name: fields["mass"] for name, fields in
            _urdf_link_inertials(pkg_dir, urdf_rel).items()}


def _urdf_link_inertials(pkg_dir, urdf_rel):
    """Read the effective inertials from the built URDF, keyed by link name."""
    from sw2robot.exporter.inertia import INERTIA_KEYS

    if not pkg_dir or not urdf_rel:
        return {}
    path = os.path.join(pkg_dir, urdf_rel)
    if not os.path.exists(path):
        return {}
    import xml.etree.ElementTree as ET
    out = {}
    try:
        root = ET.parse(path).getroot()
    except (OSError, ET.ParseError, ValueError):
        return {}
    for ln in root.findall("link"):
        item = ln.find("inertial")
        if item is None:
            continue
        mass, origin, tensor = item.find("mass"), item.find("origin"), item.find("inertia")
        try:
            fields = {"mass": float(mass.get("value"))}
            for key, attribute in (("com", "xyz"), ("rpy", "rpy")):
                value = origin.get(attribute, "0 0 0") if origin is not None else "0 0 0"
                fields[key] = [float(x) for x in value.split()]
            if tensor is not None:
                fields.update({key: float(tensor.get(key, 0)) for key in INERTIA_KEYS})
            out[ln.get("name")] = fields
        except (AttributeError, TypeError, ValueError):
            pass
    return out


def _urdf_link_mesh_bytes(pkg_dir, urdf_rel):
    """On-disk size of each link's ``<visual>`` mesh files, from the built URDF.

    Returns ``({link name -> bytes}, [links with an unresolvable mesh])``.  This
    is the load / package-size cost of a link, which the viewer cannot see:
    the same triangles weigh several times more as text COLLADA than as GLB.
    A link any of whose visual meshes cannot be found is reported in the second
    list and left OUT of the sizes, rather than given a partial number that
    would rank it lighter than it is.  ``<collision>`` meshes are not counted.
    Both empty on any parse failure.
    """
    if not pkg_dir or not urdf_rel:
        return {}, []
    path = os.path.join(pkg_dir, urdf_rel)
    if not os.path.exists(path):
        return {}, []
    import xml.etree.ElementTree as ET

    from ..package_uri import resolve_package_uri
    try:
        root = ET.parse(path).getroot()
    except (OSError, ET.ParseError, ValueError):
        return {}, []
    urdf_dir = os.path.dirname(path)
    sizes, missing = {}, []
    for ln in root.findall("link"):
        name = ln.get("name")
        total, ok, any_mesh = 0, True, False
        for mesh in ln.findall("visual/geometry/mesh"):
            any_mesh = True
            fn = mesh.get("filename") or ""
            if fn.startswith("package://"):
                local = resolve_package_uri(fn, pkg_dir)
            elif fn.startswith("file://"):
                from urllib.request import url2pathname
                local = url2pathname(urllib.parse.urlsplit(fn).path)
            else:
                local = os.path.join(urdf_dir, fn) if fn else None
            if not local or not os.path.isfile(local):
                ok = False
                continue
            total += os.path.getsize(local)
        if not any_mesh:
            continue
        if ok:
            sizes[name] = total
        else:
            missing.append(name)
    return sizes, missing


# Why a joint came out the way it did, and whether the user should check it.
# The classifier's reason is emitted as a `<!-- sw2robot-note: ... -->` comment
# inside each <joint> (exporter/urdf_writer) and as a trailing comment on the
# `type:` line of joints.yaml (exporter/jointcfg.write_template).  The URDF is
# the live copy -- every build rewrites it -- while the yaml template is only
# written when the build has no --config, so its notes freeze once a package is
# configured.  Changing either format silently empties the parser below, so the
# two must move together.  A YAML round-trip is not an option: every reader
# here is yaml.safe_load, which drops comments, and ruamel is not a dependency.
_JOINT_NOTE_RE = re.compile(
    r"(?m)^\s*child:\s*(\S+)\s*$\n"
    r"\s*type:\s*(\S+)[^\n#]*#\s*(.*)$")


# Reasons worth a second pair of eyes, worst first: (substring, why).
# Everything else the classifier can say -- a clean 1-DOF rotation, an
# author-drawn reference axis, a type the config set deliberately -- is a
# statement, not a guess, and is deliberately NOT flagged.
_JOINT_ATTENTION = (
    ("under-constrained",
     "the mates leave motion the classifier could not name; welded shut"),
    ("fastener welded fixed",
     "welded because the part NAME looks like hardware"),
    ("some mates unmodelled",
     "a mate type the classifier cannot model was ignored"),
    ("mirror", "copied from a mirrored twin"),
)


def _classify_note(note):
    note = (note or "").strip()
    if not note:
        return None
    why = next((msg for key, msg in _JOINT_ATTENTION if key in note), None)
    return {"note": note, "attention": why}


def _joint_notes_from_urdf(pkg_dir, urdf_rel):
    """``{child link -> {"note", "attention"}}`` from the built URDF."""
    if not pkg_dir or not urdf_rel:
        return {}
    path = os.path.join(pkg_dir, urdf_rel)
    if not os.path.exists(path):
        return {}
    import xml.etree.ElementTree as ET
    out = {}
    try:
        parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
        root = ET.parse(path, parser=parser).getroot()
    except (OSError, ET.ParseError, ValueError):
        return {}
    for j in root.findall("joint"):
        child = j.find("child")
        if child is None or not child.get("link"):
            continue
        for node in j:
            if not callable(node.tag):          # comments have a callable tag
                continue
            text = (node.text or "").strip()
            if text.startswith("sw2robot-note:"):
                rec = _classify_note(text.split(":", 1)[1])
                if rec:
                    out[child.get("link")] = rec
    return out


def _joint_drives_from_urdf(pkg_dir, urdf_rel):
    """``{child link -> {"drive", "why"}}``: how likely a motor turns each
    movable joint, from the ``<!-- sw2robot-drive: class; reason -->``
    comment the build writes (exporter.model.review_joint_drives).  Empty for
    a URDF built before it existed."""
    if not pkg_dir or not urdf_rel:
        return {}
    path = os.path.join(pkg_dir, urdf_rel)
    if not os.path.exists(path):
        return {}
    import xml.etree.ElementTree as ET
    try:
        parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
        root = ET.parse(path, parser=parser).getroot()
    except (OSError, ET.ParseError, ValueError):
        return {}
    out = {}
    for j in root.findall("joint"):
        child = j.find("child")
        if child is None or not child.get("link"):
            continue
        for node in j:
            text = (node.text or "").strip() if callable(node.tag) else ""
            if text.startswith("sw2robot-drive:"):
                drive, _, why = text.split(":", 1)[1].partition(";")
                out[child.get("link")] = {"drive": drive.strip(),
                                          "why": why.strip()}
    return out


def _joint_reviewed_ids(yml_txt):
    """The joint ids ``joint_reviewed:`` lists.

    An entry is a joint id; an older editor wrote the child component,
    which still resolves to the one row with that child.

    Parameters
    ----------
    yml_txt : str

    Returns
    -------
    dict
        ``{joint id: [entries naming it]}``.
    """
    from sw2robot.exporter import jointcfg as _jointcfg

    try:
        cfg = _jointcfg.loads(yml_txt) or {}
    except (OSError, ValueError, TypeError):
        return {}
    entries = cfg.get("joint_reviewed")
    if not isinstance(entries, list):
        return {}
    index = package_names(yml_txt).joint_index
    out = {}
    for e in entries:
        key = index.resolve(str(e), by_child=True)[0] or str(e)
        out.setdefault(key, []).append(e)
    return out


def _joint_notes(yml_txt):
    """The joints.yaml copy -- the fallback for packages built before the
    note was written into the URDF."""
    out = {}
    for child, _jtype, note in _JOINT_NOTE_RE.findall(yml_txt or ""):
        rec = _classify_note(note)
        if rec:
            out[child] = rec
    return out


def _read_mirror_limbs(pkg_dir, urdf_rel):
    """The joints.yaml ``mirror_limbs:`` entries, or ``[]``.

    Only well-formed entries are returned: the client uses ``root`` to decide
    which link already generates a limb, and a malformed entry would make it
    offer to "undo" something it cannot find.
    """
    if not pkg_dir or not urdf_rel:
        return []
    name = os.path.splitext(os.path.basename(urdf_rel))[0]
    yml = os.path.join(pkg_dir, name + ".joints.yaml")
    if not os.path.exists(yml):
        return []
    try:
        specs = _package_joint_settings(yml, pkg_dir).get("mirror_limbs") or []
    except (OSError, ValueError, TypeError):
        return []
    return [s for s in specs if isinstance(s, dict) and s.get("root")]


def _link_mirror_sources(pkg_dir, urdf_rel):
    """``{link name -> the link it was mirrored from}`` from the built URDF.

    A link generated by ``mirror_limbs:`` exists only in the build -- there is no
    graph.json component behind it -- so every per-link lookup in this file
    (material, SolidWorks name, default-mass flag) comes back empty for it and it
    renders as a broken extraction.  The URDF's own provenance comment is where
    that fact survives; see urdf_writer._provenance_comment.  Empty on any parse
    failure.
    """
    if not pkg_dir or not urdf_rel:
        return {}
    path = os.path.join(pkg_dir, urdf_rel)
    if not os.path.exists(path):
        return {}
    import xml.etree.ElementTree as ET
    try:
        parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
        root = ET.parse(path, parser=parser).getroot()
    except (OSError, ET.ParseError, ValueError):
        return {}
    return link_mirror_sources(root)


def _urdf_child_joint_types(pkg_dir, urdf_rel):
    """``{child link name -> parent joint type}`` from the built URDF, so the
    mass editor can offer mass-only only on a fixed child without needing the
    client's live robot.  Empty on any parse failure."""
    if not pkg_dir or not urdf_rel:
        return {}
    path = os.path.join(pkg_dir, urdf_rel)
    if not os.path.exists(path):
        return {}
    import xml.etree.ElementTree as ET
    out = {}
    try:
        root = ET.parse(path).getroot()
    except (OSError, ET.ParseError, ValueError):
        return {}
    for j in root.findall("joint"):
        child = j.find("child")
        if child is not None and child.get("link"):
            out[child.get("link")] = j.get("type")
    return out


def _cad_inertial_link_keys(pkg_dir, urdf_rel, txt):
    """Resolve emitted CAD links, including expanded and generated links."""
    meta = _root_frame_metadata(pkg_dir, urdf_rel)
    cfg = _read_cfg(txt, pkg_dir)
    inverse = _link_names_inverse(txt, pkg_dir)
    keys = meta.get("component_links")
    if isinstance(keys, dict):
        # In-place URDF renames update joints.yaml without rebuilding this map.
        # Explicit display names supersede the recorded names. Keep the recorded
        # identities for expanded and generated links and for default names.
        renamed = (cfg.get("link_names") or {}).values()
        inverse = inverse | keys | {name: inverse[name] for name in renamed if name in inverse}
    if base := meta.get("base_component"):
        from sw2robot.exporter.model import safe_name

        inverse[safe_name(cfg.get("root_link_name", "base_link") or base)] = base
    return inverse


def _root_cad_frame_payload(graph, cfg):
    from sw2robot.exporter.model import cad_frame_groups

    return {**{key: cfg.get(key) for key in _ROOT_CAD_FRAME_KEYS},
            "groups": cad_frame_groups(graph)}


def _frame_links_payload(graph, cfg):
    from sw2robot.exporter.model import _SCOPED_FRAME_REF, build_model
    from sw2robot.exporter.urdf_writer import emitted_link_names

    current = build_model(graph, config=cfg)
    defaults = current
    if "coordinate_system_links" in cfg:
        defaults = build_model(graph, config={
            key: value for key, value in cfg.items() if key != "coordinate_system_links"
        })
    complete = build_model(graph, config={**cfg, "coordinate_system_links": "all"})
    overrides = cfg.get("link_names")
    emitted = emitted_link_names(complete, overrides)
    current_emitted = emitted_link_names(current, overrides)
    frames = [p for p in complete.ports if p.cad_frame]
    available = {p.cad_frame[1] for p in frames}
    active = {p.cad_frame[1] for p in current.ports if p.cad_frame}
    references = {row.get("link") for row in cfg.get("gazebo_sensors") or []}
    required = {p.cad_frame[1] for p in current.ports
                if p.cad_frame and current_emitted[p.name] in references}
    required.update(p.cad_frame[1] for p in frames if emitted[p.name] in references)
    datums = [c.cad_frame for c in complete.components if c.cad_frame]
    if current.authored_root_frame_name:
        datums.append(current.authored_root_frame_name)
    if isinstance(cfg.get("world_link"), str):
        datums.append(cfg["world_link"])
    for datum in datums:
        ref = _SCOPED_FRAME_REF.match(datum.strip())
        required.add(ref.group(1) if ref else datum.strip())
    return {
        "names": sorted(active),
        "default_names": sorted({p.cad_frame[1] for p in defaults.ports if p.cad_frame}),
        "required": sorted(required & available),
        "frames": [
            {"name": p.cad_frame[1], "instance": p.cad_frame[0],
             "parent": emitted[p.parent_link], "xyz": p.xyz, "rpy": p.rpy}
            for p in sorted(frames, key=lambda p: p.cad_frame)
        ],
    }


def _parse_urdf(pkg_dir, urdf_rel):
    """Parse the served URDF via the editor's one canonical parser
    (``parse_urdf_content``) -- the same code path ``core.load_module`` uses --
    so link/joint listing and root-link detection don't drift between the
    server and the rest of the editor.  Returns the parsed dict or None."""
    from skrobot.urdf.ros_config import parse_urdf_content
    try:
        with open(os.path.join(pkg_dir, urdf_rel), encoding="utf-8") as f:
            return parse_urdf_content(f.read())
    except (OSError, ValueError, SyntaxError, LookupError, TypeError):
        return None


def _renamed_urdf_metadata(path, old, new):
    """Return updated build metadata if the old link occurs in it."""
    try:
        metadata = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    axis = metadata.get("root_axis") if isinstance(metadata, dict) else metadata
    names = metadata.get("occurrence_links") if isinstance(metadata, dict) else None
    changed = False
    if isinstance(axis, list) and len(axis) == 2 and axis[1] == old:
        axis[1] = new
        changed = True
    if isinstance(names, dict):
        for occurrence, name in names.items():
            if name == old:
                names[occurrence] = new
                changed = True
    return (json.dumps(metadata) + "\n").encode("utf-8") if changed else None


def _rename_in_urdf(pkg_dir, urdf_rel, kind, old, new):
    """Apply a cosmetic link/joint rename DIRECTLY in the served URDF -- rewrite
    just the name and its references, no full rebuild.

    A rename is purely a display change: the kinematics, meshes and inertias are
    untouched, so re-running the whole build (which recomputes every link's
    convex-hull inertia) just to change a string is slow.  joints.yaml already
    carries the rename overlay, so a later full build reproduces the same names;
    this only makes the IMMEDIATE update instant.  Targets the exact ``name="..."``
    / ``link="..."`` attributes (quote-delimited) so it never hits a substring."""
    import re

    from sw2robot.exporter.export import update_actuator_diagnostics
    from sw2robot.exporter.ros_export import _atomic_write
    from sw2robot.exporter.urdf_writer import (
        cad_axes_path,
        read_cad_markers,
        root_axis_path,
    )

    path = Path(pkg_dir) / urdf_rel
    original = path.read_bytes()
    txt = original.decode("utf-8").replace("\r\n", "\n").replace("\r", "\n")
    o = re.escape(old)
    if kind == "link":
        pats = [rf'(<link\s+name="){o}(")',
                rf'(<(?:parent|child)\s+link="){o}(")']
    else:
        pats = [rf'(<joint\s+name="){o}(")',
                rf'(<mimic\s+joint="){o}(")']
    n = 0
    for pat in pats:
        txt, k = re.subn(pat, lambda m: m.group(1) + new + m.group(2), txt)
        n += k
    if n:
        metadata_path = root_axis_path(path)
        metadata = _renamed_urdf_metadata(metadata_path, old, new) if kind == "link" else None
        markers = read_cad_markers(path)
        labels = markers.get("frames" if kind == "link" else "joint_axes")
        changed = isinstance(labels, dict) and old in labels
        if changed:
            labels[new] = labels.pop(old)
        if kind == "link" and isinstance(markers.get("axes"), list):
            for axis in markers["axes"]:
                if isinstance(axis, list) and len(axis) == 4 and axis[0] == old:
                    axis[0] = new
                    changed = True
        updates = {}
        if metadata is not None:
            updates[metadata_path] = metadata
        if changed:
            updates[cad_axes_path(path)] = (json.dumps(markers) + "\n").encode("utf-8")
        backups = {sidecar: sidecar.read_bytes() for sidecar in updates}
        _atomic_write(path, txt.encode("utf-8"))
        written = []
        try:
            for sidecar, data in updates.items():
                _atomic_write(sidecar, data)
                written.append(sidecar)
            if kind == "joint":
                update_actuator_diagnostics(path, old, new_name=new)
        except OSError:
            _atomic_write(path, original)
            for sidecar in written:
                _atomic_write(sidecar, backups[sidecar])
            raise
    return n


def _urdf_names(pkg_dir, urdf_rel, tag):
    """Current ``<link>``/``<joint>`` names in the served URDF (the source of
    truth for what's on screen), for the rename collision check + root detect."""
    parsed = _parse_urdf(pkg_dir, urdf_rel)
    if parsed is None:
        return []
    return [e["name"] for e in parsed["links" if tag == "link" else "joints"]]


def _urdf_root_link(pkg_dir, urdf_rel):
    """The root link name (the link that is never a joint's child)."""
    parsed = _parse_urdf(pkg_dir, urdf_rel)
    return parsed["root_link"] if parsed else None


def _list_packages(root):
    out = []
    if not os.path.isdir(root):
        return out
    for name in sorted(os.listdir(root), key=str.lower):
        d = os.path.join(root, name)
        try:
            pkg, _rel = _resolve_package(d)
            out.append({"name": name, "path": pkg})
        except (ValueError, OSError):
            continue
    return out


def _default_mass_names(pkg_dir, urdf_rel, keys):
    """``keys`` (as :func:`_default_mass_links` returns them) under the names
    the built URDF gives their links, sorted: a renamed link is listed as the
    row the user sees, not by its key.  A key with no URDF name stays itself."""
    index = served_link_index(pkg_dir, served_urdf_path(pkg_dir, urdf_rel)) \
        if keys else None
    names = ({key: name for name, key in index.outputs().items()}
             if index is not None else {})
    return sorted(names.get(k, k) for k in keys)
