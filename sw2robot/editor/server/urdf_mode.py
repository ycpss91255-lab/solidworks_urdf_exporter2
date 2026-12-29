"""Edits of a plain URDF, kept as an overlay (no CAD behind it)."""
import logging
from sw2robot._cached_file import replace_text
from .commit import _joint_frames_reply, _joints_of
from .joint_edits import decide_axis, decide_limits, decide_mimic, decide_physics, decide_types, type_reply
from .link_edits import decide_color, decide_inertial, decide_rename, decide_reset_names, rename_reply, reset_names_reply
from .package import PackageFileError, _load_graph, _load_joint_cfg
import contextlib
import json
import os
import posixpath
import re
import tempfile
import urllib.parse

from sw2robot._text_io import open_lf
from sw2robot.exporter.package_paths import cad_mode as _cad_mode

from .jobs import _invalidate_preview_parts
from .joint_values import _PHYS_KEYS
from .package import _urdf_link_masses, _urdf_link_mesh_bytes
from .yamldoc import _package_joint_settings

# --- URDF-input editing mode -------------------------------------------------
# A package WITHOUT a graph.json is a plain URDF the user opened directly: there
# is no CAD graph to rebuild from, so edits cannot go through joints.yaml +
# build().  Instead we hold the core overlay (RobotCompilerState: per-joint and
# per-link edits) in memory and route every edit through the SAME core setters
# the headless CLI uses.  The URDF URL is served as build_urdf(state), so the
# on-disk .urdf stays the pristine base: the declarative overlay re-applies
# cleanly on every request and survives a restart via the .sw2robot.json sidecar.
# ``rev`` bumps on every edit so on-disk readers (collision / auto-limits) can
# cache against a stable (path, mtime) -- the live URDF is only rewritten when
# ``rev`` actually changed (see _um_live_urdf).
# undo/redo in URDF mode snapshot the overlay (edits + link_edits) as JSON, since
# there is no joints.yaml to snapshot (the CAD path's history mechanism).


logger = logging.getLogger(__name__)


def _status_error(out, err):
    """Record on the status ``out`` (and in the server log) a package file
    that could not be read, so it never reads as "not configured"."""
    logger.warning(f"[sw2robot.web] {err}")
    out["error"] = "; ".join(filter(None, (out.get("error"), str(err))))


_NOT_SERVED = ("servo_id", "direction", "angle_offset", "servo_model",
               "mass_only")


def _um_meaning(state):
    """What the overlay makes of the robot -- two results are equal exactly
    when the robot the editor serves (and exports) is the same.

    The one place that decides whether an edit changed anything.  It looks
    at the served URDF, not at the overlay, so a value set to what the base
    URDF already has, or an entry with nothing set, counts as no edit, while
    a value that does change the served joint or link counts.  Numbers are
    compared at the precision the URDF writer keeps (8 significant digits)
    and a visual's colour by its ``#RRGGBB``, as that is what the colour
    edit can set; the material's name is only a label.  Overlay fields the
    URDF does not carry are added as they are: :data:`_NOT_SERVED`, and the
    colour of a link without a ``<visual>`` (the editor still shows it)."""
    import xml.etree.ElementTree as ET
    root = ET.fromstring(_um_served_urdf(state))
    materials = {m.get("name"): m for m in root.findall("material")}
    unpainted = {le.get("name") for le in root.findall("link")
                 if le.find("visual") is None}
    off_urdf = {kind: {k: d for k, v in edits.items()
                       if (d := v.model_dump(include=set(fields),
                                             exclude_defaults=True))}
                for kind, edits, fields in (
                    ("edits", state.edits, _NOT_SERVED),
                    ("link_edits", state.link_edits, _NOT_SERVED))}
    off_urdf["colors"] = {k: v.color for k, v in state.link_edits.items()
                          if v.color
                          and state.effective_link_name(k) in unpainted}
    return _canonical_xml(root, materials), off_urdf


def _um_drop_no_edits(state, meant):
    """Leave out of the overlay what changes nothing: of an entry whose
    joint or link is served as the base URDF has it, only what the URDF
    does not show is kept (the part of :func:`_um_meaning` outside the
    URDF), and an entry left with nothing is dropped.  ``meant`` is
    :func:`_um_meaning` of ``state`` and stays what it is: when the
    smaller overlay would change it, the overlay is left as it was.

    So the sidecar holds only the edits that act, whichever way they were
    reached (a type set and set back, a colour set and reset)."""
    from ..state import JointEdit, LinkEdit
    if "base" not in _um:
        _um["base"] = _um_meaning(state.model_copy(
            update={"edits": {}, "link_edits": {}}))
    served, base = _named(meant[0]), _named(_um["base"][0])
    off = meant[1]

    def as_base(tag, served_name, base_name):
        el = base.get((tag, _canonical_value(base_name)))
        return (el is not None
                and served.get((tag, _canonical_value(served_name))) == el)

    def smaller(edits, tag, name_of, kind, off_fields):
        out = {}
        for k, v in edits.items():
            if as_base(tag, name_of(k), k):
                v = kind(**off_fields(k))
            if not v.is_empty():
                out[k] = v
        return out

    edits = smaller(state.edits, "joint", state.effective_name, JointEdit,
                    lambda k: off["edits"].get(k, {}))
    link_edits = smaller(
        state.link_edits, "link", state.effective_link_name, LinkEdit,
        lambda k: {**off["link_edits"].get(k, {}),
                   **({"color": off["colors"][k]} if k in off["colors"]
                      else {})})
    if edits == state.edits and link_edits == state.link_edits:
        return
    kept = state.edits, state.link_edits
    state.edits, state.link_edits = edits, link_edits
    if _um_meaning(state) != meant:
        state.edits, state.link_edits = kept


def _named(canonical):
    """``{(tag, name): element}`` of the children of a canonical
    :func:`_canonical_xml` element."""
    return {(c[0], dict(c[1]).get("name")): c for c in canonical[2]}


def _canonical_xml(el, materials):
    """``el`` as nested tuples that compare by meaning: numbers as floats
    at 8 significant digits, children in tag order, comments dropped, and a
    visual's ``<material>`` as its colour and texture (see
    :func:`_um_meaning`)."""
    kids = sorted((c for c in el if isinstance(c.tag, str)),
                  key=lambda c: c.tag)
    out = []
    for c in kids:
        if el.tag == "visual" and c.tag == "material":
            out.append(("material", _visual_colour(c, materials)))
        else:
            out.append(_canonical_xml(c, materials))
    attrs = tuple(sorted((k, _canonical_value(v))
                         for k, v in el.attrib.items()))
    return el.tag, attrs, tuple(out)


def _canonical_value(text):
    try:
        return tuple(float(f"{float(x):.8g}") for x in text.split())
    except ValueError:
        return text


def _visual_colour(material, materials):
    """``(#rrggbb, alpha, texture)`` of a visual's ``<material>``, read from
    the robot-level material of that name when it has no colour of its own."""
    named = materials.get(material.get("name"))
    color = material.find("color")
    texture = material.find("texture")
    if color is None and named is not None:
        color = named.find("color")
    if texture is None and named is not None:
        texture = named.find("texture")
    rgba = None
    if color is not None:
        try:
            v = [float(x) for x in color.get("rgba", "").split()]
        except ValueError:
            v = []
        if len(v) == 4:
            rgba = ("#" + "".join(f"{round(x * 255):02x}" for x in v[:3]),
                    float(f"{v[3]:.8g}"))
    return rgba, None if texture is None else texture.get("filename")


def _um_put_back(snap):
    """Replace the live overlay with a snapshot's edits/link_edits, in
    memory only."""
    from ..state import JointEdit, LinkEdit
    data = json.loads(snap)
    st = _um["state"]
    st.edits = {k: JointEdit(**v) for k, v in (data.get("edits") or {}).items()}
    st.link_edits = {k: LinkEdit(**v)
                     for k, v in (data.get("link_edits") or {}).items()}
    return st


def _um_export_urdf(state):
    """The URDF text an export or a collision preview of the overlay packages:
    the overlay applied, names kept as the user's file has them, mass-only
    links folded.  Rendered in memory; the opened file is never written."""
    from .. import core
    return core.build_urdf(state, sanitize=False)


def _um_served_urdf(state):
    """The URDF text the editor is served: the overlay applied, names kept
    as the user's file has them, mass-only links not folded."""
    from .. import core
    return core.build_urdf(state, sanitize=False, fold_mass_only=False)


def _um_served_joints(state):
    """``{joint name: <joint>}`` of the URDF the editor is served."""
    import xml.etree.ElementTree as ET
    return _joints_of(ET.fromstring(_um_served_urdf(state)))[0]


def _um_served(state):
    """``(by_name, by_child)`` of the URDF the editor is served, what the
    decide functions of :mod:`.joint_edits` read."""
    import xml.etree.ElementTree as ET
    return _joints_of(ET.fromstring(_um_served_urdf(state)))


_um = {"state": None, "rev": 0, "live_rev": -1, "undo": [], "redo": []}


def _um_close():
    """Drop the in-memory overlay (state + undo/redo + caches) when switching or
    closing a package.  The hidden .live.urdf copy is intentionally NOT deleted:
    a background collision / auto-limit worker may still be reading it, and the
    file is hidden + gitignored and overwritten on the package's next use."""
    _um.update(state=None, rev=0, live_rev=-1, undo=[], redo=[])


# joints.yaml `sw2urdf_config:` values, and the two YAML spellings that arrive
# as booleans (a bare `off:` parses to False) -- kept in step with
# exporter.model.build_model, which does the same mapping.
SW2URDF_MODES = ("auto", "off", "require", "sw2urdf_compat")


_SW2URDF_BOOL = {"false": "off", "true": "auto"}


def _sw2urdf_status(pkg_dir, urdf_rel):
    """What the SW2URDF control needs: is the add-in's configuration embedded
    in this package, and which mode is selected.

    ``payload`` is True only when the CAD graph carries the add-in's own
    serialized configuration -- the sole thing ``sw2urdf_compat`` can copy the
    authored axis signs and mass properties from, and the reason the UI greys
    the control out for every other package rather than offering a mode whose
    rebuild would fail.  ``marker`` is set for an assembly that was configured
    with the add-in even when the payload could not be captured, so the UI can
    say "configured, but re-extract to migrate it" instead of staying silent.
    """
    out = {"payload": False, "marker": None, "mode": "auto"}
    if not pkg_dir or not urdf_rel:
        return out
    gj = os.path.join(pkg_dir, "graph.json")
    if os.path.exists(gj):
        from sw2robot.exporter.state import GraphState
        try:
            gs = GraphState.load(gj)
        except (OSError, ValueError, TypeError):
            gs = None
        if gs is not None:
            out["marker"] = str(
                getattr(gs, "sw2urdf_marker", "") or "").strip() or None
            out["payload"] = bool(str(
                getattr(gs, "sw2urdf_config_xml", "") or "").strip())
    name = os.path.splitext(os.path.basename(urdf_rel))[0]
    yml = os.path.join(pkg_dir, name + ".joints.yaml")
    if os.path.exists(yml):
        try:
            cfg = _package_joint_settings(yml, pkg_dir)
        except (OSError, ValueError, TypeError):
            cfg = {}
        raw = cfg.get("sw2urdf_config") if isinstance(cfg, dict) else None
        if raw is not None:
            mode = str(raw).strip().lower()
            mode = _SW2URDF_BOOL.get(mode, mode)
            if mode in SW2URDF_MODES:
                out["mode"] = mode
    return out


def _um_load(pkg_dir, urdf_rel):
    """(Re)build the URDF-mode overlay state for the freshly-opened package and
    merge any saved sidecar edits.  Returns the state."""
    from .. import core
    state = core.load_module(os.path.join(pkg_dir, urdf_rel), package_dir=pkg_dir)
    core.load_edits(state)            # restore a prior session's edits, if any
    _um["state"] = state
    _um["rev"], _um["live_rev"] = 0, -1
    _um["undo"], _um["redo"] = [], []
    return state


def _um_overlay_json(state):
    """A compact snapshot of just the editable overlay (for undo/redo)."""
    return state.model_dump_json(include={"edits", "link_edits"})


def _um_restore(snap):
    """Replace the live overlay with a snapshot's edits/link_edits."""
    from ..state import JointEdit, LinkEdit
    data = json.loads(snap)
    st = _um["state"]
    st.edits = {k: JointEdit(**v) for k, v in (data.get("edits") or {}).items()}
    st.link_edits = {k: LinkEdit(**v)
                     for k, v in (data.get("link_edits") or {}).items()}
    _um_save(st)


def _um_save(state):
    from .. import core
    _um["rev"] += 1                   # invalidate the live URDF / disk caches
    try:
        core.save_state(state)
    except OSError:
        pass                          # persistence is best-effort


def _um_live_urdf(pkg_dir, urdf_rel):
    """``(abs_path, rel)`` of a hidden, overlay-applied copy of the URDF kept in
    sync with the in-memory edits -- for on-disk readers that take a URDF path
    (the self-collision build, the auto-limit subprocess).  In CAD mode (or with
    no overlay) returns the package URDF itself.  Regenerated only when edits
    changed, so a caller's ``(path, mtime)`` cache key stays stable across polls;
    sits next to the base so the relative ``../meshes`` references still resolve."""
    if _cad_mode(pkg_dir) or _um["state"] is None:
        return os.path.join(pkg_dir, *urdf_rel.split("/")), urdf_rel
    from .. import core
    d, base = posixpath.dirname(urdf_rel), posixpath.basename(urdf_rel)
    stem = base[:-len(".urdf")] if base.lower().endswith(".urdf") else base
    live_rel = posixpath.join(d, f".{stem}.live.urdf") if d else f".{stem}.live.urdf"
    live_path = os.path.join(pkg_dir, *live_rel.split("/"))
    if _um["live_rev"] != _um["rev"] or not os.path.exists(live_path):
        # atomic replace: an async reader (collision / auto-limits) holding this
        # path must never see a truncated file mid-rewrite.  The temp also starts
        # with '.' so a concurrent _resolve_package never picks it as the URDF.
        data = core.build_urdf(_um["state"], sanitize=False,
                               fold_mass_only=False)
        fd, tmp = tempfile.mkstemp(dir=os.path.dirname(live_path) or ".",
                                   prefix=".live", suffix=".urdf")
        try:
            with open_lf(fd) as f:
                f.write(data)
            os.replace(tmp, live_path)
            _um["live_rev"] = _um["rev"]
        except OSError:
            try:
                os.unlink(tmp)
            except OSError:
                pass
            # tolerate a transient failure (e.g. a Windows lock from a reader)
            # ONLY when a previous valid live copy remains -- it is at worst one
            # revision stale and refreshes on the next call; with no copy at all
            # there is nothing usable to hand out, so signal the failure
            if not os.path.exists(live_path):
                raise
    return live_path, live_rel


@contextlib.contextmanager
def _um_materialized(pkg_dir, urdf_rel):
    """Temporarily write the overlay-applied URDF to disk so on-disk readers (the
    ROS exporter) see URDF-mode edits, then restore the pristine base.  The
    served URDF is normally computed on the fly (disk stays pristine); export is
    the one path that reads the file directly.  A no-op in CAD mode."""
    if _cad_mode(pkg_dir) or _um["state"] is None:
        yield
        return
    from .. import core
    served = os.path.join(pkg_dir, urdf_rel)
    # build the edited URDF BEFORE truncating `served` -- build_urdf reads the
    # pristine base from that same path, so opening it "w" first would empty it
    edited = core.build_urdf(_um["state"], sanitize=False)
    try:
        with open(served, encoding="utf-8") as f:
            pristine = f.read()
    except OSError:
        pristine = None
    try:
        with open_lf(served) as f:
            f.write(edited)
        yield
    finally:
        if pristine is not None:
            with open_lf(served) as f:
                f.write(pristine)


def _um_joint_by_child(state, child):
    """Map a child-link name (what the limits/types/mimic UI sends) to its joint
    name (what the overlay is keyed by); None if no joint has that child."""
    return next((j["name"] for j in state.joints if j["child_link"] == child), None)


def _rewrite_package_urls(urdf_text, urdf_rel, pkg_dir):
    """Rewrite mesh ``package://<pkg>/<rest>`` URIs so the viewer can fetch them
    from the package root (served at ``/pkg/``).  urdf-loaders resolves a mesh
    path RELATIVE to the URDF's own URL, so emit ``<../ per dir>rest`` -- e.g. a
    URDF served at ``/pkg/urdf/x.urdf`` gets ``../<rest>`` so the browser
    normalizes ``/pkg/urdf/../<rest>`` -> ``/pkg/<rest>`` (the package root).
    Layout-independent (depth derived from ``urdf_rel``).  Applied ONLY to the
    URDF served to the viewer; the on-disk file (and the ROS export) keep their
    original ``package://`` references.

    Existing files in the opened package keep the historical relative ``/pkg/``
    route.  A ref not found there falls back to a sourced ROS package and uses
    ``/ros-pkg/<name>/``.  Unresolved refs stay untouched."""
    from ..package_uri import resolve_package_uri, split_package_uri

    depth = len([s for s in posixpath.dirname(urdf_rel).split("/") if s])
    prefix = "../" * depth
    root = os.path.normpath(pkg_dir)

    def repl(m):
        quote, uri = m.group(1), m.group(2)
        parts = split_package_uri(uri)
        if parts is None:
            return m.group(0)
        package, rest = parts
        local = os.path.normpath(os.path.join(root, *rest.split("/")))
        try:
            inside = os.path.commonpath([root, local]) == root
        except ValueError:
            inside = False
        if inside and os.path.isfile(local):     # a mesh ref -> file, not a dir
            return f"filename={quote}{prefix}{rest}{quote}"
        if resolve_package_uri(uri, pkg_dir):
            package = urllib.parse.quote(package, safe="")
            rest = urllib.parse.quote(rest, safe="/")
            return f"filename={quote}/ros-pkg/{package}/{rest}{quote}"
        return m.group(0)                  # not in this package -- leave as-is
    return re.sub(r"filename=([\"'])(package://[^\"']+)\1", repl, urdf_text)


def _um_colors(state):
    """``{link -> '#RRGGBB'}`` from the overlay -- the ROS exporter uses this to
    repaint converted meshes (URDF mode has no joints.yaml ``colors:`` block)."""
    return {ln: le.color for ln, le in state.link_edits.items() if le.color}


def _um_components(state, pkg_dir=None, urdf_rel=None):
    """The /api/components payload for URDF mode: links straight from the parsed
    URDF, colours from the overlay (no CAD material/density concept here).

    Masses come from the overlay-applied *live* URDF (not the pristine file on
    disk), so an inertial edit made here shows up in the same request that
    stores it -- and the total the editor sums is the mass the export carries.
    """
    # the live copy is regenerated only when the overlay changed, so this is a
    # cheap read on the common no-edit refresh
    urdf_masses = {}
    mesh_bytes, mesh_missing = {}, []
    if pkg_dir and urdf_rel:
        try:
            _, live_rel = _um_live_urdf(pkg_dir, urdf_rel)
            urdf_masses = _urdf_link_masses(pkg_dir, live_rel)
            mesh_bytes, mesh_missing = _urdf_link_mesh_bytes(pkg_dir, live_rel)
        except OSError:
            pass          # no usable live copy -> report no masses, not stale ones
    links, colors, mass_only = {}, {}, []
    for ln in state.links:
        name = ln["name"]
        le = state.link_edits.get(name)
        col = le.color if le else None
        links[name] = {"material": None, "density": None, "name": name,
                       "override": None, "color": col,
                       "current_mass": urdf_masses.get(name)}
        if col:
            colors[name] = col
        if le and le.mass_only:
            mass_only.append(name)
    return {"links": links, "excluded": [], "colors": colors,
            "mass_only": mass_only, "urdf_masses": urdf_masses,
            "urdf_mesh_bytes": mesh_bytes, "urdf_mesh_missing": mesh_missing,
            "default_mass_links": []}


def _um_set_limits(state, limits):
    from .. import core
    applied, missed = [], []
    for lm in limits:
        child = lm.get("child")
        j = _um_joint_by_child(state, child)
        if not j:
            missed.append(child)
            continue
        if lm.get("continuous"):
            core.set_joint_type(state, j, "continuous")
        else:
            core.set_limits(state, j, float(lm.get("lower", 0.0)),
                            float(lm.get("upper", 0.0)))
        applied.append(child)
    _um_save(state)
    return {"applied": applied, "missed": missed}


def _um_set_physics(state, items):
    """URDF-mode: apply effort/velocity + dynamics/safety/calibration to the
    overlay (each null clears its field), mirroring _um_set_limits."""
    from .. import core
    applied, missed = [], []
    # every item first: a refused one must not leave the others half-set
    for it in items:
        j = _um_joint_by_child(state, it.get("child"))
        if j:
            core.check_joint_physics(
                state, j, **{k: it.get(k) for k in _PHYS_KEYS})
    for it in items:
        child = it.get("child")
        j = _um_joint_by_child(state, child)
        if not j:
            missed.append(child)
            continue
        e = state.edit_for(j)
        v = it.get("effort")
        e.effort = None if v is None else float(v)
        v = it.get("velocity")
        e.velocity = None if v is None else float(v)
        core.set_joint_physics(state, j, **{k: it.get(k) for k in _PHYS_KEYS})
        applied.append(child)
    _um_save(state)
    return {"applied": applied, "missed": missed}


def _um_set_types(state, changes):
    from .. import core
    applied, missed = [], []
    for ch in changes:
        child, t = ch.get("child"), ch.get("type")
        j = _um_joint_by_child(state, child)
        # "mass_only" is a front-end-only joint type -> fixed joint + the child
        # link flagged mass-only; any real type clears the flag.
        if not j or t not in (*core.JOINT_TYPES, "mass_only"):
            missed.append(ch)
            continue
        core.set_joint_type(state, j, "fixed" if t == "mass_only" else t)
        core.set_mass_only(state, child, t == "mass_only")
        applied.append(child)
    _um_save(state)
    if applied:
        _invalidate_preview_parts()
    return {"applied": applied, "missed": missed}


def _um_set_mimic(state, changes):
    from .. import core
    applied, missed = [], []
    for ch in changes:
        child = ch.get("child")
        j = _um_joint_by_child(state, child)
        if not j:
            missed.append(child)
            continue
        jd = next((x for x in state.joints if x["name"] == j), None)
        if not ch.get("clear") and (jd is None or state.effective_type(jd)
                                    not in ("revolute", "continuous", "prismatic")):
            missed.append(child)           # a fixed joint can't follow a mimic
            continue
        try:
            if ch.get("clear"):
                core.clear_mimic(state, j)
            else:
                # the UI sends the master's CURRENT (effective) name; the overlay
                # is keyed by original names, so map it back before validating
                master = ch.get("master")
                master = next((m["name"] for m in state.joints
                               if state.effective_name(m["name"]) == master),
                              master)
                core.set_mimic(state, j, master,
                               float(ch.get("multiplier", 1.0)),
                               float(ch.get("offset", 0.0)))
        except ValueError:
            missed.append(child)
            continue
        applied.append(child)
    _um_save(state)
    return {"applied": applied, "missed": missed}


def _um_set_axis(state, joints):
    from .. import core
    applied, missed = [], []
    # the UI posts CURRENT (effective) joint names; the overlay is keyed by
    # original names, so map each back before flipping (as mimic/rename do)
    by_effective = {state.effective_name(j["name"]): j["name"] for j in state.joints
                    if state.effective_type(j) != "floating"}
    for jn in joints:
        orig = by_effective.get(jn)
        if orig is None:
            missed.append(jn)
            continue
        core.reverse_direction(state, orig)  # flip axis + remap limits (self-inverse)
        applied.append(jn)
    _um_save(state)
    return {"applied": applied, "missed": missed}


def _um_set_color(state, link, color):
    from .. import core
    core.set_color(state, link, color)      # raises ValueError on a bad hex
    _um_save(state)
    le = state.link_edits.get(link)
    return {"link": link, "color": le.color if le else None}


def _um_set_inertial(state, body):
    from .. import core
    link = body.get("link")
    if not link:
        raise ValueError("link required")
    core.set_inertial(state, link, mass=body.get("mass"),
                      com=body.get("com"), inertia=body.get("inertia"))
    _um_save(state)
    le = state.link_edits.get(link)
    return {"link": link,
            "mass": le.mass if le else None,
            "com": le.com if le else None,
            "inertia": le.inertia if le else None}


def _um_reset_names(state):
    n = 0
    for e in state.edits.values():
        if e.rename:
            e.rename = None
            n += 1
    _um_save(state)
    return {"ok": True, "reset": n}


def _um_rename(state, kind, old, new):
    from .. import core
    if kind == "link":
        raise ValueError("link rename is not yet supported in URDF-input mode")
    # joints are keyed by ORIGINAL name; the UI sends the CURRENT (effective)
    # name, so map back through the rename overlay
    orig = next((j["name"] for j in state.joints
                 if state.effective_name(j["name"]) == old), None)
    if orig is None:
        raise ValueError(f"no such joint: {old}")
    if not new:                              # empty -> reset to the original name
        if orig in state.edits:
            state.edits[orig].rename = None
    else:
        core.rename_joint(state, orig, new)
    _um_save(state)
    return {"kind": kind, "old": old, "new": new}
