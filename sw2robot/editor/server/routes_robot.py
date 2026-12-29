"""Requests about the whole robot: base, root pose, names, ports, variants, undo and history."""
from sw2robot.editor.core import name_is_valid
from sw2robot.exporter.model import safe_name, unique_name
from sw2robot.exporter.modelparts.loops import MimicRingError
from sw2robot.exporter.namecfg import name_map, names_section, root_link_name
from sw2robot.exporter.names import port_entry_names
from sw2robot.exporter.sectioncfg import port_joint_name, port_names
from .commit import Robot, Want, edit_package, step_history, want_ports, want_root, want_root_frame
from .edit_front import SAME_AS_CAD, Answer, Edit, Save, refuse, run_edit, with_requests
from .joint_rows import _built_model, _model_root
from .link_edits import LINK_REQUESTS, decide_rename, decide_reset_names, invalid_name_message, rename_reply, rename_request, reset_names_reply
from .mirror import settings_naming
from .package import _load_graph, _urdf_view_tables
from .urdf_mode import _um_drop_no_edits, _um_meaning, _um_put_back, _um_save
import copy
import json
import os
import urllib.parse
from pathlib import Path

from sw2robot._text_io import open_lf
from sw2robot.exporter.jointcfg_text import (
    effective_joint_config as _effective_joint_config,
)
from sw2robot.exporter.jointcfg_text import set_top_level_block as _set_top_level_block
from sw2robot.exporter.jointcfg_text import yaml_config as _yaml_config
from sw2robot.exporter.names import package_names, rename_inverse
from sw2robot.exporter.package_paths import cad_mode as _cad_mode

from .commit import (
    BUILD_ERRORS,
    _commit_and_build,
    _commit_yaml,
    _hist,
    _rebuild,
    _rebuild_cad,
    _remember_snapshot,
    _restore_yaml,
    _rollback_on_failure,
)
from .export import _read_root_pose
from .jobs import _cad_config_lock, _invalidate_preview_parts, _job, _ros2_package_lock
from .joint_rows import (
    _canonical_tree_payload,
    _model_parts,
    _port_named,
    _rename_port,
    _repoint_mimic_masters,
    _reset_joint_rows,
    _rot_z_to,
    _row_by_child,
    _zdir_to_rpy,
)
from .mirror import (
    _ROOT_POSE_PLANE_ATOL,
    _keep_mirror_planes,
    _mirrored_limb_holding,
    _MirrorPlaneMoved,
    _reroot_rows,
)
from .package import (
    _VALID_NAME,
    _frame_links_payload,
    _link_names_inverse,
    _root_cad_frame_payload,
    _root_frame_metadata,
    _urdf_names,
    _urdf_root_link,
)
from .urdf_mode import (
    SW2URDF_MODES,
    _sw2urdf_status,
    _um,
    _um_overlay_json,
    _um_rename,
    _um_reset_names,
    _um_restore,
)
from .variant_edits import (
    _apply_variant_body,
    _drop_root_variant_settings,
    _move_link_frame_settings,
    _tidy_spec,
)
from .variants import (
    _VARIANT_PREVIEW_CACHE_LOCK,
    _VARIANT_PREVIEW_URDF,
    _save_variant_yaml,
    _variant_preview_cached,
    _variant_preview_rel,
)
from .yamldoc import (
    _RESET_OVERRIDE_SECTIONS,
    _edit_package_mount,
    _parse_doc,
    _read_cfg,
    _update_root_cad_frame,
)




def _port_parent(robot, port):
    """The link the port ``port`` of ``robot`` hangs from."""
    return robot.by_child[port].find("parent").get("link")


def _ports_on(robot, link):
    """How many ports of ``robot`` hang from ``link``."""
    return sum(_port_parent(robot, n) == link for n in robot.ports())


def _set_base(ctx, body):
    """Re-root the robot at ``body["link"]`` (a CAD package and a plain URDF
    one with a joints.yaml)."""
    new_root = body.get("link")
    txt = ctx.txt
    # a renamed link comes back as its display name -> component
    inv = ctx.names.link_row_refs
    new_root = inv.get(new_root, new_root)
    if _cad_mode(ctx.pkg_dir):
        try:
            parts = _model_parts(ctx.pkg_dir, txt)
            limb = _mirrored_limb_holding(ctx.pkg_dir, txt, new_root)
        except ValueError as e:
            raise refuse(str(e)) from e
        if new_root not in parts:
            # a link the build makes without a part of its own
            # (a mirrored copy, a port, a frame): `base:` names a
            # part, and the build would keep the old root
            raise refuse(f"'{body.get('link')}' is not a part of the "
                         f"assembly (a generated link, a port or a "
                         f"frame), so it cannot be the root")
        if limb is not None:
            raise refuse(f"'{body.get('link')}' is in the limb "
                         f"mirror_limbs copies from '{limb}': as the "
                         f"root, that limb would hold the rest of the "
                         f"robot and the copy with it.  Turn that "
                         f"mirrored limb off first", 409)
    # a directed joints list must stay a tree rooted at `base:`
    # or _config_parent_map drops edges.  FIRST compute the
    # path new_root -> old_root from the original text, THEN
    # flip those entries (flipping while walking ping-pongs on
    # the entry just flipped)
    doc = ctx.doc
    up = {str(r.child): str(r.parent) for r in doc.rows()
          if r.parent is not None and r.child is not None}
    path, cur, seen = [], new_root, set()
    while cur in up and cur not in seen:
        seen.add(cur)
        path.append((up[cur], cur))      # original (parent,child)
        cur = up[cur]
    # each row keeps its joint id (pinned with `name:`) and
    # the relative motion its range allows
    graph_path = (os.path.join(ctx.pkg_dir, "graph.json")
                  if _cad_mode(ctx.pkg_dir) else None)
    try:
        flips, ranges_reversed = _reroot_rows(graph_path, doc, path)
    except ValueError as e:
        raise refuse(str(e)) from e
    if flips != len(path):
        raise refuse(f"re-root inconsistent: {flips}/{len(path)} edges "
                     f"flipped", 500)
    # a commented-out `# base:` line becomes the entry
    doc.set_section("base", new_root, at="start", uncomment=True)
    # root_rpy/root_xyz were authored relative to the OLD base;
    # carrying them onto a new base puts the origin in a
    # nonsense place -- re-rooting starts from the new
    # component's own frame (undo restores the whole yaml)
    for key in ("root_rpy", "root_xyz", "root_z_offset"):
        doc.remove_section(key)
    planes = []
    if graph_path:
        try:
            planes = _keep_mirror_planes(graph_path, _yaml_config(txt), doc)
        except ValueError as e:
            raise refuse(f"{e}; joints.yaml not changed", 409) from e
        # the build may root elsewhere whatever `base:` says (the
        # SW2URDF add-in's configuration keeps its own root):
        # writing the flipped rows would then mirror their ranges
        try:
            roots = _model_root(ctx.pkg_dir, doc.text)
        except ValueError as e:
            raise refuse(f"re-root: {e}; joints.yaml not changed") from e
        if new_root not in roots:
            raise refuse(f"the build keeps the root at "
                         f"'{', '.join(sorted(roots))}' whatever "
                         f"`base:` says (a SW2URDF add-in "
                         f"configuration fixes it), so "
                         f"'{body.get('link')}' cannot be the "
                         f"root; joints.yaml not changed", 409)

    def reply(res):
        dropped, frame_moved = res.followed.dropped, res.followed.moved
        _invalidate_preview_parts()
        print(f"[sw2robot.web] set_base: {new_root} "
              f"({flips} edges re-rooted)")
        if ranges_reversed:
            print("[sw2robot.web] set_base: range and mimic turned "
                  "around to keep the motion of: "
                  + ", ".join(ranges_reversed))
        if dropped:
            print("[sw2robot.web] set_base: dropped the parent/joint "
                  "settings of variant root links: " + ", ".join(dropped))
        if frame_moved:
            print("[sw2robot.web] set_base: re-expressed in the new "
                  "link frames: " + ", ".join(frame_moved))
        if planes:
            print("[sw2robot.web] set_base: mirror planes renamed "
                  "for the new base link: " + ", ".join(planes))
        return {"base": new_root, "flipped": flips,
                "ranges_reversed": ranges_reversed,
                "variant_root_settings_dropped": dropped,
                "frame_settings_moved": frame_moved,
                "mirror_planes_renamed": planes}
    # the poses in the moved link frames and the settings of the
    # variants' new root follow in edit_package (follow_edit)
    return Save(f"re-root to {new_root}", "root", [want_root(
        new_root, Robot.served(ctx.pkg_dir, ctx.urdf_rel), new_root)],
        reply)


def _set_root_pose(ctx, body):
    """Click-to-align: origin at ``xyz``, +Z along ``zdir`` (both in the
    CURRENT root frame), composed with the existing
    root_rpy/root_xyz/root_z_offset."""
    import numpy as np
    from skrobot.coordinates.math import rpy2homogeneous

    from sw2robot.exporter.geometry import matrix_to_xyz_rpy
    from sw2robot.exporter.jointsdoc import Flow, format_number
    txt = ctx.txt
    doc = ctx.doc
    rpy0, xyz0, z0 = _read_root_pose(doc.data or {})
    M_old = rpy2homogeneous(*rpy0)
    M_old[:3, 3] = (M_old[:3, :3]
                    @ (np.asarray(xyz0, float)
                       + np.asarray([0, 0, z0], float)))
    M_cur = M_old.copy()        # the pose the root has now
    p = np.asarray(body.get("xyz") or [0, 0, 0], float)
    zdir = body.get("zdir")
    D = np.eye(4)
    if body.get("absolute"):
        # numeric fields: replace instead of composing.  yaml
        # semantics: rotate first, then translate in the
        # rotated frame (matches _finalize_tree)
        M_old = np.eye(4)
        D = rpy2homogeneous(*(body["absolute"].get("rpy") or [0, 0, 0]))
        D[:3, 3] = D[:3, :3] @ np.asarray(
            body["absolute"].get("xyz") or [0, 0, 0], float)
        p = D[:3, 3].copy()     # the late D[:3,3]=p must not
        zdir = None             # clobber the absolute shift
    elif body.get("rpy") is not None:
        # +-90 deg style rotation delta about the CURRENT axes
        D = rpy2homogeneous(*body["rpy"])
    if zdir is not None:
        # MINIMAL rotation taking +Z onto zdir (Rodrigues), so
        # an already-aligned normal changes nothing -- a basis
        # built from an arbitrary 'up' would add a surprise yaw
        # (shared with /api/add_port via _rot_z_to)
        D[:3, :3] = _rot_z_to(zdir)
    D[:3, 3] = p
    M_new = M_old @ D
    R_new = M_new[:3, :3]
    xyz_new = R_new.T @ M_new[:3, 3]
    _, rpy_new = matrix_to_xyz_rpy(M_new)
    for key, val in (("root_rpy", rpy_new), ("root_xyz", xyz_new)):
        doc.set_section(
            key, Flow([format_number(x, ".6g") for x in val]), at="start")
    doc.remove_section("root_z_offset")
    # a mirrored limb is reflected through a plane of the root
    # frame: turning or shifting that frame would move the copy
    # against the side it mirrors, though a root frame change
    # moves no link against another (the viewer only re-seats
    # the robot) -- name the same plane in the new frame
    planes = []
    if _cad_mode(ctx.pkg_dir):
        try:
            planes = _keep_mirror_planes(
                os.path.join(ctx.pkg_dir, "graph.json"),
                _yaml_config(txt), doc,
                instead="keep the root frame",
                atol=_ROOT_POSE_PLANE_ATOL)
        except ValueError as e:
            raise refuse(f"{e}; joints.yaml not changed", 409) from e
    # asking for the pose the root already has moves nothing
    moved = not np.allclose(M_new, M_cur, atol=1e-6)

    def reply(_res):
        _invalidate_preview_parts()
        print(f"[sw2robot.web] set_root_pose: xyz={p.tolist()} "
              f"zdir={zdir}")
        if planes:
            print("[sw2robot.web] set_root_pose: mirror planes "
                  "renamed for the new root frame: " + ", ".join(planes))
        return {"rpy": list(rpy_new), "xyz": list(xyz_new),
                "mirror_planes_renamed": planes}
    return Save("root frame change", "root_pose",
                [want_root_frame("root", moved)], reply)


_RESET_NAMES_LABEL = "reset all names"


def _rename_label(kind, old, new):
    """The undo label of a rename (an empty ``new`` resets the name), on
    both kinds of package."""
    if not new:
        return f"reset {kind} name {old}"
    return f"rename {kind} {old}->{new}"


def _rename_before(ctx, body):
    try:
        rename_request(body)
    except ValueError as e:
        raise refuse(str(e)) from e


def _rename(ctx, body):
    """Rename a link or joint to a user-chosen name, stored as a
    component->display overlay in joints.yaml (link_names / joint_names;
    the root uses root_link_name), applied at build."""
    kind = body.get("kind")
    tag = "link" if kind == "link" else "joint"
    cur = _urdf_names(ctx.pkg_dir, ctx.urdf_rel, tag)
    try:
        d = decide_rename(body, {n: n for n in cur}, "cad")
    except ValueError as e:
        raise refuse(str(e)) from e
    old, new, reset = d.values["old"], d.values["new"], d.values["reset"]
    if d.values["unchanged"]:
        raise Answer(rename_reply(d))
    txt = ctx.txt
    doc = ctx.doc
    if kind == "joint":
        # a mimic an older editor stored by the master's URDF name
        # would keep that name through the rename / reset; give it
        # the joint key, which neither changes
        _repoint_mimic_masters(doc, package_names(txt).stale_joint_displays())
    served = Robot.served(ctx.pkg_dir, ctx.urdf_rel)
    served.text = txt
    if kind == "link" and old == served.root and old != served.base:
        # a world_link: root: `root_link_name:` names the base below
        # it, and the root's own name is world_link:'s to give
        raise refuse(f"'{old}' is the root link `world_link:` puts "
                     f"above the robot; its name comes from "
                     f"`world_link:` in joints.yaml, not from a "
                     f"rename; joints.yaml not changed", 409)
    is_root = kind == "link" and old == served.base
    mapkey = "link_names" if kind == "link" else "joint_names"
    key = rename_inverse(_read_cfg(txt), mapkey).get(old, old)
    port = _port_named(doc, kind, old)
    if port is not None:
        # a port's link and joint are named by its `ports:`
        # entry, which `link_names:` / `joint_names:` do not reach
        commit_label = (f"{'reset' if reset else 'rename'} "
                        f"{kind} name {old}")
        _rename_port(doc, port, kind, None if reset else new)
    elif reset:
        commit_label = _rename_label(kind, old, new)
        if is_root:
            # the template's commented line stays
            doc.remove_section("root_link_name")
        else:
            doc.remove_map_entry(mapkey, key)
    else:
        commit_label = _rename_label(kind, old, new)
        if is_root:
            # the root's display name; the template's commented
            # `# root_link_name:` line becomes the entry
            doc.set_section("root_link_name", new, at="start",
                            uncomment=True)
        else:
            doc.set_map_entry(mapkey, key, new, at="start")

    # the rebuilt URDF must carry the new name: a rename the build
    # does not apply is not kept
    names_of = (lambda r: r.links) if tag == "link" \
        else (lambda r: r.by_name)

    def reset_done(_b, after):
        # back to the name the build gives it: gone, or the default
        # is the name it had (the saved file renames it no more)
        if old not in names_of(after):
            return True
        cfg = after.cfg
        if port is not None:
            field = "name" if kind == "link" else "joint_name"
            return not any(isinstance(p, dict) and p.get(field) == old
                           for p in cfg.get("ports") or ())
        if is_root:
            return not root_link_name(cfg)
        return key not in name_map(cfg, mapkey)
    wants = [Want(
        old, lambda b, a: set(), reset_done,
        f"the build still names a {kind} '{old}'")] if reset else [Want(
        new, lambda b, a: set(),
        lambda b, after: ((after.link_of(key) == new
                           or (is_root and after.base == new)
                           # a port's link has no part to resolve
                           or (port is not None and new in after.links))
                          if tag == "link"
                          else new in after.by_name and old in b.by_name
                          and after.by_name[new].find("child").get(
                              "link") == after.link_of(
                                  b.by_name[old].find("child").get(
                                      "link"))),
        f"the build did not name a {kind} '{new}'")]

    def reply(_res):
        if kind == "link":
            _invalidate_preview_parts()
        print(f"[sw2robot.web] "
              f"{'reset' if reset else 'rename'} {kind}: {old}"
              f"{'' if reset else ' -> ' + new}")
        return rename_reply(d)
    return Save(commit_label, "rename", wants, reply)


def _add_port(ctx, body):
    """Click-to-add a coordinate-only link (robot-compiler dummy_link
    port): origin at ``xyz``, +Z along ``zdir``, both in the clicked LINK's
    frame.  Appended to ``ports:`` and auto-named by build (dummy_link,
    dummy_link2 ...).  Mirrors set_root_pose but targets a link instead of
    the root."""
    link = body.get("link")
    doc = ctx.doc
    # the rest of joints.yaml is keyed by the COMPONENT link name;
    # reverse-map the on-screen (display) name so resolve_ports'
    # LinkIndex finds the tip link
    comp = ctx.names.link_keys.get(link, link)
    # the build resolves a port's parent among the model's links
    # before it adds the ports, so a port on another port would
    # be skipped (its link is the entry's `name`, by default
    # dummy_link, dummy_link2 ...)
    port_links = {name for name, _joint in port_names(doc.data)}
    if link in port_links or comp in port_links:
        raise refuse(f"'{link}' is a port, not a link of the assembly; "
                     f"add the port on the link it hangs from")

    # each a list of 3 finite numbers already (link_edits.LINK_REQUESTS)
    def _vec3(v, default):
        return [float(x) for x in (default if v is None else v)]

    xyz = _vec3(body.get("xyz"), [0, 0, 0])
    # full orientation: prefer an explicit rpy (the gizmo sends one),
    # else derive it from the +Z direction (the click-on-face flow)
    if body.get("rpy") is not None:
        rpy = _vec3(body.get("rpy"), None)
    else:
        rpy = _zdir_to_rpy(_vec3(body.get("zdir"), [0, 0, 1]))
    # optional user-chosen names for the dummy_link + its fixed joint
    pname = (body.get("name") or "").strip()
    jname = (body.get("joint_name") or "").strip()
    for label, nm in (("name", pname), ("joint_name", jname)):
        if nm and not name_is_valid(nm):
            raise refuse(invalid_name_message(nm, label))
    from sw2robot.exporter.jointsdoc import Flow, format_number

    def fmt(v):
        return Flow([format_number(x, ".6g") for x in v])

    item = {"parent": comp, "xyz": fmt(xyz), "rpy": fmt(rpy)}
    if pname:
        item["name"] = pname
    if jname:
        item["joint_name"] = jname
    doc.append_list_item("ports", item)

    def port_added(b, a):
        # one port more, hanging from the link asked, named as asked --
        # or as the build numbers that name when another link has it
        # (the new port is the last link it names)
        new = a.ports() - b.ports()
        parent = a.link_of(comp)
        return len(a.ports()) == len(b.ports()) + 1 and any(
            a.by_child[n].find("parent").get("link") == parent
            and (not pname or n == unique_name(
                safe_name(pname), set(a.links) - {n}))
            for n in new)

    def reply(_res):
        print(f"[sw2robot.web] add_port: parent={comp} "
              f"name={pname or '(auto)'} xyz={xyz} rpy={rpy}")
        return {"ok": True, "parent": comp, "name": pname,
                "xyz": xyz, "rpy": rpy}
    return Save(f"add port on {comp[:30]}", "port", [want_ports(
        pname or comp, port_added,
        f"the rebuilt robot has no new port on '{comp}'")], reply)


def _shown_port_names(ctx, written):
    """``[(link, joint)]`` of each ``ports:`` entry as the build emits them
    (:func:`~sw2robot.exporter.names.port_entry_names`); an entry the
    build skips, or a package without the CAD graph, as ``written``
    (:func:`~sw2robot.exporter.sectioncfg.port_names`) gives it."""
    if not _cad_mode(ctx.pkg_dir):
        return list(written)
    try:
        model = _built_model(ctx.pkg_dir, ctx.txt)
    except ValueError as e:
        raise refuse(str(e)) from e
    cfg = ctx.doc.data
    built = port_entry_names(model, names_section(cfg, "link_names"),
                             names_section(cfg, "joint_names"))
    return [built.get(i, names) for i, names in enumerate(written)]


def _remove_port(ctx, body):
    """Drop a previously-added dummy_link port by its emitted name.

    The ports after it without a ``name:`` would be numbered one place
    lower (:func:`~sw2robot.exporter.sectioncfg.port_name`), so they get
    the name they have written in first: every other port keeps its link
    and joint.  An entry naming the port (a sensor, ``link_names:``, a port
    on it ...) would follow it to nothing: the removal is refused and the
    entries named."""
    pname = body.get("name")
    doc = ctx.doc
    written = port_names(doc.data)
    shown = _shown_port_names(ctx, written)
    idx = next((i for i, (link, _joint) in enumerate(shown)
                if link == pname), None)
    if idx is None:
        raise refuse(f"no port '{pname}'")
    users = settings_naming(doc.data, {pname, written[idx][0]},
                            {shown[idx][1], written[idx][1]})
    if users:
        raise refuse(f"port '{pname}' is used by "
                     + ", ".join(f"{sec}: {key}" if isinstance(key, str)
                                 else f"{sec}[{key}]"
                                 for sec, key in users)
                     + "; remove or change those entries first")
    ports = (doc.data or {}).get("ports") or []
    for i in range(idx + 1, len(ports)):
        entry = ports[i]
        if not isinstance(entry, dict):
            continue
        link, joint = shown[i]
        if not entry.get("name") or str(entry["name"]) != link:
            doc.set_value(("ports", i, "name"), link)
        if not entry.get("joint_name") and port_joint_name(link) != joint:
            doc.set_value(("ports", i, "joint_name"), joint)
    doc.remove_list_item("ports", idx)

    def reply(_res):
        print(f"[sw2robot.web] remove_port: {pname}")
        return {"ok": True, "name": pname}
    return Save(f"remove port {pname}", "port", [want_ports(
        pname, lambda b, a: pname in b.ports()
        and a.ports() == b.ports() - {pname} and _ports_on(
                a, _port_parent(b, pname)) == _ports_on(
                b, _port_parent(b, pname)) - 1,
        f"the rebuilt robot still has port '{pname}'")], reply)


def _reset_names(ctx, body):
    """Drop ALL rename overlays: every link/joint back to its default."""
    txt = ctx.txt
    # only the rename overlays -- root_link_name is also a module
    # config (the base_link input port), so a renamed root is reset
    # individually, not wiped here
    doc = ctx.doc
    shown = _read_cfg(txt)
    d = decide_reset_names({
        tag: (shown.get(f"{tag}_names") or {})
        if doc.has((f"{tag}_names",)) else None
        for tag in ("link", "joint")})
    if d.missed:
        raise Answer(reset_names_reply(d))
    _repoint_mimic_masters(doc, package_names(txt).stale_joint_displays())
    doc.remove_section("link_names")
    doc.remove_section("joint_names")
    # no name link_names: / joint_names: gave is left (a default name
    # that happens to be one of them aside)
    gone = d.values["gone"]

    def reply(_res):
        _invalidate_preview_parts()
        print("[sw2robot.web] reset all names to default")
        return reset_names_reply(d)
    return Save(_RESET_NAMES_LABEL, "rename", [Want(
        "names", lambda b, a: set(),
        lambda _b, a: not (gone["link"] & set(a.links)
                           or gone["joint"] & set(a.by_name)),
        "the build still gives a link or joint a name of "
        "link_names: / joint_names:")], reply)


def _link(body):
    return body.get("link")


ROBOT_EDITS = with_requests({
    "set_base": Edit(
        cad=_set_base, urdf=SAME_AS_CAD,
        needs=_link, needs_message="no package/link"),
    "set_root_pose": Edit(cad=_set_root_pose, urdf=SAME_AS_CAD),
    "rename": Edit(
        cad=_rename, before=_rename_before,
        urdf=(_um_rename, lambda b: (b,)),
        label=lambda b: _rename_label(*rename_request(b)),
        missing="joints.yaml not found -- re-extract once"),
    "add_port": Edit(
        cad=_add_port, urdf=SAME_AS_CAD,
        needs=_link, needs_message="no package/link"),
    "remove_port": Edit(
        cad=_remove_port, urdf=SAME_AS_CAD,
        needs=lambda b: b.get("name"), needs_message="no package/name"),
    "reset_names": Edit(
        cad=_reset_names, urdf=(_um_reset_names, lambda _b: ()),
        label=lambda _b: _RESET_NAMES_LABEL,
        reads_body=False),
}, LINK_REQUESTS)


class RobotRoutes:

    # -- build variants (the sub-assembly mode) ---------------------------
    def _variant_inputs(self):
        """``(graph, joints.yaml path, its text)`` of the open CAD package;
        ValueError when there is none."""
        from sw2robot.exporter.state import GraphState

        cls = type(self)
        if not cls.pkg_dir:
            raise ValueError("no package open")
        if not _cad_mode(cls.pkg_dir):
            raise ValueError("build variants need the CAD graph.json")
        graph = GraphState.load(os.path.join(cls.pkg_dir, "graph.json"))
        name = os.path.splitext(os.path.basename(cls.urdf_rel))[0]
        yml = os.path.join(cls.pkg_dir, name + ".joints.yaml")
        txt = ""
        if os.path.exists(yml):
            with open(yml, encoding="utf-8") as f:
                txt = f.read()
        return graph, yml, txt

    def _subassembly_packages(self, edit=False):
        import yaml

        from sw2robot.exporter.package_mounts import (
            package_instances,
            package_mount_settings,
            validated_package_mounts,
        )
        from sw2robot.exporter.package_revision import (
            PACKAGE_NAME,
            child_work_dir,
            installed_module_packages,
            package_revision_status,
        )
        from sw2robot.exporter.ros_export import _atomic_write, ros_pkg_name

        cls = type(self)
        with _cad_config_lock:
            try:
                graph, yml, txt = self._variant_inputs()
                config = _yaml_config(txt) if edit else _yaml_config(txt, graph)
                packages = config.get("packages")
                if packages is None:
                    packages = {}
                if not isinstance(packages, dict):
                    raise ValueError("packages: expected a mapping from CAD instances to ROS packages")
                instances = package_instances(graph)
                parent = ros_pkg_name(graph.robot_name)
                installed = [package for package in installed_module_packages()
                             if package != parent]
                if edit:
                    n = len(self.body_bytes())
                    body = json.loads(self.body_bytes() if n > 0 else b"{}")
                    packages = _edit_package_mount(body, instances, installed, packages)
                    if body["package"]:
                        # Validate the resulting mapping with the exporter's rules.
                        list(validated_package_mounts(instances, parent, packages))
                mounts = {}
                for name, spec in packages.items():
                    if not isinstance(name, str):
                        raise ValueError("packages: expected CAD instance names as keys")
                    package, prefix = package_mount_settings(name, spec)
                    diagnostic = None
                    cad_source_check_skipped = False
                    installed_export_differs = False
                    if name not in instances:
                        diagnostic = f"packages: unknown subassembly instance {name!r}"
                    elif isinstance(package, str) and PACKAGE_NAME.fullmatch(package):
                        (diagnostic, cad_source_check_skipped,
                         installed_export_differs) = package_revision_status(
                            graph, instances[name], name, package,
                            work_dir=child_work_dir(Path(yml).parent, spec))
                    mounts[name] = {
                        "package": package if isinstance(package, str) else "",
                        "prefix": prefix if isinstance(prefix, str) else "",
                        "automatic_prefix": not isinstance(spec, dict) or "prefix" not in spec,
                        "diagnostic": diagnostic,
                        "cad_source_check_skipped": cad_source_check_skipped,
                        "installed_export_differs": installed_export_differs,
                    }
                payload = {"installed": installed, "instances": [
                    {"name": name, "mount": mounts.get(name)}
                    for name in sorted(instances.keys() | mounts.keys())
                ]}
                if not edit:
                    return self._send_json(payload)
                if not os.path.isfile(yml):
                    raise ValueError("joints.yaml not found -- re-extract once")
                block = yaml.safe_dump({"packages": packages}, sort_keys=False,
                                       allow_unicode=True) if packages else None
                new_txt = _set_top_level_block(txt, "packages", block)
                expected = {key: value for key, value in config.items() if key != "packages"}
                if packages:
                    expected["packages"] = packages
                if _yaml_config(new_txt) != expected:
                    raise ValueError("could not update the packages block in joints.yaml")
            except (ValueError, OSError) as e:
                return self._send_json({"error": str(e)}, 400)

            changed = new_txt != txt
            if changed:
                with open(yml, "rb") as f:
                    original = f.read()
                _atomic_write(yml, new_txt.encode("utf-8"))

            def restore():
                if changed:
                    _atomic_write(yml, original)

            try:
                with _rollback_on_failure(restore, editor=self):
                    _rebuild_cad(cls.pkg_dir, config_path=yml, check_geometry=False)
            except BUILD_ERRORS as e:
                return self._send_json({"error": f"rebuild failed: {e}"}, 500)
            if changed:
                _invalidate_preview_parts()
                _remember_snapshot(cls.pkg_dir, "subassembly package", txt)
            return self._send_json({**payload, "ok": True, "changed": changed, "rebuilt": True})

    def _reset_overrides(self, body):
        section = body.get("section") if isinstance(body, dict) else None
        if not isinstance(section, str) or section not in _RESET_OVERRIDE_SECTIONS:
            return self._send_json({"error": "unknown override section"}, 400)
        child = body.get("child")
        if "child" in body and (
            section != "joints" or not isinstance(child, str) or not child
        ):
            return self._send_json({"error": "expected a joint child link"}, 400)
        cls = type(self)
        with _cad_config_lock:
            if _job["running"]:
                return self._send_json({"error": "an extraction is running"}, 409)
            try:
                if section == "ros_destination":
                    from sw2robot.exporter.ros2_package_state import (
                        clear_package_destination,
                    )

                    if not cls.pkg_dir:
                        raise ValueError("no package open")
                    with _ros2_package_lock:
                        changed = clear_package_destination(cls.pkg_dir)
                    return self._send_json({"changed": changed})
                graph, yml, txt = self._variant_inputs()
                config = _yaml_config(txt)
                keys = _RESET_OVERRIDE_SECTIONS[section]
                active = (config.get("configurations") or {}).get(graph.configuration) or {}
                if active.keys() & set(keys):
                    return self._send_json({
                        "error": "Reset these overrides in Joint configuration.",
                    }, 409)
                if section == "root_pose" and not _root_frame_metadata(
                    cls.pkg_dir, cls.urdf_rel
                ).get("editable", True):
                    raise ValueError("The exported root frame is fixed by the model.")
                doc = _parse_doc(txt)
                if section == "joints":
                    if child is None:
                        rows = doc.rows()
                    else:
                        inverse = _link_names_inverse(txt, cls.pkg_dir, joint_entries=True)
                        child = inverse.get(child, child)
                        row = _row_by_child(doc, child)
                        if row is None:
                            raise ValueError("no configured joint for this child link")
                        rows = [row]
                    _reset_joint_rows(graph, _yaml_config(txt, graph), cls.pkg_dir, doc, rows)
                    if child is None:
                        doc.remove_section("mass_only")
                    else:
                        doc.update_list("mass_only", remove=[child])
                else:
                    for key in keys:
                        doc.remove_section(key)
                updated = doc.text
                error = self._rebuild_cad_inertial_edit(yml, txt, updated, f"Reset {section}")
                if error:
                    status, message = error
                    return self._send_json({"error": message}, status)
                if updated != txt and section != "inertial":
                    _invalidate_preview_parts()
                return self._send_json({"changed": updated != txt})
            except (OSError, ValueError) as error:
                return self._send_json({"error": str(error)}, 400)

    def _frame_links(self, *, save=False):
        import yaml

        with _cad_config_lock:
            try:
                graph, yml, txt = self._variant_inputs()
                if not os.path.isfile(yml):
                    raise ValueError("joints.yaml not found")
                payload = _frame_links_payload(graph, _yaml_config(txt, graph))
                if not save:
                    return self._send_json(payload)
                if self.headers.get_content_type() != "application/json":
                    raise ValueError("expected Content-Type: application/json")
                n = len(self.body_bytes())
                body = json.loads(self.body_bytes())
                names = body.get("names") if isinstance(body, dict) else None
                if (not isinstance(names, list)
                        or not all(isinstance(name, str) for name in names)
                        or len(set(names)) != len(names)):
                    raise ValueError("names must be a list of unique frame names")
                unknown = set(names) - {frame["name"] for frame in payload["frames"]}
                if unknown:
                    raise ValueError("unknown CAD frames: " + ", ".join(sorted(unknown)))
                missing = set(payload["required"]) - set(names)
                if missing:
                    raise ValueError("required CAD frames: " + ", ".join(sorted(missing)))
            except ValueError as e:
                return self._send_json({"error": str(e)}, 400)

            block = yaml.safe_dump({"coordinate_system_links": sorted(names)},
                                   allow_unicode=True)
            pkg = os.path.dirname(yml)
            with open(yml, "rb") as f:
                original = f.read()
            with open_lf(yml, "w") as f:
                f.write(_set_top_level_block(txt, "coordinate_system_links", block))

            def restore():
                with open(yml, "wb") as f:
                    f.write(original)

            try:
                with _rollback_on_failure(restore, editor=self):
                    _rebuild_cad(pkg, config_path=yml, check_geometry=False)
            except BUILD_ERRORS as e:
                message = f"rebuild failed: {e}"
                try:
                    _rebuild_cad(pkg, config_path=yml, check_geometry=False)
                except BUILD_ERRORS as restore_error:
                    message += f"; could not regenerate the previous export: {restore_error}"
                return self._send_json({"error": message}, 500)
            _invalidate_preview_parts()
            _remember_snapshot(pkg, "CAD frame links", txt)
            payload["names"] = sorted(names)
            return self._send_json(payload)

    def _variant_get(self, path, variant):
        from sw2robot.exporter.variant import (
            VariantError,
            variant_names,
            variant_robot_name,
        )

        cls = type(self)
        if path == "/api/subassemblies" and cls.pkg_dir \
                and not _cad_mode(cls.pkg_dir):
            return self._send_json({"subassemblies": [], "variants": [],
                                    "mode": "urdf"})
        try:
            graph, yml, txt = self._variant_inputs()
            if path == "/api/canonical_tree":
                payload = _canonical_tree_payload(
                    graph, txt, os.path.join(cls.pkg_dir, "meshes"))
                payload["mode"] = "cad"
                return self._send_json(payload)
            preview = _variant_preview_cached(
                cls.pkg_dir, graph, yml, txt,
                variant or cls.default_variant or "", cls.urdf_rel)
            if preview["name"] not in variant_names(preview["config"]):
                # a new variant: refuse a name whose packages would take
                # another's before the panel offers to save it
                variant_robot_name(graph.robot_name, preview["name"],
                                   preview["config"])
        except (ValueError, VariantError) as e:
            return self._send_json({"error": str(e)}, 400)
        payload = preview["payload"]
        payload["mode"] = "cad"
        if path != "/api/collapsed_preview_urdf":
            return self._send_json(payload)
        if preview["urdf"] is None:
            return self._send_json({
                "error": "the variant has unresolved errors",
                "validation": payload["validation"],
                "collapse_plan": payload["collapse_plan"]}, 400)
        rel = _variant_preview_rel(cls.urdf_rel, preview["name"])
        with _VARIANT_PREVIEW_CACHE_LOCK:
            _VARIANT_PREVIEW_URDF[(cls.pkg_dir, rel)] = (
                preview["urdf"], set(preview["mass_only"]))
        return self._send_json({
            "ok": True, "variant": preview["name"],
            "urdf": "/pkg/" + urllib.parse.quote(rel),
            "collapse_plan": payload["collapse_plan"],
            "preview_counts": payload["preview_counts"]})

    def _variant_post(self, path):
        from sw2robot.exporter.variant import (
            VariantError,
            has_legacy_keys,
            unparse_variant,
            variant_names,
            variant_robot_name,
            variant_spec,
        )

        cls = type(self)
        n = len(self.body_bytes())
        body = json.loads(self.body_bytes() or b"{}")
        if not isinstance(body, dict):
            return self._send_json({"error": "body must be a JSON object"},
                                   400)
        try:
            graph, yml, txt = self._variant_inputs()
            if not os.path.exists(yml):
                raise ValueError("joints.yaml not found -- re-extract once")
            preview = _variant_preview_cached(
                cls.pkg_dir, graph, yml, txt,
                body.get("variant") or cls.default_variant or "",
                cls.urdf_rel)
            spec = copy.deepcopy(preview["spec"])
            counts = _apply_variant_body(path, spec, preview, body)
            _tidy_spec(spec)
            cfg = preview["config"]
            changed = (unparse_variant(spec) != unparse_variant(
                preview["spec"]) or preview["name"] not in variant_names(cfg)
                or has_legacy_keys(cfg))
            new_txt = txt
            if changed:
                doc = _parse_doc(txt)
                _save_variant_yaml(doc, preview["name"], spec, graph,
                                   preview["known_links"])
                new_txt = doc.text
                # refuse an edit whose variant no longer parses before
                # writing it: written, it would break every later request
                variant_spec(_yaml_config(new_txt, graph), preview["name"], graph,
                             preview["known_links"])
                variant_robot_name(graph.robot_name, preview["name"],
                                   _yaml_config(new_txt, graph))
                _commit_yaml(cls.pkg_dir, yml, new_txt,
                             f"variant {preview['name']}: "
                             f"{path.rsplit('/', 1)[-1]}", cls.urdf_rel)
            fresh = _variant_preview_cached(cls.pkg_dir, graph, yml, new_txt,
                                            preview["name"], cls.urdf_rel)
        except (ValueError, VariantError) as e:
            return self._send_json({"error": str(e)}, 400)
        payload = fresh["payload"]
        payload.update(counts)
        payload.update({"ok": True, "changed": changed, "rebuilt": False,
                        "mode": "cad"})
        print(f"[sw2robot.web] {path.rsplit('/', 1)[-1]}: variant "
              f"{preview['name']} (changed={changed})")
        return self._send_json(payload)

    def _um_reply(self, fn, *args):
        """Run a URDF-mode edit and JSON-reply, turning a bad-input error into a
        400 the editor surfaces (rather than the generic 500) -- TypeError covers
        a malformed body, e.g. a null in the com/inertia arrays.  Snapshots the
        pre-edit overlay for undo, but only once the edit actually succeeds."""
        snap = (_um_overlay_json(_um["state"])
                if _um["state"] is not None else None)
        try:
            result = fn(_um["state"], *args)
        except (ValueError, TypeError) as e:
            return self._send_json({"error": str(e)}, 400)
        if snap is not None:
            _um["undo"].append(snap)
            del _um["undo"][:-50]
            _um["redo"].clear()
        return self._send_json(result)

    def _cad_motion(self, *, write=False):
        from pathlib import Path

        import yaml

        from sw2robot.exporter.cad_motion import (
            KINDS,
            TOP_LEVEL,
            inventory,
            read_overrides,
            validate_value,
        )
        from sw2robot.exporter.ros_export import _atomic_write
        from sw2robot.exporter.state import GraphState

        try:
            body = None
            action = None
            section_actions = {
                "lock_all_concentric": "lock_rotation",
                "reset_lock_rotation": "lock_rotation",
                "reset_solving": "solving",
            }
            if write:
                body = json.loads(self.body_bytes())
                if isinstance(body, dict) and set(body) == {"action"}:
                    action = body["action"]
                    if not isinstance(action, str) or action not in section_actions:
                        raise ValueError("unknown CAD motion action")
                elif not isinstance(body, dict) or set(body) != {"kind", "key", "value"}:
                    raise ValueError("expected an action or kind, key and value")
            with _cad_config_lock:
                cls = type(self)
                pkg_dir, urdf_rel = cls.pkg_dir, cls.urdf_rel
                if not pkg_dir or not urdf_rel or not _cad_mode(pkg_dir):
                    raise ValueError("CAD motion settings require an open CAD package")
                yml = Path(pkg_dir) / (Path(urdf_rel).stem + ".joints.yaml")
                if not yml.is_file():
                    raise ValueError("joints.yaml not found")
                graph = GraphState.load(os.path.join(pkg_dir, "graph.json"))
                original = yml.read_bytes()
                txt = original.decode("utf-8").replace("\r\n", "\n")
                config = _yaml_config(txt) if write else _yaml_config(txt, graph)
                overrides = read_overrides(config)
                rows = inventory(graph, overrides, config)
                if not write:
                    return self._send_json(rows)
                if action:
                    kind = section_actions[action]
                    if action == "lock_all_concentric":
                        edits = dict.fromkeys((row["key"] for row in rows[kind]), True)
                        label = "Lock all concentric mates"
                    else:
                        edits = dict.fromkeys(overrides[kind])
                        label = f"Reset CAD motion {kind}"
                else:
                    kind, key, value = body["kind"], body["key"], body["value"]
                    if kind not in KINDS or not isinstance(key, str):
                        raise ValueError("expected a supported kind and string key")
                    if kind == "solving" and key == TOP_LEVEL:
                        row = rows["top_level"]
                    else:
                        row = next((row for row in rows[kind] if row["key"] == key), None)
                    if row is None:
                        raise ValueError(f"unknown {kind} key: {key!r}")
                    if value is not None:
                        validate_value(kind, value)
                    edits = {key: value}
                    label = "Top-level solving" if row is rows["top_level"] else f"{kind}: {key}"
                block = overrides[kind]
                reset = action and action.startswith("reset_")
                unchanged = (kind not in config if reset
                             else all(block.get(key) == value for key, value in edits.items()))
                if unchanged:
                    return self._send_json(rows if action else row)
                for edit_key, edit_value in edits.items():
                    if edit_value is None:
                        block.pop(edit_key, None)
                    else:
                        block[edit_key] = edit_value
                section = yaml.safe_dump({kind: block}, allow_unicode=True) if block else None
                updated = _set_top_level_block(txt, kind, section)
                _atomic_write(yml, updated.encode("utf-8"), retry_permission_error=True)

                restore_failure = None

                def restore():
                    nonlocal restore_failure
                    try:
                        _atomic_write(yml, original, retry_permission_error=True)
                    except PermissionError as exc:
                        restore_failure = exc
                        raise

                try:
                    with _rollback_on_failure(restore, editor=self):
                        _rebuild_cad(pkg_dir, config_path=str(yml), check_geometry=False)
                except BUILD_ERRORS as error:
                    if restore_failure is not None:
                        detail = restore_failure.strerror or str(restore_failure)
                        return self._send_json({
                            "error": f"CAD motion rebuild failed: {error.__context__}. "
                                     f"Could not restore the previous settings: {detail}",
                        }, 500)
                    try:
                        _rebuild_cad(pkg_dir, config_path=str(yml), check_geometry=False)
                    except BUILD_ERRORS as restore_error:
                        print(f"[sw2robot.web] restoring CAD motion build failed: {restore_error!r}")
                    raise ValueError(f"CAD motion rebuild failed: {error}") from error
                _invalidate_preview_parts()
                _remember_snapshot(pkg_dir, label, txt)
                rows = inventory(graph, overrides, config)
                if action:
                    return self._send_json(rows)
                if kind == "solving" and key == TOP_LEVEL:
                    return self._send_json(rows["top_level"])
                return self._send_json(next(item for item in rows[kind] if item["key"] == key))
        except PermissionError as error:
            detail = error.strerror or str(error)
            return self._send_json({"error": f"Could not save CAD motion settings: {detail}"}, 500)
        except ValueError as error:
            return self._send_json({"error": str(error)}, 400)

    def _get_root_cad_frame(self, path, query, cls):
        """GET /api/root_cad_frame"""
        cls = type(self)
        pkg_dir, urdf_rel = cls.pkg_dir, cls.urdf_rel
        if not pkg_dir or not urdf_rel or not _cad_mode(pkg_dir):
            return self._send_json({"error": "open a CAD package first"}, 400)
        from sw2robot.exporter.state import GraphState

        yml = Path(pkg_dir) / (Path(urdf_rel).stem + ".joints.yaml")
        if not yml.is_file():
            return self._send_json({"error": "joints.yaml not found"}, 400)
        try:
            with _cad_config_lock:
                graph = GraphState.load(os.path.join(pkg_dir, "graph.json"))
                cfg = _yaml_config(yml.read_text(encoding="utf-8"), graph)
            return self._send_json(_root_cad_frame_payload(graph, cfg))
        except ValueError as e:
            return self._send_json({"error": str(e)}, 400)

    def _get_root_pose(self, path, query, cls):
        """GET /api/root_pose"""
        cls = type(self)
        if not cls.pkg_dir:
            return self._send_json({"error": "no package open"}, 400)
        name = os.path.splitext(os.path.basename(cls.urdf_rel))[0]
        yml = os.path.join(cls.pkg_dir, name + ".joints.yaml")
        txt = Path(yml).read_text(encoding="utf-8") if os.path.exists(yml) else ""
        cfg = _read_cfg(txt, cls.pkg_dir)
        meta = _root_frame_metadata(cls.pkg_dir, cls.urdf_rel)
        editable = meta.get("editable", True)
        if editable:
            rpy, xyz, z0 = _read_root_pose(cfg)
            xyz[2] += z0
        else:
            pose = meta.get("locked_pose", {})
            rpy, xyz = pose.get("rpy"), pose.get("xyz")
        return self._send_json({"rpy": rpy, "xyz": xyz,
                                "base": cfg.get("base"),
                                "mapping": meta.get("mapping"),
                                "mapping_details": meta.get("mapping_details"),
                                "editable": editable,
                                "up_axis": meta.get("up_axis", str(cfg.get("up_axis") or "y").lower())})

    def _get_subassemblies(self, path, query, cls):
        """GET /api/subassemblies"""
        return self._variant_get(
            path, (query.get("variant") or [""])[0])

    def _get_history(self, path, query, cls):
        """GET /api/history"""
        cls = type(self)
        if cls.pkg_dir and not _cad_mode(cls.pkg_dir):   # URDF-mode stack
            return self._send_json(
                {"undo": ["edit"] * len(_um["undo"]),
                 "redo": ["edit"] * len(_um["redo"])})
        h = _hist(cls.pkg_dir) if cls.pkg_dir else {"undo": [],
                                                    "redo": []}
        return self._send_json(
            {"undo": [l for l, _t in h["undo"]],
             "redo": [l for l, _t in h["redo"]]})

    def _post_set_base(self, parsed):
        """POST /api/set_base"""
        cls = type(self)
        n = len(self.body_bytes())
        body = json.loads(self.body_bytes() or b"{}")
        new_root = body.get("link")
        if not cls.pkg_dir or not new_root:
            return self._send_json({"error": "no package/link"}, 400)
        name = os.path.splitext(os.path.basename(cls.urdf_rel))[0]
        yml = os.path.join(cls.pkg_dir, name + ".joints.yaml")
        if not os.path.exists(yml):
            return self._send_json(
                {"error": "joints.yaml not found"}, 400)
        with open(yml, encoding="utf-8") as f:
            txt = f.read()
        # a renamed link comes back as its display name -> component
        inv = package_names(txt, cls.pkg_dir).link_row_refs
        new_root = inv.get(new_root, new_root)
        if _cad_mode(cls.pkg_dir):
            try:
                parts = _model_parts(cls.pkg_dir, txt)
                limb = _mirrored_limb_holding(cls.pkg_dir, txt,
                                              new_root)
            except ValueError as e:
                return self._send_json({"error": str(e)}, 400)
            if new_root not in parts:
                # a link the build makes without a part of its own
                # (a mirrored copy, a port, a frame): `base:` names a
                # part, and the build would keep the old root
                return self._send_json(
                    {"error": f"'{body.get('link')}' is not a part "
                              f"of the assembly (a generated link, "
                              f"a port or a frame), so it cannot be "
                              f"the root"}, 400)
            if limb is not None:
                return self._send_json(
                    {"error": f"'{body.get('link')}' is in the limb "
                              f"mirror_limbs copies from '{limb}': "
                              f"as the root, that limb would hold "
                              f"the rest of the robot and the copy "
                              f"with it.  Turn that mirrored limb "
                              f"off first"}, 409)
        # a directed joints list must stay a tree rooted at `base:`
        # or _config_parent_map drops edges.  FIRST compute the
        # path new_root -> old_root from the original text, THEN
        # flip those entries (flipping while walking ping-pongs on
        # the entry just flipped)
        doc = _parse_doc(txt)
        up = {str(r.child): str(r.parent) for r in doc.rows()
              if r.parent is not None and r.child is not None}
        path, cur, seen = [], new_root, set()
        while cur in up and cur not in seen:
            seen.add(cur)
            path.append((up[cur], cur))      # original (parent,child)
            cur = up[cur]
        # each row keeps its joint id (pinned with `name:`) and
        # the relative motion its range allows
        graph_path = (os.path.join(cls.pkg_dir, "graph.json")
                      if _cad_mode(cls.pkg_dir) else None)
        try:
            flips, ranges_reversed = _reroot_rows(graph_path, doc,
                                                  path)
        except ValueError as e:
            return self._send_json({"error": str(e)}, 400)
        if flips != len(path):
            return self._send_json(
                {"error": f"re-root inconsistent: {flips}/"
                          f"{len(path)} edges flipped"}, 500)
        # a commented-out `# base:` line becomes the entry
        doc.set_section("base", new_root, at="start", uncomment=True)
        # root_rpy/root_xyz were authored relative to the OLD base;
        # carrying them onto a new base puts the origin in a
        # nonsense place -- re-rooting starts from the new
        # component's own frame (undo restores the whole yaml)
        for key in ("root_rpy", "root_xyz", "root_z_offset"):
            doc.remove_section(key)
        planes = []
        if graph_path:
            try:
                planes = _keep_mirror_planes(
                    graph_path, _yaml_config(txt), doc)
            except ValueError as e:
                return self._send_json(
                    {"error": f"{e}; joints.yaml not changed"}, 409)
        dropped, frame_moved = [], []
        if graph_path:
            from sw2robot.exporter.state import GraphState

            gs = GraphState.load(graph_path)
            try:
                frame_moved = _move_link_frame_settings(
                    doc, gs, _yaml_config(txt),
                    meshes_dir=os.path.join(
                        os.path.dirname(graph_path), "meshes"))
            except ValueError as e:
                return self._send_json(
                    {"error": f"re-root: {e}; joints.yaml not "
                              f"changed"}, 400)
            dropped = _drop_root_variant_settings(doc, gs)
        txt = doc.text
        err = _commit_and_build(
            cls.pkg_dir, yml, txt, f"re-root to {new_root}",
            cls.urdf_rel)
        if err is not None:
            return self._send_json(
                {"error": f"rebuild failed, joints.yaml not "
                          f"changed: {err}"}, 500)
        _invalidate_preview_parts()
        print(f"[sw2robot.web] set_base: {new_root} "
              f"({flips} edges re-rooted)")
        if ranges_reversed:
            print("[sw2robot.web] set_base: range and mimic turned "
                  "around to keep the motion of: "
                  + ", ".join(ranges_reversed))
        if dropped:
            print("[sw2robot.web] set_base: dropped the parent/joint "
                  "settings of variant root links: "
                  + ", ".join(dropped))
        if frame_moved:
            print("[sw2robot.web] set_base: re-expressed in the new "
                  "link frames: " + ", ".join(frame_moved))
        if planes:
            print("[sw2robot.web] set_base: mirror planes renamed "
                  "for the new base link: " + ", ".join(planes))
        return self._send_json({"base": new_root, "flipped": flips,
                                "ranges_reversed": ranges_reversed,
                                "variant_root_settings_dropped": dropped,
                                "frame_settings_moved": frame_moved,
                                "mirror_planes_renamed": planes})

    def _post_root_cad_frame(self, parsed):
        """POST /api/root_cad_frame"""
        cls = type(self)
        pkg_dir, urdf_rel = cls.pkg_dir, cls.urdf_rel
        if not pkg_dir or not urdf_rel or not _cad_mode(pkg_dir):
            return self._send_json({"error": "open a CAD package first"}, 400)
        from sw2robot.exporter.ros_export import _atomic_write
        from sw2robot.exporter.state import GraphState

        yml = Path(pkg_dir) / (Path(urdf_rel).stem + ".joints.yaml")
        if not yml.is_file():
            return self._send_json({"error": "joints.yaml not found"}, 400)
        try:
            n = len(self.body_bytes())
            body = json.loads(self.body_bytes() or b"{}")
        except ValueError as e:
            return self._send_json({"error": str(e)}, 400)
        with _cad_config_lock:
            original = yml.read_bytes().decode("utf-8")
            try:
                graph = GraphState.load(os.path.join(pkg_dir, "graph.json"))
                updated = _update_root_cad_frame(graph, original, body)
            except ValueError as e:
                return self._send_json({"error": str(e)}, 400)
            if updated != original:
                _atomic_write(yml, updated.encode("utf-8"))

                def restore():
                    _atomic_write(yml, original.encode("utf-8"))

                try:
                    with _rollback_on_failure(restore, editor=self):
                        _rebuild_cad(pkg_dir, config_path=str(yml), check_geometry=False)
                except BUILD_ERRORS as e:
                    try:
                        _rebuild_cad(pkg_dir, config_path=str(yml), check_geometry=False)
                    except BUILD_ERRORS as rollback_error:
                        return self._send_json({"error": f"rebuild failed: {e}; "
                                                f"restoring export failed: {rollback_error}"}, 500)
                    return self._send_json({"error": f"rebuild failed: {e}"}, 500)
                _invalidate_preview_parts()
                _remember_snapshot(pkg_dir, "CAD root frame change", original)
            return self._send_json(
                _root_cad_frame_payload(graph, _yaml_config(updated, graph)))

    def _post_set_root_pose(self, parsed):
        """POST /api/set_root_pose"""
        # click-to-align: origin at `xyz`, +Z along `zdir` (both in
        # the CURRENT root frame).  Compose with the existing
        # root_rpy/root_xyz/root_z_offset and write back.
        # Keep up_axis as authored and write root_rpy relative to it.
        cls = type(self)
        n = len(self.body_bytes())
        body = json.loads(self.body_bytes() or b"{}")
        if not cls.pkg_dir:
            return self._send_json({"error": "no package open"}, 400)
        if not _root_frame_metadata(cls.pkg_dir, cls.urdf_rel).get("editable", True):
            return self._send_json(
                {"error": "The exported root frame is fixed by the model."}, 400)
        name = os.path.splitext(os.path.basename(cls.urdf_rel))[0]
        yml = os.path.join(cls.pkg_dir, name + ".joints.yaml")
        if not os.path.exists(yml):
            return self._send_json(
                {"error": f"{name}.joints.yaml not found. Rebuild this "
                          "package with the original --config to enable "
                          "root-frame edits."}, 400)
        import numpy as np
        from skrobot.coordinates.math import rpy2homogeneous

        from sw2robot.exporter.geometry import matrix_to_xyz_rpy
        from sw2robot.exporter.jointsdoc import Flow, format_number
        with open(yml, encoding="utf-8") as f:
            txt = f.read()
        doc = _parse_doc(txt)
        rpy0, xyz0, z0 = _read_root_pose(_effective_joint_config(txt, cls.pkg_dir))
        M_old = rpy2homogeneous(*rpy0)
        M_old[:3, 3] = (M_old[:3, :3]
                        @ (np.asarray(xyz0, float)
                           + np.asarray([0, 0, z0], float)))
        p = np.asarray(body.get("xyz") or [0, 0, 0], float)
        zdir = body.get("zdir")
        D = np.eye(4)
        if body.get("absolute"):
            # numeric fields: replace instead of composing.  yaml
            # semantics: rotate first, then translate in the
            # rotated frame (matches _finalize_tree)
            M_old = np.eye(4)
            D = rpy2homogeneous(*(body["absolute"].get("rpy")
                                  or [0, 0, 0]))
            D[:3, 3] = D[:3, :3] @ np.asarray(
                body["absolute"].get("xyz") or [0, 0, 0], float)
            p = D[:3, 3].copy()     # the late D[:3,3]=p must not
            zdir = None             # clobber the absolute shift
        elif body.get("rpy") is not None:
            # +-90 deg style rotation delta about the CURRENT axes
            D = rpy2homogeneous(*body["rpy"])
        if zdir is not None:
            # MINIMAL rotation taking +Z onto zdir (Rodrigues), so
            # an already-aligned normal changes nothing -- a basis
            # built from an arbitrary 'up' would add a surprise yaw
            # (shared with /api/add_port via _rot_z_to)
            D[:3, :3] = _rot_z_to(zdir)
        D[:3, 3] = p
        M_new = M_old @ D
        R_new = M_new[:3, :3]
        xyz_new = R_new.T @ M_new[:3, 3]
        _, rpy_new = matrix_to_xyz_rpy(M_new)
        for key, val in (("root_rpy", rpy_new), ("root_xyz", xyz_new)):
            doc.set_section(
                key, Flow([format_number(x, ".12g") for x in val]),
                at="start")
        doc.remove_section("root_z_offset")
        # a mirrored limb is reflected through a plane of the root
        # frame: turning or shifting that frame would move the copy
        # against the side it mirrors, though a root frame change
        # moves no link against another (the viewer only re-seats
        # the robot) -- name the same plane in the new frame
        planes = []
        if _cad_mode(cls.pkg_dir):
            try:
                planes = _keep_mirror_planes(
                    os.path.join(cls.pkg_dir, "graph.json"),
                    _yaml_config(txt), doc,
                    instead="keep the root frame",
                    atol=_ROOT_POSE_PLANE_ATOL)
            except ValueError as e:
                return self._send_json(
                    {"error": f"{e}; joints.yaml not changed"}, 409)
        txt = doc.text
        err = _commit_and_build(
            cls.pkg_dir, yml, txt, "root frame change",
            cls.urdf_rel)
        if err is not None:
            return self._send_json(
                {"error": f"rebuild failed, joints.yaml not "
                          f"changed: {err}"}, 500)
        _invalidate_preview_parts()
        print(f"[sw2robot.web] set_root_pose: xyz={p.tolist()} "
              f"zdir={zdir}")
        if planes:
            print("[sw2robot.web] set_root_pose: mirror planes "
                  "renamed for the new root frame: "
                  + ", ".join(planes))
        return self._send_json({"rpy": list(rpy_new),
                                "xyz": list(xyz_new),
                                "mirror_planes_renamed": planes})

    def _post_set_sw2urdf_mode(self, parsed):
        """POST /api/set_sw2urdf_mode"""
        # How much of the classic add-in's embedded configuration to
        # follow (joints.yaml `sw2urdf_config:`).  'sw2urdf_compat'
        # its OWN export -- authored axis signs and its mass/inertia --
        # and needs the serialized payload, so refuse it up front with
        # the reason rather than letting the rebuild fail deep inside.
        cls = type(self)
        n = len(self.body_bytes())
        body = json.loads(self.body_bytes() or b"{}")
        mode = str(body.get("mode") or "").strip().lower()
        if mode not in SW2URDF_MODES:
            return self._send_json(
                {"error": f"unknown mode {body.get('mode')!r}; "
                          f"use one of {', '.join(SW2URDF_MODES)}"}, 400)
        if not cls.pkg_dir:
            return self._send_json({"error": "no package open"}, 400)
        status = _sw2urdf_status(cls.pkg_dir, cls.urdf_rel)
        if mode == "sw2urdf_compat" and not status["payload"]:
            return self._send_json(
                {"error": "this package carries no embedded SW2URDF "
                          "payload to migrate"
                          + (" -- the assembly is add-in configured "
                             "but the payload was not captured; "
                             "re-extract it" if status["marker"]
                             else ""),
                 "sw2urdf": status}, 400)
        name = os.path.splitext(os.path.basename(cls.urdf_rel))[0]
        yml = os.path.join(cls.pkg_dir, name + ".joints.yaml")
        if not os.path.exists(yml):
            return self._send_json(
                {"error": "joints.yaml not found"}, 400)
        with open(yml, encoding="utf-8") as f:
            txt = f.read()
        doc = _parse_doc(txt)
        doc.set_section("sw2urdf_config", mode, at="start")
        # the add-in's configuration roots the robot at its own root
        # link, in the frame it authored, whatever base: says: a
        # mirrored limb is reflected through a plane of that frame
        planes = []
        if _cad_mode(cls.pkg_dir):
            try:
                planes = _keep_mirror_planes(
                    os.path.join(cls.pkg_dir, "graph.json"),
                    _yaml_config(txt), doc,
                    instead="keep the SW2URDF mode")
            except _MirrorPlaneMoved as e:
                return self._send_json(
                    {"error": f"{e}; joints.yaml not changed"}, 409)
            except ValueError:
                # the edit does not build: the rebuild below
                # refuses it with the reason, as without a mirror
                planes = []
        txt = doc.text
        err = _commit_and_build(
            cls.pkg_dir, yml, txt, f"sw2urdf_config: {mode}",
            cls.urdf_rel)
        if err is not None:
            return self._send_json(
                {"error": f"rebuild failed, joints.yaml not "
                          f"changed: {err}"}, 500)
        # Embedded frames can move a collision without renaming its link.
        if mode != status["mode"]:
            _invalidate_preview_parts()
        print(f"[sw2robot.web] set_sw2urdf_mode: {mode}")
        if planes:
            print("[sw2robot.web] set_sw2urdf_mode: mirror planes "
                  "renamed for the new root frame: "
                  + ", ".join(planes))
        return self._send_json(
            {"sw2urdf": _sw2urdf_status(cls.pkg_dir, cls.urdf_rel),
             "mirror_planes_renamed": planes})

    def _post_rename(self, parsed, read_json):
        """POST /api/rename"""
        # rename a link or joint to a user-chosen name.  Stored as a
        # component->display overlay in joints.yaml (link_names /
        # joint_names; the root uses root_link_name), applied at build.
        cls = type(self)
        body = read_json()
        kind = body.get("kind")
        old = (body.get("old") or "").strip()
        new = (body.get("new") or "").strip()
        if not cls.pkg_dir:
            return self._send_json({"error": "no package open"}, 400)
        # an empty `new` means "reset this name to its default"
        reset = (new == "")
        if kind not in ("link", "joint") or not old:
            return self._send_json(
                {"error": "kind ('link'|'joint') and old required"}, 400)
        if not reset and not _VALID_NAME.match(new):
            return self._send_json(
                {"error": f"invalid name '{new}' -- letters / digits / "
                          f"underscore, not starting with a digit"}, 400)
        if not _cad_mode(cls.pkg_dir):
            return self._um_reply(_um_rename, kind, old, new)
        pkg = os.path.splitext(os.path.basename(cls.urdf_rel))[0]
        yml = os.path.join(cls.pkg_dir, pkg + ".joints.yaml")
        if not os.path.exists(yml):
            return self._send_json(
                {"error": "joints.yaml not found -- re-extract once"},
                400)
        tag = "link" if kind == "link" else "joint"
        cur = _urdf_names(cls.pkg_dir, cls.urdf_rel, tag)
        if old not in cur:
            return self._send_json({"error": f"no {kind} '{old}'"}, 400)
        names = set(cur) - {old}
        clashes = (new.casefold() in {name.casefold() for name in names}
                   if kind == "link" else new in names)
        if not reset and clashes:
            return self._send_json(
                {"error": f"'{new}' already names another {kind}"}, 400)
        if old == new:
            return self._send_json(
                {"ok": True, "kind": kind, "old": old, "new": new})
        with open(yml, encoding="utf-8") as f:
            txt = f.read()
        doc = _parse_doc(txt)
        if kind == "joint":
            # a mimic an older editor stored by the master's URDF name
            # would keep that name through the rename / reset; give it
            # the joint key, which neither changes
            _repoint_mimic_masters(doc, package_names(txt).stale_joint_displays())
        is_root = (kind == "link"
                   and old == _urdf_root_link(cls.pkg_dir, cls.urdf_rel))
        mapkey = "link_names" if kind == "link" else "joint_names"
        key = rename_inverse(_read_cfg(txt), mapkey).get(old, old)
        port = _port_named(doc, kind, old)
        if port is not None:
            # a port's link and joint are named by its `ports:`
            # entry, which `link_names:` / `joint_names:` do not reach
            commit_label = (f"{'reset' if reset else 'rename'} "
                            f"{kind} name {old}")
            _rename_port(doc, port, kind, None if reset else new)
        elif reset:
            commit_label = f"reset {kind} name {old}"
            if is_root:
                # the template's commented line stays
                doc.remove_section("root_link_name")
            else:
                doc.remove_map_entry(mapkey, key)
        else:
            commit_label = f"rename {kind} {old}->{new}"
            if is_root:
                # the root's display name; the template's commented
                # `# root_link_name:` line becomes the entry
                doc.set_section("root_link_name", new, at="start",
                                uncomment=True)
            else:
                doc.set_map_entry(mapkey, key, new, at="start")
        txt = doc.text

        def _build_and_check():
            # the rebuilt URDF must carry the new name: a rename the
            # build does not apply is not kept
            _rebuild(cls.pkg_dir, yml)
            if not reset and new not in _urdf_names(
                    cls.pkg_dir, cls.urdf_rel, tag):
                raise ValueError(f"the build did not name a {kind} "
                                 f"'{new}'")

        err = _commit_and_build(cls.pkg_dir, yml, txt, commit_label,
                                cls.urdf_rel, build=_build_and_check)
        if err is not None:
            return self._send_json(
                {"error": f"rebuild failed, joints.yaml not "
                          f"changed: {err}"}, 500)
        if kind == "link":
            _invalidate_preview_parts()
        print(f"[sw2robot.web] "
              f"{'reset' if reset else 'rename'} {kind}: {old}"
              f"{'' if reset else ' -> ' + new}")
        return self._send_json(
            {"ok": True, "kind": kind, "old": old, "new": new})

    def _post_add_port(self, parsed):
        """POST /api/add_port"""
        # click-to-add a coordinate-only link (robot-compiler dummy_link
        # port): origin at `xyz`, +Z along `zdir`, both in the clicked
        # LINK's frame.  Appended to `ports:` and auto-named by build
        # (dummy_link, dummy_link2 ...).  Mirrors /api/set_root_pose but
        # targets a link instead of the root.
        cls = type(self)
        n = len(self.body_bytes())
        body = json.loads(self.body_bytes() or b"{}")
        link = body.get("link")
        if not cls.pkg_dir or not link:
            return self._send_json({"error": "no package/link"}, 400)
        name = os.path.splitext(os.path.basename(cls.urdf_rel))[0]
        yml = os.path.join(cls.pkg_dir, name + ".joints.yaml")
        if not os.path.exists(yml):
            return self._send_json(
                {"error": "joints.yaml not found"}, 400)
        with open(yml, encoding="utf-8") as f:
            txt = f.read()
        doc = _parse_doc(txt)
        # the rest of joints.yaml is keyed by the COMPONENT link name;
        # reverse-map the on-screen (display) name so resolve_ports'
        # LinkIndex finds the tip link
        comp = package_names(txt, cls.pkg_dir).link_keys.get(link, link)
        # the build resolves a port's parent among the model's links
        # before it adds the ports, so a port on another port would
        # be skipped (its link is the entry's `name`, by default
        # dummy_link, dummy_link2 ...)
        ports = [p if isinstance(p, dict) else {}
                 for p in (doc.data or {}).get("ports") or []]
        port_links = {str(p.get("name") or (
            "dummy_link" if i == 0 else f"dummy_link{i + 1}"))
            for i, p in enumerate(ports)}
        if link in port_links or comp in port_links:
            return self._send_json(
                {"error": f"'{link}' is a port, not a link of the "
                          f"assembly; add the port on the link it "
                          f"hangs from"}, 400)
        import math

        def _vec3(v, default):
            v = default if v is None else v
            try:
                v = [float(x) for x in v]
            except (TypeError, ValueError):
                return None
            return v if len(v) == 3 \
                and all(math.isfinite(x) for x in v) else None

        xyz = _vec3(body.get("xyz"), [0, 0, 0])
        if xyz is None:
            return self._send_json(
                {"error": "xyz must be 3 finite numbers"}, 400)
        # full orientation: prefer an explicit rpy (the gizmo sends one),
        # else derive it from the +Z direction (the click-on-face flow)
        if body.get("rpy") is not None:
            rpy = _vec3(body.get("rpy"), None)
            if rpy is None:
                return self._send_json(
                    {"error": "rpy must be 3 finite numbers"}, 400)
        else:
            zdir = _vec3(body.get("zdir"), [0, 0, 1])
            if zdir is None:
                return self._send_json(
                    {"error": "zdir must be 3 finite numbers"}, 400)
            rpy = _zdir_to_rpy(zdir)
        # optional user-chosen names for the dummy_link + its fixed joint
        pname = (body.get("name") or "").strip()
        jname = (body.get("joint_name") or "").strip()
        for label, nm in (("name", pname), ("joint_name", jname)):
            if nm and not _VALID_NAME.match(nm):
                return self._send_json(
                    {"error": f"invalid {label} '{nm}' -- letters / "
                              f"digits / underscore, not starting with a "
                              f"digit"}, 400)
        from sw2robot.exporter.jointsdoc import Flow, format_number

        def fmt(v):
            return Flow([format_number(x, ".6g") for x in v])

        item = {"parent": comp, "xyz": fmt(xyz), "rpy": fmt(rpy)}
        if pname:
            item["name"] = pname
        if jname:
            item["joint_name"] = jname
        doc.append_list_item("ports", item)
        txt = doc.text
        err = _commit_and_build(
            cls.pkg_dir, yml, txt, f"add port on {comp[:30]}",
            cls.urdf_rel)
        if err is not None:
            return self._send_json(
                {"error": f"rebuild failed, joints.yaml not "
                          f"changed: {err}"}, 500)
        print(f"[sw2robot.web] add_port: parent={comp} "
              f"name={pname or '(auto)'} xyz={xyz} rpy={rpy}")
        return self._send_json(
            {"ok": True, "parent": comp, "name": pname,
             "xyz": xyz, "rpy": rpy})

    def _post_remove_port(self, parsed):
        """POST /api/remove_port"""
        # drop a previously-added dummy_link port by its emitted name
        cls = type(self)
        n = len(self.body_bytes())
        body = json.loads(self.body_bytes() or b"{}")
        pname = body.get("name")
        if not cls.pkg_dir or not pname:
            return self._send_json({"error": "no package/name"}, 400)
        name = os.path.splitext(os.path.basename(cls.urdf_rel))[0]
        yml = os.path.join(cls.pkg_dir, name + ".joints.yaml")
        if not os.path.exists(yml):
            return self._send_json(
                {"error": "joints.yaml not found"}, 400)
        with open(yml, encoding="utf-8") as f:
            txt = f.read()
        doc = _parse_doc(txt)
        ports = (doc.data or {}).get("ports") or []
        idx = None
        for i, p in enumerate(ports):
            pn = (p or {}).get("name") or (
                "dummy_link" if i == 0 else f"dummy_link{i + 1}")
            if pn == pname:
                idx = i
                break
        if idx is None:
            return self._send_json({"error": f"no port '{pname}'"}, 400)
        doc.remove_list_item("ports", idx)
        txt = doc.text
        err = _commit_and_build(
            cls.pkg_dir, yml, txt, f"remove port {pname}",
            cls.urdf_rel)
        if err is not None:
            return self._send_json(
                {"error": f"rebuild failed, joints.yaml not "
                          f"changed: {err}"}, 500)
        print(f"[sw2robot.web] remove_port: {pname}")
        return self._send_json({"ok": True, "name": pname})

    def _post_reset_names(self, parsed):
        """POST /api/reset_names"""
        # drop ALL rename overlays -> every link/joint back to default
        cls = type(self)
        if not cls.pkg_dir:
            return self._send_json({"error": "no package open"}, 400)
        if not _cad_mode(cls.pkg_dir):
            return self._um_reply(_um_reset_names)
        pkg = os.path.splitext(os.path.basename(cls.urdf_rel))[0]
        yml = os.path.join(cls.pkg_dir, pkg + ".joints.yaml")
        if not os.path.exists(yml):
            return self._send_json({"error": "joints.yaml not found"},
                                   400)
        with open(yml, encoding="utf-8") as f:
            txt = f.read()
        # only the rename overlays -- root_link_name is also a module
        # config (the base_link input port), so a renamed root is reset
        # individually, not wiped here
        doc = _parse_doc(txt)
        if not (doc.has(("link_names",)) or doc.has(("joint_names",))):
            return self._send_json({"ok": True, "reset": 0})
        _repoint_mimic_masters(doc, package_names(txt).stale_joint_displays())
        doc.remove_section("link_names")
        doc.remove_section("joint_names")
        txt = doc.text
        err = _commit_and_build(
            cls.pkg_dir, yml, txt, "reset all names",
            cls.urdf_rel)
        if err is not None:
            return self._send_json(
                {"error": f"rebuild failed, joints.yaml not "
                          f"changed: {err}"}, 500)
        _invalidate_preview_parts()
        print("[sw2robot.web] reset all names to default")
        return self._send_json({"ok": True})

    def _post_undo(self, parsed):
        """POST /api/undo"""
        cls = type(self)
        if not cls.pkg_dir:
            return self._send_json({"error": "no package open"}, 400)
        src = "undo" if parsed.path.endswith("undo") else "redo"
        dst = "redo" if src == "undo" else "undo"
        if not _cad_mode(cls.pkg_dir):       # URDF-input mode: overlay stack
            if not _um[src]:
                return self._send_json({"error": f"nothing to {src}"}, 400)
            _um[dst].append(_um_overlay_json(_um["state"]))
            _um_restore(_um[src].pop())
            _invalidate_preview_parts()
            return self._send_json(
                {"done": src, "undo": len(_um["undo"]),
                 "redo": len(_um["redo"])})
        name = os.path.splitext(os.path.basename(cls.urdf_rel))[0]
        yml = os.path.join(cls.pkg_dir, name + ".joints.yaml")
        h = _hist(cls.pkg_dir)
        if not h[src]:
            return self._send_json({"error": f"nothing to {src}"},
                                   400)
        history = {"undo": list(h["undo"]), "redo": list(h["redo"])}
        with open(yml, encoding="utf-8") as f:
            current = f.read()
        label, snap = h[src].pop()
        h[dst].append((label, current))
        with open_lf(yml) as f:
            f.write(snap)

        def restore():
            # the step did not take: file and history as they were
            _restore_yaml(cls.pkg_dir, yml, current, history)

        try:
            with _rollback_on_failure(restore):
                _rebuild_cad(cls.pkg_dir, config_path=yml, check_geometry=False)
        except BUILD_ERRORS as e:
            return self._send_json(
                {"error": f"rebuild failed, {src} not done: {e}"},
                500)
        _invalidate_preview_parts()
        print(f"[sw2robot.web] {src}: {label}")
        return self._send_json(
            {"done": src, "label": label,
             "undo": len(h["undo"]), "redo": len(h["redo"])})
