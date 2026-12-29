"""Requests about joints: range, effort, axis, type, mimic, and the search for ranges."""
from sw2robot.exporter import sectioncfg
from sw2robot.exporter.joint_types import has_range, is_single_dof
from sw2robot.exporter.modelparts.loops import MimicRingError
from sw2robot.exporter.namecfg import shown_name
from .commit import Want, _joint_frames_reply, want_joint, want_joint_named
from .edit_front import Answer, Edit, Save, refuse, run_edit, with_requests
from .joint_edits import JOINT_REQUESTS, decide_axis, decide_limits, decide_mimic, decide_physics, decide_types, type_reply
from .joint_rows import SourceValueKept
from .link_edits import mass_only_lists
from .urdf_mode import _um, _um_served
import hashlib
import json
import logging
import os
import threading
from pathlib import Path

from sw2robot.exporter.jointcfg_text import (
    effective_joint_config as _effective_joint_config,
)
from sw2robot.exporter.jointcfg_text import yaml_config as _yaml_config
from sw2robot.exporter.names import joint_ids_by_child, package_names
from sw2robot.exporter.package_paths import cad_mode as _cad_mode

from .autolimits import _limjob, _limjob_cancel, _limjob_lock, _run_auto_limits
from .commit import (
    BUILD_ERRORS,
    _commit_and_build,
    _commit_yaml,
    _rebuild_cad,
    _rebuilt_joints,
    _remember_snapshot,
    _rollback_on_failure,
)
from .jobs import _cad_config_lock, _invalidate_preview_parts, _prog_finish, _prog_start
from .joint_rows import (
    _flip_in_package_yaml,
    _joint_type_refusal,
    _live_rows,
    _repoint_mimic_masters,
    _row_by_child,
    _set_joint_limit,
    _set_joint_physics_yaml,
    _set_mimic_yaml,
    _unsaved_joint_edits,
    _UnsavedJointEdit,
)
from .joint_values import (
    _axis_of,
    _axis_reversed,
    _limit_in_joint,
    _mimic_in_joint,
    _physics_in_joint,
)
from .package import _joint_reviewed_ids, _parse_urdf, _refuse_shapeless_with_collision
from .urdf_mode import (
    _um_live_urdf,
    _um_set_axis,
    _um_set_limits,
    _um_set_mimic,
    _um_set_physics,
    _um_set_types,
)
from .yamldoc import (
    _configuration_nodes,
    _configuration_yaml,
    _edit_configuration_yaml,
    _parse_doc,
    _split_configuration_block,
    _yaml_layout,
)




def _type_is(t):
    """``check(joint)``: the rebuilt joint has type ``t``."""
    return lambda j: j is not None and j.get("type") == t


def _served(ctx):
    """``(by_name, by_child)`` of the URDF the editor serves (the edits made
    so far included), for both kinds of package: the built URDF of a CAD
    package, the in-memory overlay of a plain URDF (:func:`_um_served`),
    which needs no file written beside it."""
    if _cad_mode(ctx.pkg_dir) or _um["state"] is None:
        return _rebuilt_joints(ctx.pkg_dir, ctx.urdf_rel)
    return _um_served(_um["state"])


def _limits_before(ctx, body):
    """The ranges asked (:func:`decide_limits`), checked on the served URDF
    for both kinds of package before the way of saving is chosen: a range
    on a joint that has none is refused."""
    try:
        served = _served(ctx)
        decided = decide_limits(body.get("limits") or [], served,
                                bool(body.get("sweep")))
    except ValueError as e:
        raise refuse(str(e)) from e
    refusal = _joint_type_refusal(
        served,
        [d.key for d in decided
         if not d.values["continuous"] and d.values["type"] is None],
        has_range, "a range")
    if refusal is not None:
        raise refuse(refusal, 409)
    return decided


def _unsaved_or_refuse(ctx, no_row, changed_yaml, what):
    """The edits joints.yaml has no row for (:func:`_unsaved_joint_edits`);
    a request of which nothing could be saved is refused."""
    unsaved = _unsaved_joint_edits(ctx.pkg_dir, ctx.urdf_rel, no_row, what)
    if unsaved and not changed_yaml:
        raise refuse("; ".join(unsaved.values()), 409)
    return unsaved


def _save_rows(ctx, decided, write, what):
    """Write each decided change that is not missed with ``write(doc, row
    ref, decided)``; -> ``(written, no_row, unsaved)``, ``no_row`` the
    children missed or without a row."""
    linv = ctx.names.link_row_refs
    written, no_row, changed_yaml = [], [], False
    for d in decided:
        ky = None if d.missed else write(ctx.doc, linv.get(d.key, d.key), d)
        changed_yaml = changed_yaml or bool(ky)
        (written if ky else no_row).append(d)
    unsaved = _unsaved_or_refuse(ctx, [d.key for d in no_row],
                                 changed_yaml, what)
    return written, [d.key for d in no_row], unsaved


def _row_reply(route, unsaved, no_row):
    def reply(res):
        applied, missed = res.applied, res.missed + no_row
        print(f"[sw2robot.web] {route}: {len(applied)} applied, "
              f"{len(missed)} not matched")
        return {**res.reply(), "missed": missed,
                "not_saved": list(unsaved.values())}
    return reply


def _set_limits(ctx, body):
    # the range goes into joints.yaml, the package is rebuilt, and a joint
    # counts as applied when the rebuilt URDF has the range
    live = ctx.live
    written, no_row, unsaved = _save_rows(
        ctx, ctx.before, lambda doc, row, d: _set_joint_limit(
            doc, row, d.values["lower"], d.values["upper"],
            d.values["continuous"], live, d.values["type"]), "limits")
    return Save(
        _rows_label("limits", len(written)), "joint", [
            want_joint(d.key, d.key,
                       lambda j, v=d.values: _limit_in_joint(
                           j, v["lower"], v["upper"], v["continuous"]),
                       ctx.names.link_display)
            for d in written], _row_reply("set_limits", unsaved, no_row))


def _physics_before(ctx, body):
    """Checked on the served URDF before the way of saving is chosen, as
    /api/set_limits does."""
    from sw2robot.exporter.jointcfg import limit_problem
    for it in body.get("physics") or []:
        problem = limit_problem(effort=it.get("effort"),
                                velocity=it.get("velocity"))
        if problem is not None:
            raise refuse(f"{it.get('child')}: {problem}")
    refusal = _joint_type_refusal(
        _served(ctx),
        [it.get("child") for it in body.get("physics") or []],
        is_single_dof, "physics")
    if refusal is not None:
        raise refuse(refusal, 409)


def _set_physics(ctx, body):
    # effort/velocity + <dynamics>/<safety_controller>/<calibration> per
    # joint (matched by child).  Applied = in the rebuilt URDF.  Only the
    # fields sent are written: the row keeps the others itself.
    live = ctx.live
    try:
        written, no_row, unsaved = _save_rows(
            ctx, decide_physics(body.get("physics") or [], _served(ctx)),
            lambda doc, row, d: _set_joint_physics_yaml(
                doc, row, d.values["sent"], live), "physics")
    except SourceValueKept as e:
        # nothing of this request is saved
        raise refuse(str(e), 409) from e
    return Save(
        _rows_label("physics", len(written)), "joint", [
            want_joint(d.key, d.key,
                       lambda j, it=d.item: _physics_in_joint(j, it),
                       ctx.names.link_display)
            for d in written], _row_reply("set_physics", unsaved, no_row))


def _set_axis(ctx, body):
    # reverse one or more joints' + direction (axis negated, limits
    # swapped, mimic negated; frame kept).  joints: [<urdf joint name>,
    # ...].  Self-inverse.  Recorded as `flip_axis` in joints.yaml (with
    # that file's limits / mimic converted); a joint counts as flipped when
    # its rebuilt axis is the old one negated.
    joints = body.get("joints") or []
    with open(os.path.join(ctx.pkg_dir, ctx.urdf_rel),
              encoding="utf-8") as f:
        utxt = f.read()
    served = _rebuilt_joints(ctx.pkg_dir, ctx.urdf_rel)
    before = {jn: _axis_of(served[0].get(jn)) for jn in joints}
    unsaved = []
    try:
        ydoc = ctx.doc
        live = ctx.live
        for d in decide_axis(joints, served):
            if d.missed:
                continue
            try:
                _flip_in_package_yaml(ydoc, utxt, d.key, ctx.pkg_dir, live)
            except _UnsavedJointEdit as e:
                unsaved.append(str(e))
    except Exception as e:
        raise refuse(f"flip failed: {e}", 500) from e
    if unsaved:
        # refused, as a limit edit on such a joint is: nothing is written,
        # so the joints with a row are not flipped either
        raise refuse("; ".join(unsaved), 409)

    def reply(res):
        applied, missed = res.applied, res.missed
        print(f"[sw2robot.web] set_axis: {len(applied)} flipped, "
              f"{len(missed)} not matched")
        return {**res.reply(), "not_saved": []}
    return Save(
        _rows_label("flip axis", len(joints)), "joint",
        [want_joint_named(jn, jn, lambda j, jn=jn: _axis_reversed(
            before[jn], _axis_of(j))) for jn in joints], reply)


def _set_types(ctx, body):
    names = ctx.names
    linv = names.link_row_refs
    doc = ctx.doc
    applied, missed = [], []
    live = ctx.live
    mass_add, mass_remove = set(), set()
    for d in decide_types(body.get("changes") or []):
        c = linv.get(d.key, d.key)
        # match by CHILD only: in a spanning tree each link is a child
        # exactly once, and the URDF renames the root link to base_link
        # while the yaml keeps the component name -- so the parent is NOT a
        # reliable key
        row = None if d.missed else _row_by_child(doc, c, live)
        if row is not None:
            doc.set_type(row, d.values["type"])
            (mass_add if d.values["mass_only"] else mass_remove).add(c)
        (applied if row is not None else missed).append(d)
    if mass_add:
        _refuse_shapeless_with_collision(
            ctx.pkg_dir, ctx.urdf_rel, ctx.txt, mass_add, "mass_only")
    for name, (add, remove) in mass_only_lists(mass_add,
                                               mass_remove).items():
        if add or remove:
            doc.update_list(name, add=add, remove=remove)

    def answer(applied, missed):
        print(f"[sw2robot.web] set_types: {len(applied)} applied, "
              f"{len(missed)} not matched")
        served = _rebuilt_joints(ctx.pkg_dir, ctx.urdf_rel)
        return {"applied": type_reply(applied, served),
                "missed": type_reply(missed, served),
                **_joint_frames_reply(served[0])}
    if not applied:
        # nothing to save: answered without a rebuild
        raise Answer(answer(applied, missed))

    def reply(res):
        _invalidate_preview_parts()
        return answer([applied[i] for i in res.applied],
                      missed + [applied[i] for i in res.missed])
    return Save(
        _rows_label("joint type", len(applied)), "joint", [
            want_joint(i, d.key, _type_is(d.values["type"]),
                       names.link_display)
            for i, d in enumerate(applied)], reply)


def _set_mimic(ctx, body):
    # changes: [{child, master, multiplier, offset}] to link a follower
    # joint to a driver, or {child, clear: true} to unlink.  A change
    # counts as applied when the rebuilt URDF has it.
    changes = body.get("changes") or []
    txt = ctx.txt
    names = ctx.names
    linv = names.link_row_refs
    served = _rebuilt_joints(ctx.pkg_dir, ctx.urdf_rel)
    decided = decide_mimic(changes, served)
    # store each master by its joint key, which a later rename of the
    # master leaves alone (the build maps it to the URDF name); masters an
    # older editor stored by URDF name move over too
    jkeys = package_names(txt).stale_joint_displays()
    doc = ctx.doc
    _repoint_mimic_masters(doc, jkeys)
    live = ctx.live
    no_row, saved_any = [], False
    for d in decided:
        if d.missed:
            continue
        v = d.values
        try:
            ky = _set_mimic_yaml(doc, linv.get(d.key, d.key),
                                 jkeys.get(v["master"], v["master"]),
                                 v["multiplier"], v["offset"], v["clear"],
                                 live=live)
        except MimicRingError as e:
            # refused before the build, which would drop every mimic on
            # the ring; nothing of this request is saved
            raise Answer(e.reply(
                d.key,
                lambda k: str(shown_name(doc.data, "joint_names", k))),
                409) from e
        if ky:
            saved_any = True
        else:
            no_row.append(d.key)
    unsaved = _unsaved_or_refuse(ctx, no_row, saved_any, "mimic")
    # a master the request names by its key is checked by the name the
    # build emits for it
    jid_of = joint_ids_by_child(ctx.pkg_dir, ctx.urdf_rel, txt)
    by_id = {}
    for jn in served[0]:
        by_id.setdefault(names.joint_key(jn), jn)
    for c, jid in jid_of.items():
        j = served[1].get(c)
        by_id.setdefault(jid, j.get("name") if j is not None else jid)

    def emitted(master):
        return master if master in served[0] else by_id.get(master, master)
    wants = [want_joint(i, d.key, lambda j, v=d.values: _mimic_in_joint(
                 j, emitted(v["master"]), v["multiplier"], v["offset"],
                 v["clear"]), names.link_display)
             for i, d in enumerate(decided)
             if not d.missed and d.key not in no_row]

    def reply(res):
        applied = [decided[i].item for i in res.applied]
        missed = [d.item for i, d in enumerate(decided)
                  if i not in res.applied]
        print(f"[sw2robot.web] set_mimic: {len(applied)} applied, "
              f"{len(missed)} not matched")
        return {"applied": [c.get("child") for c in applied],
                "missed": [c.get("child") for c in missed],
                "reasons": {decided[i].key: r
                            for i, r in res.reasons.items()},
                "not_saved": list(unsaved.values())}
    return Save(_rows_label("mimic", len(changes) - len(no_row)), "joint",
                wants, reply)


def _redetect_couplings(ctx, body):
    # Re-run the AUTO closed-loop (four-bar) detection on the cached CAD
    # graph and MERGE the resulting <mimic> couplings into the existing
    # joints.yaml -- keeping the user's types/renames/base/limits.  A
    # re-extract reuses the config (directed path) and so never
    # re-detects; this is the non-destructive way to pick the couplings up
    # on a package built before the feature existed.
    from sw2robot.exporter import jointcfg as _jointcfg
    from sw2robot.exporter import model as _M
    from sw2robot.exporter.state import GraphState
    cfg = _jointcfg.loads(ctx.txt) or {}
    # detect on the AUTO tree, but rooted at the user's chosen base so the
    # joint names line up with their config
    graph = GraphState.load(os.path.join(ctx.pkg_dir, "graph.json"))
    comps, adjacency, _gnd = _M.from_graph(
        graph, exclude=sectioncfg.exclude_entries(cfg),
        expand=cfg.get("expand"), no_expand=cfg.get("no_expand"),
        pkg_dir=ctx.pkg_dir)
    base = _M.choose_base(comps, _gnd, cfg.get("base"), adjacency)
    joints = _M.build_tree(comps, adjacency, base,
                           motors=_M.actuator_names(cfg))
    by_name = {j.name: j for j in joints}
    doc = ctx.doc
    applied, missed, drivers = [], [], {}
    for j in joints:
        m = j.mimic
        if not (m and m.get("poly")):
            continue
        try:
            ky = _set_mimic_yaml(
                doc, j.child, m["joint"], m.get("multiplier", 1.0),
                m.get("offset", 0.0), False, poly=m.get("poly"))
        except MimicRingError:
            missed.append(j.child)    # the user's mimics already drive it
            continue
        # the follower's real swing (the loop constrains it)
        if j.lower is not None and j.upper is not None:
            _set_joint_limit(doc, j.child, j.lower, j.upper, False)
        drivers[m["joint"]] = True
        (applied if ky else missed).append(j.child)
    # the driver's travel is bounded by the four-bar toggle, not the
    # default +-pi -- push that limit too
    for dn in drivers:
        dj = by_name.get(dn)
        if dj is not None and dj.lower is not None \
                and dj.upper is not None:
            _set_joint_limit(doc, dj.child, dj.lower, dj.upper, False)
    if not applied:
        raise Answer({"detected": 0, "applied": [], "missed": missed})
    # each follower gets its mimic, each driver the range written; the
    # names are those of the edited text
    display = package_names(doc.text, ctx.pkg_dir).link_display
    wants = [want_joint(c, c, lambda j: j is not None
                        and j.find("mimic") is not None, display)
             for c in applied]
    for dn in drivers:
        dj = by_name.get(dn)
        if dj is not None and dj.lower is not None \
                and dj.upper is not None and dj.child not in applied:
            wants.append(want_joint(
                dj.child, dj.child,
                lambda j, lo=dj.lower, hi=dj.upper:
                _limit_in_joint(j, lo, hi, False), display))

    def reply(_res):
        print(f"[sw2robot.web] redetect_couplings: {len(applied)} "
              f"applied, {len(missed)} not matched")
        return {"detected": len(applied) + len(missed),
                "applied": applied, "missed": missed}
    return Save(f"re-detect mimic x{len(applied)}", "joint", wants, reply)


def _set_joint_reviewed(ctx, body):
    # acknowledge that one of the classifier's guesses has been looked at:
    # clears its attention badge without changing the model, so no rebuild
    # is needed.  Mirrors /api/set_mass_reviewed; stored as
    # `joint_reviewed:`.
    link = body.get("link")
    on = bool(body.get("reviewed", True))
    txt = ctx.txt
    # stored by the id of the link's parent joint (the browser sends the
    # link's display name), which neither a rename nor a re-root changes;
    # an entry an older editor wrote for the same joint (its child
    # component) is replaced
    jid_of = joint_ids_by_child(ctx.pkg_dir, ctx.urdf_rel, txt)
    jid = jid_of.get(link)
    if jid is None:
        # the component name instead of the display name
        inv = ctx.names.link_keys
        jid = next((v for d, v in jid_of.items()
                    if inv.get(d, d) == link), None)
    if jid is None:
        raise refuse(f"'{link}' has no parent joint")
    old = _joint_reviewed_ids(txt).get(jid, [])
    jrev = ctx.doc.update_list("joint_reviewed",
                               add=[jid] if on else (),
                               remove=[*old, jid])

    def reply(_res):
        print(f"[sw2robot.web] set_joint_reviewed: {jid} on={on}")
        return {"link": link, "joint": jid, "reviewed": on,
                "joint_reviewed": jrev}
    return Save(
        f"review joint {jid[:30]}", "review",
        [Want(jid, lambda b, a: set(),
              lambda _b, a: (jid in _joint_reviewed_ids(a.text)) == on,
              f"joint_reviewed: the saved list does not "
              f"{'hold' if on else 'drop'} '{jid}'")], reply)


def _rows_label(what, n):
    """The undo label of a joint edit of ``n`` rows, on both kinds of
    package."""
    return f"{what} x{n}"


def _sent_label(what, field):
    """``label(body)`` of a plain-URDF joint edit: ``_rows_label`` of the
    rows the body sends in ``field``."""
    return lambda b: _rows_label(what, len(b.get(field) or []))


JOINT_EDITS = with_requests({
    "set_limits": Edit(
        label=_sent_label("limits", "limits"),
        cad=_set_limits, before=_limits_before,
        urdf=(_um_set_limits, lambda b: (b.get("limits") or [],
                                         bool(b.get("sweep"))))),
    "set_physics": Edit(
        label=_sent_label("physics", "physics"),
        cad=_set_physics, before=_physics_before,
        urdf=(_um_set_physics, lambda b: (b.get("physics") or [],))),
    "set_axis": Edit(
        label=_sent_label("flip axis", "joints"),
        cad=_set_axis,
        urdf=(_um_set_axis, lambda b: (b.get("joints") or [],)),
        missing="{name}.joints.yaml not found -- a flip is kept there; "
                "re-extract this package once"),
    "set_types": Edit(
        label=_sent_label("joint type", "changes"),
        cad=_set_types,
        urdf=(_um_set_types, lambda b: (b.get("changes") or [],)),
        missing="{name}.joints.yaml not found -- this package predates "
                "config templates; re-extract it once"),
    "set_mimic": Edit(
        label=_sent_label("mimic", "changes"),
        cad=_set_mimic,
        urdf=(_um_set_mimic, lambda b: (b.get("changes") or [],)),
        missing="{name}.joints.yaml not found -- re-extract this package "
                "once"),
    "redetect_couplings": Edit(
        cad=_redetect_couplings,
        urdf="re-detect needs the CAD graph.json (re-extract this package "
             "once)",
        missing="joints.yaml / graph.json missing -- re-extract this "
                "package once",
        also_needs=("graph.json",), reads_body=False),
    "set_joint_reviewed": Edit(
        cad=_set_joint_reviewed,
        urdf="joint review is a CAD-mode concept",
        needs=lambda b: b.get("link"), needs_message="no package/link"),
}, JOINT_REQUESTS)


class JointRoutes:

    def _joint_config(self, write=False):
        """Read or replace the shared settings or the active configuration layer."""
        import yaml

        from sw2robot.exporter import jointcfg
        from sw2robot.exporter.ros_export import _atomic_write
        from sw2robot.exporter.state import GraphState

        def dump(mapping):
            return yaml.safe_dump(mapping, sort_keys=False, allow_unicode=True)

        try:
            body = None
            if write:
                body = json.loads(self.body_bytes())
                if not isinstance(body, dict):
                    raise ValueError("expected a JSON object")
            with _cad_config_lock:
                cls = type(self)
                pkg = cls.pkg_dir
                if not pkg or not cls.urdf_rel or not _cad_mode(pkg):
                    raise ValueError("joint configuration settings require an open CAD package")
                graph = GraphState.load(os.path.join(pkg, "graph.json"))
                path = Path(pkg) / (graph.robot_name + ".joints.yaml")
                original = path.read_bytes()
                revision = hashlib.sha256(os.fsencode(path) + b"\0" + original).hexdigest()
                txt = original.decode("utf-8").replace("\r\n", "\n")
                shared, sections = jointcfg.configuration_layers(_yaml_config(txt))
                shared_text, section_text = _split_configuration_block(txt)
                if _yaml_config(shared_text) != shared:
                    shared_text = dump(shared)
                if sections and (not section_text or not isinstance(
                    _configuration_nodes(section_text), yaml.MappingNode
                )):
                    section_text = dump({"configurations": sections})
                name = graph.configuration
                names = list(dict.fromkeys([*graph.configurations, *([name] if name else [])]))
                orphans = jointcfg.configuration_orphans(sections, graph)
                if write:
                    if body.pop("revision", revision) != revision:
                        return self._send_json({"error": "joint settings changed; reopen the editor"}, 409)
                    if set(body) == {"from", "to"}:
                        source, target = body["from"], body["to"]
                        if source not in orphans or target not in names or target in sections:
                            raise ValueError("choose a missing configuration and an unused destination")
                        section_text = _edit_configuration_yaml(section_text, source, None, rename=target)
                        sections[target] = sections.pop(source)
                    elif set(body) == {"configuration", "scope", "yaml"}:
                        if body["configuration"] != name:
                            raise ValueError("the active configuration changed")
                        if not isinstance(body["yaml"], str):
                            raise ValueError("expected YAML text")
                        if body["scope"] == "shared":
                            edited = _yaml_config(body["yaml"])
                            if "configurations" in edited:
                                raise ValueError("edit configuration sections separately")
                            shared = edited
                            shared_text = body["yaml"]
                        elif body["scope"] == "override" and name:
                            content = body["yaml"] if body["yaml"].strip() else None
                            node = _yaml_layout(content) if content else None
                            if node is not None and node.tag == "tag:yaml.org,2002:null":
                                content = None
                            section_text = _edit_configuration_yaml(
                                section_text, name, content, empty=node is None)
                            if content is not None:
                                candidate = shared_text.rstrip() + "\n\n" + section_text
                                _, candidate_sections = jointcfg.configuration_layers(
                                    _yaml_config(candidate))
                                edited = candidate_sections[name]
                                if "configurations" in edited:
                                    raise ValueError("edit configuration sections separately")
                                sections[name] = edited
                            else:
                                sections.pop(name, None)
                        else:
                            raise ValueError("choose shared or an active configuration override")
                    else:
                        raise ValueError("expected scope, configuration and YAML, or from and to")
                    updated = shared_text.rstrip() + "\n"
                    if sections:
                        updated += "\n" + section_text
                    if _yaml_config(updated) != {**shared, **(
                        {"configurations": sections} if sections else {}
                    )}:
                        raise ValueError("settings must be a single YAML mapping without document markers")
                    _atomic_write(path, updated.encode("utf-8"))

                    def restore():
                        _atomic_write(path, original)

                    try:
                        with _rollback_on_failure(restore, editor=self):
                            _rebuild_cad(pkg, config_path=str(path), check_geometry=False)
                    except BUILD_ERRORS as error:
                        try:
                            _rebuild_cad(pkg, config_path=str(path), check_geometry=False)
                        except BUILD_ERRORS as restore_error:
                            print(f"[sw2robot.web] restoring joint settings failed: {restore_error!r}")
                        raise ValueError(f"joint settings rebuild failed: {error}") from error
                    if updated != txt:
                        _invalidate_preview_parts()
                    _remember_snapshot(pkg, "joint configuration settings", txt)
                    revision = hashlib.sha256(os.fsencode(path) + b"\0"
                                              + updated.encode("utf-8")).hexdigest()
                override = sections.get(name, {})
                effective = jointcfg.merge_settings(shared, override)
                override_text = _configuration_yaml(section_text, name) if name in sections else ""
                return self._send_json({
                    "configuration": name, "configurations": names,
                    "revision": revision,
                    "orphans": jointcfg.configuration_orphans(sections, graph),
                    "sections": sorted(sections), "shared": shared, "override": override,
                    "effective": effective, "shared_yaml": shared_text,
                    "override_yaml": override_text,
                    "effective_yaml": dump(effective),
                })
        except (OSError, ValueError, yaml.YAMLError) as error:
            return self._send_json({"error": str(error)}, 400)

    def _get_auto_limits(self, path, query, cls):
        """GET /api/auto_limits"""
        # SUBPROCESS sweep (avoids the GIL convoy; see _run_auto_limits).
        # Started ASYNC so the page can poll /api/auto_limits/status for
        # per-joint progress while it runs (the sweep is in the child
        # process, so polling no longer thrashes its GIL).  One at a time.
        if not cls.pkg_dir:
            return self._send_json({"error": "no package open"}, 400)
        # parse + materialize BEFORE claiming the job, so a bad step/max
        # or a live-URDF write failure can't wedge the "running" flag
        # (no worker would start to clear it)
        try:
            step = float((query.get("step") or ["10"])[0])
            mx = float((query.get("max") or ["360"])[0])  # ±2π
            # backoff margins from the colliding edge: deg / mm
            margin_deg = float((query.get("margin_deg") or ["2"])[0])
            margin_mm = float((query.get("margin_mm") or ["2"])[0])
        except ValueError:
            return self._send_json({"error": "bad step/max/margin"}, 400)
        # URDF-input mode: sweep the live overlay (type edits included)
        try:
            pkg = cls.pkg_dir
            _, rel = _um_live_urdf(cls.pkg_dir, cls.urdf_rel)
        except BUILD_ERRORS as e:
            return self._send_json(
                {"error": f"could not prepare URDF: {e}"}, 500)
        with _limjob_lock:
            if _limjob["running"]:
                return self._send_json(
                    {"error": "a limit sweep is already running"}, 409)
            _limjob.update(running=True, log=[], error=None,
                           results=None, n=0, total=0, joint=None,
                           phase="loading", proc=None)
        if not _prog_start("limits", ["load model", "sweep joints"]):
            with _limjob_lock:
                _limjob.update(running=False)
            return self._send_json(
                {"error": "a job is already running"}, 409)
        _limjob_cancel.clear()

        # NB: must NOT be named `_job` -- that shadows the module-global
        # `_job` (the extraction job) across this whole method and breaks
        # the /api/extract* handlers with an UnboundLocalError.
        def _sweep_job():
            results, err = None, None
            try:
                results, err = _run_auto_limits(
                    pkg, rel, step, mx, margin_deg, margin_mm)
            except Exception as exc:
                # Thread boundary: no caller can recover the sweep or free either guard.
                results, err = None, f"{type(exc).__name__}: {exc}"
                logging.exception("Limit sweep failed")
            finally:
                cancelled = err == "__cancelled__"
                with _limjob_lock:
                    _limjob.update(results=results, error=None if cancelled else err,
                                   running=False, proc=None)
                _prog_finish(error=None if cancelled else err, cancelled=cancelled,
                             result={"results": results})

        try:
            threading.Thread(target=_sweep_job, daemon=True).start()
        except (RuntimeError, OSError) as e:
            # release the guard the never-started worker can't (see the
            # export /start handler for why)
            with _limjob_lock:
                _limjob.update(running=False)
            _prog_finish(error=f"{type(e).__name__}: {e}")
            return self._send_json(
                {"error": f"failed to start sweep: {e}"}, 500)
        return self._send_json({"started": True})

    def _get_auto_limits_cancel(self, path, query, cls):
        """GET /api/auto_limits/cancel"""
        # kill the sweep subprocess (no partial result -- user aborts)
        with _limjob_lock:
            running, proc = _limjob["running"], _limjob["proc"]
        if running:
            _limjob_cancel.set()
            if proc is not None:
                try:
                    proc.kill()
                except OSError:
                    pass
        return self._send_json({"cancelling": running})

    def _get_auto_limits_status(self, path, query, cls):
        """GET /api/auto_limits/status"""
        with _limjob_lock:
            return self._send_json(
                {"running": _limjob["running"], "n": _limjob["n"],
                 "total": _limjob["total"], "joint": _limjob["joint"],
                 "phase": _limjob["phase"], "error": _limjob["error"],
                 "results": _limjob["results"],
                 "done": not _limjob["running"]})

    def _post_set_limits(self, parsed):
        """POST /api/set_limits"""
        # CAD mode: the range goes into joints.yaml, the package is
        # rebuilt, and a joint counts as applied when the rebuilt URDF
        # has the range; URDF mode edits the overlay.
        cls = type(self)
        n = len(self.body_bytes())
        body = json.loads(self.body_bytes() or b"{}")
        limits = body.get("limits") or []
        if not cls.pkg_dir:
            return self._send_json({"error": "no package open"}, 400)
        if not _cad_mode(cls.pkg_dir):
            return self._um_reply(_um_set_limits, limits)
        name = os.path.splitext(os.path.basename(cls.urdf_rel))[0]
        yml = os.path.join(cls.pkg_dir, name + ".joints.yaml")
        if not os.path.exists(yml):
            return self._send_json(
                {"error": "joints.yaml not found"}, 400)
        with open(yml, encoding="utf-8") as f:
            txt = f.read()
        linv = package_names(txt, cls.pkg_dir).link_row_refs
        doc = _parse_doc(txt)
        changed_yaml = False
        parsed_limits = [(lm.get("child"),
                          float(lm.get("lower", 0.0)),
                          float(lm.get("upper", 0.0)),
                          bool(lm.get("continuous")))
                         for lm in limits]
        refusal = _joint_type_refusal(
            cls.pkg_dir, cls.urdf_rel,
            [c for c, _lo, _hi, cont in parsed_limits if not cont],
            ("revolute", "prismatic"), "a range")
        if refusal is not None:
            return self._send_json({"error": refusal}, 409)
        no_row = []
        live = _live_rows(cls.pkg_dir, txt)
        for child, lo, hi, cont in parsed_limits:
            ky = _set_joint_limit(doc, linv.get(child, child),
                                  lo, hi, cont, live)
            changed_yaml = changed_yaml or bool(ky)
            if not ky:
                no_row.append(child)
        unsaved = _unsaved_joint_edits(cls.pkg_dir, cls.urdf_rel,
                                       no_row, "limits")
        if unsaved and not changed_yaml:
            return self._send_json(
                {"error": "; ".join(unsaved.values())}, 409)
        if changed_yaml:
            err = _commit_and_build(
                cls.pkg_dir, yml, doc.text,
                f"limits x{len(parsed_limits) - len(no_row)}",
                cls.urdf_rel)
            if err is not None:
                return self._send_json(
                    {"error": f"rebuild failed, joints.yaml not "
                              f"changed: {err}"}, 500)
        _, by_child = _rebuilt_joints(cls.pkg_dir, cls.urdf_rel)
        applied, missed = [], []
        for child, lo, hi, cont in parsed_limits:
            ok = child not in no_row and _limit_in_joint(
                by_child.get(child), lo, hi, cont)
            (applied if ok else missed).append(child)
        print(f"[sw2robot.web] set_limits: {len(applied)} applied, "
              f"{len(missed)} not matched")
        if applied or changed_yaml:
            self._refresh_live_ros2_package()
        return self._send_json({"applied": applied, "missed": missed,
                                "not_saved": list(unsaved.values())})

    def _post_set_physics(self, parsed):
        """POST /api/set_physics"""
        # effort/velocity + <dynamics>/<safety_controller>/<calibration>
        # per joint (matched by child).  Payload carries the COMPLETE
        # desired physics; a null field clears it.  CAD mode saves it to
        # joints.yaml and rebuilds (applied = in the rebuilt URDF); URDF
        # mode edits the overlay (same split as /api/set_limits).
        cls = type(self)
        n = len(self.body_bytes())
        body = json.loads(self.body_bytes() or b"{}")
        items = body.get("physics") or []
        if not cls.pkg_dir:
            return self._send_json({"error": "no package open"}, 400)
        if not _cad_mode(cls.pkg_dir):
            return self._um_reply(_um_set_physics, items)
        name = os.path.splitext(os.path.basename(cls.urdf_rel))[0]
        yml = os.path.join(cls.pkg_dir, name + ".joints.yaml")
        if not os.path.exists(yml):
            return self._send_json(
                {"error": "joints.yaml not found"}, 400)
        with open(yml, encoding="utf-8") as f:
            txt = f.read()
        linv = package_names(txt, cls.pkg_dir).link_row_refs
        doc = _parse_doc(txt)
        changed_yaml = False
        refusal = _joint_type_refusal(
            cls.pkg_dir, cls.urdf_rel,
            [it.get("child") for it in items],
            ("revolute", "prismatic", "continuous"), "physics")
        if refusal is not None:
            return self._send_json({"error": refusal}, 409)
        no_row = []
        live = _live_rows(cls.pkg_dir, txt)
        for it in items:
            child = it.get("child")
            ky = _set_joint_physics_yaml(
                doc, linv.get(child, child), it, live)
            changed_yaml = changed_yaml or bool(ky)
            if not ky:
                no_row.append(child)
        unsaved = _unsaved_joint_edits(cls.pkg_dir, cls.urdf_rel,
                                       no_row, "physics")
        if unsaved and not changed_yaml:
            return self._send_json(
                {"error": "; ".join(unsaved.values())}, 409)
        if changed_yaml:
            err = _commit_and_build(
                cls.pkg_dir, yml, doc.text,
                f"physics x{len(items) - len(no_row)}", cls.urdf_rel)
            if err is not None:
                return self._send_json(
                    {"error": f"rebuild failed, joints.yaml not "
                              f"changed: {err}"}, 500)
        _, by_child = _rebuilt_joints(cls.pkg_dir, cls.urdf_rel)
        applied, missed = [], []
        for it in items:
            child = it.get("child")
            ok = child not in no_row and _physics_in_joint(
                by_child.get(child), it)
            (applied if ok else missed).append(child)
        print(f"[sw2robot.web] set_physics: {len(applied)} applied, "
              f"{len(missed)} not matched")
        if applied or changed_yaml:
            self._refresh_live_ros2_package()
        return self._send_json({
            "applied": applied, "missed": missed,
            "not_saved": list(unsaved.values()),
            "default_actuator_limits": self._diagnostics()["default_actuator_limits"],
        })

    def _post_set_axis(self, parsed):
        """POST /api/set_axis"""
        # reverse one or more joints' + direction (axis negated, limits
        # swapped, mimic negated; frame kept).  joints: [<urdf joint
        # name>, ...].  Self-inverse.  CAD mode records it as
        # `flip_axis` in joints.yaml (with that file's limits / mimic
        # converted) and rebuilds; a joint counts as flipped when its
        # rebuilt axis is the old one negated.
        cls = type(self)
        n = len(self.body_bytes())
        body = json.loads(self.body_bytes() or b"{}")
        names = body.get("joints") or []
        if not cls.pkg_dir:
            return self._send_json({"error": "no package open"}, 400)
        if not _cad_mode(cls.pkg_dir):
            return self._um_reply(_um_set_axis, names)
        pkg = os.path.splitext(os.path.basename(cls.urdf_rel))[0]
        yml = os.path.join(cls.pkg_dir, pkg + ".joints.yaml")
        if not os.path.exists(yml):
            return self._send_json(
                {"error": f"{pkg}.joints.yaml not found -- a flip "
                          f"is kept there; re-extract this package "
                          f"once"}, 400)
        with open(yml, encoding="utf-8") as f:
            ytxt = f.read()
        with open(os.path.join(cls.pkg_dir, cls.urdf_rel),
                  encoding="utf-8") as f:
            utxt = f.read()
        by_name, _ = _rebuilt_joints(cls.pkg_dir, cls.urdf_rel)
        before = {jn: _axis_of(by_name.get(jn)) for jn in names}
        unsaved = []
        try:
            ydoc = _parse_doc(ytxt)
            live = _live_rows(cls.pkg_dir, ytxt)
            for jn in names:
                try:
                    _flip_in_package_yaml(ydoc, utxt, jn,
                                          cls.pkg_dir, live)
                except _UnsavedJointEdit as e:
                    unsaved.append(str(e))
        except (ValueError, KeyError, OSError) as e:
            return self._send_json(
                {"error": f"flip failed: {e}"}, 500)
        if unsaved:
            # refused, as a limit edit on such a joint is: nothing
            # is written, so the joints with a row are not flipped
            # either
            return self._send_json({"error": "; ".join(unsaved)},
                                   409)
        if ydoc.text != ytxt:
            err = _commit_and_build(
                cls.pkg_dir, yml, ydoc.text,
                f"flip axis x{len(names)}", cls.urdf_rel)
            if err is not None:
                return self._send_json(
                    {"error": f"rebuild failed, joints.yaml not "
                              f"changed: {err}"}, 500)
        by_name, _ = _rebuilt_joints(cls.pkg_dir, cls.urdf_rel)
        applied, missed = [], []
        for jn in names:
            ok = _axis_reversed(before[jn],
                                _axis_of(by_name.get(jn)))
            (applied if ok else missed).append(jn)
        print(f"[sw2robot.web] set_axis: {len(applied)} flipped, "
              f"{len(missed)} not matched")
        if applied:
            self._refresh_live_ros2_package()
        return self._send_json({"applied": applied, "missed": missed,
                                "not_saved": []})

    def _post_set_types(self, parsed):
        """POST /api/set_types"""
        cls = type(self)
        n = len(self.body_bytes())
        body = json.loads(self.body_bytes() or b"{}")
        changes = body.get("changes") or []
        if not cls.pkg_dir:
            return self._send_json({"error": "no package open"}, 400)
        if not _cad_mode(cls.pkg_dir):
            return self._um_reply(_um_set_types, changes)
        name = os.path.splitext(os.path.basename(cls.urdf_rel))[0]
        yml = os.path.join(cls.pkg_dir, name + ".joints.yaml")
        if not os.path.exists(yml):
            return self._send_json(
                {"error": f"{name}.joints.yaml not found -- this "
                          f"package predates config templates; "
                          f"re-extract it once"}, 400)
        from .. import core
        with open(yml, encoding="utf-8") as f:
            txt = f.read()
        linv = package_names(txt, cls.pkg_dir).link_row_refs
        doc = _parse_doc(txt)
        applied, missed = [], []
        # "mass_only" is a front-end-only joint type: it maps to a fixed
        # joint PLUS the child component on the `mass_only:` list (weight
        # kept, geometry dropped).  Picking any real type clears it.
        accepted = (*core.JOINT_TYPES, "mass_only")
        live = _live_rows(cls.pkg_dir, txt)
        mass_add, mass_remove = set(), set()
        for ch in changes:
            c, t = ch.get("child"), ch.get("type")
            c = linv.get(c, c)
            if t not in accepted or not c:
                missed.append(ch)
                continue
            eff = "fixed" if t == "mass_only" else t
            # match by CHILD only: in a spanning tree each link is
            # a child exactly once, and the URDF renames the root
            # link to base_link while the yaml keeps the component
            # name -- so the parent is NOT a reliable key
            row = _row_by_child(doc, c, live)
            if row is not None:
                doc.set_type(row, eff)
                (mass_add if t == "mass_only" else mass_remove).add(c)
            (applied if row is not None else missed).append(ch)
        if mass_add:
            _refuse_shapeless_with_collision(
                cls.pkg_dir, cls.urdf_rel, txt, mass_add, "mass_only")
        if mass_add or mass_remove:
            doc.update_list("mass_only", add=sorted(mass_add),
                            remove=sorted(mass_remove))
        if mass_add:
            # as /api/set_mass_only: mass-only leaves frame-only
            doc.update_list("frame_only", remove=sorted(mass_add))
        txt = doc.text
        if applied:
            err = _commit_and_build(
                cls.pkg_dir, yml, txt, f"joint type x{len(applied)}",
                cls.urdf_rel)
            if err is not None:
                return self._send_json(
                    {"error": f"rebuild failed, joints.yaml not "
                              f"changed: {err}"}, 500)
            _invalidate_preview_parts()
        print(f"[sw2robot.web] set_types: {len(applied)} applied, "
              f"{len(missed)} not matched")
        # every joint's <origin> and <axis> in the rebuilt URDF: a
        # fixed <-> movable flip can move the child's frame (the build
        # aligns a moving joint's frame with its axis), and with it
        # the origins of the joints below; the editor moves the frame
        # in its live model from these
        by_name, _ = _rebuilt_joints(cls.pkg_dir, cls.urdf_rel)
        origins = {}
        for jn, j in by_name.items():
            o, ax = j.find("origin"), j.find("axis")
            origins[jn] = {
                "xyz": "0 0 0" if o is None else o.get("xyz", "0 0 0"),
                "rpy": "0 0 0" if o is None else o.get("rpy", "0 0 0"),
                "axis": None if ax is None else ax.get("xyz")}
        return self._send_json(
            {"applied": [c.get("name") for c in applied],
             "missed": [c.get("name") for c in missed],
             "origins": origins})

    def _post_set_mimic(self, parsed):
        """POST /api/set_mimic"""
        # changes: [{child, master, multiplier, offset}] to link a
        # follower joint to a driver, or {child, clear: true} to unlink.
        # CAD mode saves to joints.yaml and rebuilds; a change counts as
        # applied when the rebuilt URDF has it.
        cls = type(self)
        n = len(self.body_bytes())
        body = json.loads(self.body_bytes() or b"{}")
        changes = body.get("changes") or []
        if not cls.pkg_dir:
            return self._send_json({"error": "no package open"}, 400)
        if not _cad_mode(cls.pkg_dir):
            return self._um_reply(_um_set_mimic, changes)
        name = os.path.splitext(os.path.basename(cls.urdf_rel))[0]
        yml = os.path.join(cls.pkg_dir, name + ".joints.yaml")
        if not os.path.exists(yml):
            return self._send_json(
                {"error": f"{name}.joints.yaml not found -- re-extract "
                          f"this package once"}, 400)
        with open(yml, encoding="utf-8") as f:
            txt = f.read()
        linv = package_names(txt, cls.pkg_dir).link_row_refs
        # store each master by its joint key, which a later rename of
        # the master leaves alone (the build maps it to the URDF name);
        # masters an older editor stored by URDF name move over too
        from sw2robot.exporter.state import MULTI_DOF_URDF_JOINT_TYPES

        parsed_urdf = _parse_urdf(cls.pkg_dir, cls.urdf_rel)
        multi_dof = [j for j in (parsed_urdf or {}).get("joints", [])
                     if j["type"] in MULTI_DOF_URDF_JOINT_TYPES]
        multi_names = {j["name"] for j in multi_dof}
        multi_children = {j["child_link"] for j in multi_dof}
        jkeys = package_names(txt, cls.pkg_dir).stale_joint_displays()
        doc = _parse_doc(txt)
        n_old = _repoint_mimic_masters(doc, jkeys)
        live = _live_rows(cls.pkg_dir, txt)
        changed_yaml = bool(n_old)
        wanted = []            # (change, (master, mult, off, clear))
        no_row, saved_any = [], False
        for ch in changes:
            child = ch.get("child")
            master = ch.get("master")
            clear = bool(ch.get("clear"))
            if not child or (not clear and (
                not master or master in multi_names or child in multi_children
            )):
                wanted.append((ch, None))
                continue
            mult = float(ch.get("multiplier", 1.0))
            off = float(ch.get("offset", 0.0))
            ky = _set_mimic_yaml(doc, linv.get(child, child),
                                 jkeys.get(master, master), mult,
                                 off, clear, live=live)
            changed_yaml = changed_yaml or bool(ky)
            if ky:
                saved_any = True
            else:
                no_row.append(child)
            wanted.append((ch, (master, mult, off, clear)))
        unsaved = _unsaved_joint_edits(cls.pkg_dir, cls.urdf_rel,
                                       no_row, "mimic")
        if unsaved and not saved_any:
            return self._send_json(
                {"error": "; ".join(unsaved.values())}, 409)
        if changed_yaml:
            err = _commit_and_build(
                cls.pkg_dir, yml, doc.text,
                f"mimic x{len(changes) - len(no_row)}", cls.urdf_rel)
            if err is not None:
                return self._send_json(
                    {"error": f"rebuild failed, joints.yaml not "
                              f"changed: {err}"}, 500)
        _, by_child = _rebuilt_joints(cls.pkg_dir, cls.urdf_rel)
        applied, missed = [], []
        for ch, want in wanted:
            child = ch.get("child")
            ok = (want is not None and child not in no_row
                  and _mimic_in_joint(by_child.get(child), *want))
            (applied if ok else missed).append(ch)
        print(f"[sw2robot.web] set_mimic: {len(applied)} applied, "
              f"{len(missed)} not matched")
        if applied or changed_yaml:
            self._refresh_live_ros2_package()
        return self._send_json(
            {"applied": [c.get("child") for c in applied],
             "missed": [c.get("child") for c in missed],
             "not_saved": list(unsaved.values())})

    def _post_redetect_couplings(self, parsed):
        """POST /api/redetect_couplings"""
        # Re-run the AUTO closed-loop (four-bar) detection on the cached
        # CAD graph and MERGE the resulting <mimic> couplings into the
        # existing joints.yaml -- keeping the user's types/renames/base/
        # limits.  A re-extract reuses the config (directed path) and so
        # never re-detects; this is the non-destructive way to pick the
        # couplings up on a package built before the feature existed.
        cls = type(self)
        if not cls.pkg_dir:
            return self._send_json({"error": "no package open"}, 400)
        if not _cad_mode(cls.pkg_dir):
            return self._send_json(
                {"error": "re-detect needs the CAD graph.json "
                          "(re-extract this package once)"}, 400)
        name = os.path.splitext(os.path.basename(cls.urdf_rel))[0]
        yml = os.path.join(cls.pkg_dir, name + ".joints.yaml")
        gj = os.path.join(cls.pkg_dir, "graph.json")
        if not (os.path.exists(yml) and os.path.exists(gj)):
            return self._send_json(
                {"error": "joints.yaml / graph.json missing -- "
                          "re-extract this package once"}, 400)
        from sw2robot.exporter import model as _M
        from sw2robot.exporter.state import GraphState
        with open(yml, encoding="utf-8") as f:
            txt = f.read()
        cfg = _effective_joint_config(txt, cls.pkg_dir)
        # detect on the AUTO tree, but rooted at the user's chosen base
        # so the joint names line up with their config
        graph = GraphState.load(gj)
        base_held = []
        comps, adjacency, ground = _M.graph_with_joint_settings(
            graph, cfg, exclude=list(cfg.get("exclude") or []),
            base_held_out=base_held, pkg_dir=cls.pkg_dir, check_carried=True)
        _M.weld_configured_fasteners(comps, adjacency, cfg)
        base = _M.choose_base(comps, ground, cfg.get("base"), adjacency)
        if base_held:
            _M.attach_base_held_limits(adjacency, base, base_held, check=True)
        joints = _M.build_tree(comps, adjacency, base)
        by_name = {j.name: j for j in joints}
        doc = _parse_doc(txt)
        applied, missed, drivers = [], [], {}
        for j in joints:
            m = j.mimic
            if not (m and m.get("poly")):
                continue
            ky = _set_mimic_yaml(
                doc, j.child, m["joint"], m.get("multiplier", 1.0),
                m.get("offset", 0.0), False, poly=m.get("poly"))
            # the follower's real swing (the loop constrains it)
            if j.lower is not None and j.upper is not None:
                _set_joint_limit(doc, j.child, j.lower, j.upper,
                                 False)
            drivers[m["joint"]] = True
            (applied if ky else missed).append(j.child)
        # the driver's travel is bounded by the four-bar toggle, not the
        # default +-pi -- push that limit too
        for dn in drivers:
            dj = by_name.get(dn)
            if dj is not None and dj.lower is not None \
                    and dj.upper is not None:
                _set_joint_limit(doc, dj.child, dj.lower, dj.upper,
                                 False)
        txt = doc.text
        if not applied:
            return self._send_json({"detected": 0, "applied": [],
                                    "missed": missed})
        err = _commit_and_build(
            cls.pkg_dir, yml, txt, f"re-detect mimic x{len(applied)}",
            cls.urdf_rel)
        if err is not None:
            return self._send_json(
                {"error": f"rebuild failed, joints.yaml not "
                          f"changed: {err}"}, 500)
        print(f"[sw2robot.web] redetect_couplings: {len(applied)} "
              f"applied, {len(missed)} not matched")
        return self._send_json(
            {"detected": len(applied) + len(missed),
             "applied": applied, "missed": missed})

    def _post_set_joint_reviewed(self, parsed):
        """POST /api/set_joint_reviewed"""
        # acknowledge that one of the classifier's guesses has been
        # looked at: clears its attention badge without changing the
        # model, so no rebuild is needed.  Mirrors
        # /api/set_mass_reviewed; stored as `joint_reviewed:`.
        cls = type(self)
        n = len(self.body_bytes())
        body = json.loads(self.body_bytes() or b"{}")
        link = body.get("link")
        on = bool(body.get("reviewed", True))
        if not cls.pkg_dir or not link:
            return self._send_json({"error": "no package/link"}, 400)
        if not _cad_mode(cls.pkg_dir):
            return self._send_json(
                {"error": "joint review is a CAD-mode concept"}, 400)
        name = os.path.splitext(os.path.basename(cls.urdf_rel))[0]
        yml = os.path.join(cls.pkg_dir, name + ".joints.yaml")
        if not os.path.exists(yml):
            return self._send_json(
                {"error": "joints.yaml not found"}, 400)
        with open(yml, encoding="utf-8") as f:
            txt = f.read()
        # stored by the id of the link's parent joint (the browser
        # sends the link's display name), which neither a rename
        # nor a re-root changes; an entry an older editor wrote for
        # the same joint (its child component) is replaced
        jid_of = joint_ids_by_child(cls.pkg_dir, cls.urdf_rel, txt)
        jid = jid_of.get(link)
        if jid is None:
            # the component name instead of the display name
            inv = package_names(txt, cls.pkg_dir).link_keys
            jid = next((v for d, v in jid_of.items()
                        if inv.get(d, d) == link), None)
        if jid is None:
            return self._send_json(
                {"error": f"'{link}' has no parent joint"}, 400)
        old = _joint_reviewed_ids(txt).get(jid, [])
        doc = _parse_doc(txt)
        jrev = doc.update_list("joint_reviewed",
                               add=[jid] if on else (),
                               remove=[*old, jid])
        txt = doc.text
        _commit_yaml(cls.pkg_dir, yml, txt,
                     f"review joint {jid[:30]}", cls.urdf_rel)
        print(f"[sw2robot.web] set_joint_reviewed: {jid} on={on}")
        return self._send_json({"link": link, "joint": jid,
                                "reviewed": on,
                                "joint_reviewed": jrev})
