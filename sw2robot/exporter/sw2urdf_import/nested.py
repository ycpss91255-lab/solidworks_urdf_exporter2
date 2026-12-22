"""Reuse the SW2URDF annotation a sub-assembly or part carries itself (#18).

A module annotated once with the add-in -- in its own document, with its own
links, joints, coordinate systems and a ``mount_link`` datum -- is expanded
in place when a parent assembly is built, so the parent needs no annotation
of its own for it.  :func:`compose_nested_payloads` folds every such nested
annotation into the parent's parsed payload; the result is an ordinary
parsed payload whose component PIDs are absolute instance paths
(``"slider_group-1/platform-1"``) and whose coordinate system and axis names are
scoped by instance (``"wheel_frame <slider_group-1>"``), which
:func:`.bridge.reconstruct_sw2urdf_config_from_payload` already resolves
through each instance's world matrix.

Per annotated instance ``I``, from the shallowest to the deepest:

- the parent wins: when the composed payload already names a component
  strictly inside ``I``, ``I``'s own annotation is not used;
- every link and joint name of ``I``'s annotation is prefixed with ``I``'s
  sanitised instance path (``slider_group_1__wheel``), so repeated instances each
  get their own links and joints;
- a parent link naming ``I`` whole as its main component becomes ``I``'s root
  link (its name and joint win); otherwise ``I``'s root link hangs from the
  link holding ``I`` (or the root link) by a fixed ``<prefix>__mount_joint``
  at the mount datum: the root's own coordinate system, else the one named
  ``mount_link*`` in ``I``'s document.
"""

from __future__ import annotations

import copy
import re

from ..instance_tree import InstanceTree
from ..name_index import within as _within
from ._common import _SCOPED_COORDSYS_RE, _field, _warn
from .bridge import _nested_components, _payload_component_path
from .payload import parse_sw2urdf_payload

# Coordinate systems marking where a module attaches to its parent.
MOUNT_DATUM_RE = re.compile(r"^mount_link", re.IGNORECASE)

# The root link made for a parent that carries no annotation of its own.
SYNTHETIC_ROOT = "base_link"


def instance_prefix(instance_path):
    """Link/joint name prefix for an instance: ``module-1/slider-2`` ->
    ``module_1__slider_2``."""
    return "__".join(re.sub(r"[^0-9A-Za-z_]", "_", seg)
                     for seg in str(instance_path).split("/") if seg)


def _scoped(name, instance):
    """A child-document feature name, scoped by ``instance``."""
    text = str(name or "").strip()
    if not text:
        return None
    m = _SCOPED_COORDSYS_RE.match(text)
    if m:
        return f"{m.group(1)} <{instance}/{m.group(2).strip()}>"
    return f"{text} <{instance}>"


def _annotation_of(component, subassemblies, part_payloads):
    """``(parsed payload, pid_names, frames)`` of a component's own document,
    or None when it carries no SW2URDF annotation."""
    part_path = _field(component, "part_path")
    if not part_path:
        return None
    sub = (subassemblies or {}).get(part_path)
    if sub is not None:
        xml = _field(sub, "sw2urdf_config_xml")
        pid_names = _field(sub, "sw2urdf_pid_names", None) or {}
        frames = _field(sub, "coordinate_systems", None) or []
    else:
        xml = (part_payloads or {}).get(part_path)
        pid_names = {}
        frames = None
    if not xml:
        return None
    payload = parse_sw2urdf_payload(xml)
    if payload is None:
        _warn(f"the SW2URDF annotation of {part_path!r} could not be parsed; "
              "its instances are not expanded")
        return None
    return payload, pid_names, frames


def _mount_datum(root, frames, instance):
    """Scoped name of the frame ``instance``'s root link attaches at."""
    own = str(root.get("coordsys_name") or "").strip()
    if own:
        return _scoped(own, instance)
    names = [str(_field(cs, "name")) for cs in frames or []
             if MOUNT_DATUM_RE.match(str(_field(cs, "name") or ""))]
    if not names:
        _warn(f"instance {instance!r} has no mount datum (no root coordinate "
              "system, no 'mount_link*' frame); its root link is placed at "
              "the instance origin")
        return None
    if len(names) > 1:
        _warn(f"instance {instance!r} has several mount datums {names!r}; "
              f"attaching at {names[0]!r}")
    return _scoped(names[0], instance)


def compose_nested_payloads(payload, components, subassemblies=None,
                            part_payloads=None, part_coordinate_systems=None,
                            pid_names=None, deep_worlds=None):
    """Fold every nested component's own SW2URDF annotation into ``payload``.

    Parameters
    ----------
    payload : dict | None
        The parent's parsed payload, or None when the parent carries none.
    components : sequence
        Top-level components.
    subassemblies : mapping, optional
        ``{part_path: SubGraph}``; a sub-assembly's own annotation is its
        ``sw2urdf_config_xml`` (PIDs resolved by ``sw2urdf_pid_names``).
    part_payloads : mapping, optional
        ``{part_path: payload xml}`` of part documents' own annotations.
    part_coordinate_systems : mapping, optional
        ``{part_path: [CoordinateSystemState]}``, for a part's mount datum.
    pid_names : mapping, optional
        The parent's ``sw2urdf_pid_names``.
    deep_worlds : mapping, optional
        As-posed worlds of nested instances.

    Returns
    -------
    dict | None
        The composed payload (``payload`` unchanged when no nested
        annotation applies); None when there is neither.
    """
    if not part_payloads and not any(
        _field(sub, "sw2urdf_config_xml") for sub in (subassemblies or {}).values()
    ):
        return payload

    comp_by = _nested_components(InstanceTree({
        "components": components or [], "subassemblies": subassemblies or {},
        "deep_worlds": deep_worlds or {},
    }, pose_roots=False))
    found = []
    for path, comp in comp_by.items():
        ann = _annotation_of(comp, subassemblies, part_payloads)
        if ann is not None:
            found.append((path.count("/"), path, comp, ann))
    if not found:
        return payload
    found.sort(key=lambda item: item[0])

    synthetic = payload is None
    if synthetic:
        out = {"root": {"link_name": SYNTHETIC_ROOT, "components": [],
                        "main_component": None, "coordsys_name": None,
                        "inertial": None},
               "links": []}
    else:
        out = copy.deepcopy(payload)

    children_of = {}
    for path in comp_by:
        if "/" in path:
            children_of.setdefault(path.rsplit("/", 1)[0], []).append(path)

    def resolve(pid):
        path = _payload_component_path(pid, pid_names)
        while path and path not in comp_by and "/" in path:
            path = path.rsplit("/", 1)[0]
        return path

    def records():
        return [out["root"], *out["links"]]

    def held(rec):
        return [resolve(p) for p in rec.get("components") or []]

    def main_of(rec):
        main = rec.get("main_component")
        if main:
            return resolve(main)
        comps = held(rec)
        return comps[0] if comps else None

    def carve(ancestor, instance):
        """``ancestor``'s children, minus the branch holding ``instance``."""
        out_paths = []
        for child in children_of.get(ancestor, []):
            if child == instance:
                continue
            if _within(instance, child):
                out_paths.extend(carve(child, instance))
            else:
                out_paths.append(child)
        return out_paths

    expanded = []
    for _depth, inst, comp, (child, child_pids, frames) in found:
        if any(h != inst and _within(h, inst)
               for rec in records() for h in held(rec)):
            _warn(f"instance {inst!r}: the parent annotates parts inside it; "
                  "its own annotation is not used")
            continue
        if frames is None:
            frames = (part_coordinate_systems or {}).get(
                _field(comp, "part_path")) or []
        prefix = instance_prefix(inst)

        def absolute(pid, inst=inst, child_pids=child_pids):
            rel = _payload_component_path(pid, child_pids)
            return f"{inst}/{rel}" if rel else inst

        croot = child["root"]
        root_pids = [absolute(p) for p in croot.get("components") or []]
        root_main = (absolute(croot["main_component"])
                     if croot.get("main_component") else None)
        if not root_pids:
            root_pids = [inst]
        mount = _mount_datum(croot, frames, inst)

        holder = None
        for rec in records():
            if any(_within(inst, h) for h in held(rec)):
                holder = rec
                break
        renamed = {}
        if holder is not None and main_of(holder) == inst:
            # the parent's link IS this instance's root link
            holder["components"] = root_pids + [
                p for p in holder.get("components") or []
                if resolve(p) != inst]
            holder["main_component"] = root_main or root_pids[0]
            if holder is out["root"]:
                if not holder.get("coordsys_name"):
                    holder["coordsys_name"] = mount
            else:
                joint = holder.get("joint") or {}
                if not joint.get("coordsys_name") and not joint.get("axis_name"):
                    joint["coordsys_name"] = mount
                holder["joint"] = joint
            renamed[croot["link_name"]] = holder["link_name"]
            parent_name = None
        else:
            if holder is not None:
                kept = []
                for pid in holder.get("components") or []:
                    path = resolve(pid)
                    if path == inst:
                        continue
                    if _within(inst, path):
                        kept.extend(carve(path, inst))
                    else:
                        kept.append(pid)
                main = holder.get("main_component")
                if main and _within(inst, resolve(main)):
                    holder["main_component"] = kept[0] if kept else None
                holder["components"] = kept
                parent_name = holder["link_name"]
            else:
                parent_name = out["root"]["link_name"]
            root_name = f"{prefix}__{croot['link_name']}"
            renamed[croot["link_name"]] = root_name
            out["links"].append({
                "link_name": root_name,
                "parent_link_name": parent_name,
                "components": root_pids,
                "main_component": root_main,
                "joint": {"name": f"{prefix}__mount_joint", "type": "fixed",
                          "mount_instance": inst,
                          "axis_name": None, "coordsys_name": mount,
                          "origin_xyz": None, "origin_rpy": None,
                          "axis_xyz": None, "limit": None, "dynamics": None,
                          "mimic": None, "safety": None,
                          "calibration": None},
                "inertial": croot.get("inertial"),
            })

        for rec in child["links"]:
            renamed[rec["link_name"]] = f"{prefix}__{rec['link_name']}"
        for rec in child["links"]:
            joint = copy.deepcopy(rec.get("joint") or {})
            if joint.get("name"):
                joint["name"] = f"{prefix}__{joint['name']}"
            joint["coordsys_name"] = _scoped(joint.get("coordsys_name"), inst)
            joint["axis_name"] = _scoped(joint.get("axis_name"), inst)
            mimic = joint.get("mimic")
            if isinstance(mimic, dict) and mimic.get("joint"):
                mimic["joint"] = f"{prefix}__{mimic['joint']}"
            # the axis sign comes from this annotation, not from the pose of
            # this instance (see bridge: nested joints keep their sign)
            joint["nested_instance"] = inst
            out["links"].append({
                "link_name": renamed[rec["link_name"]],
                "parent_link_name": renamed.get(rec["parent_link_name"],
                                                rec["parent_link_name"]),
                "components": [absolute(p) for p in rec.get("components") or []],
                "main_component": (absolute(rec["main_component"])
                                   if rec.get("main_component") else None),
                "joint": joint,
                "inertial": rec.get("inertial"),
            })
        expanded.append(inst)

    if not expanded:
        return payload
    print(f"      SW2URDF config: reused the own annotation of "
          f"{len(expanded)} nested instance(s): " + ", ".join(expanded))

    if synthetic:
        taken = [h for rec in out["links"] for h in held(rec)]

        def cover(path):
            if any(_within(path, h) for h in taken):
                return []
            if not any(_within(h, path) for h in taken):
                return [path]
            return [p for c in children_of.get(path, []) for p in cover(c)]

        root_comps = [p for comp in components or []
                      for p in cover(str(_field(comp, "name")))]
        out["root"]["components"] = root_comps
        out["root"]["main_component"] = root_comps[0] if root_comps else None
    out["composed_instances"] = tuple(expanded)
    return out
