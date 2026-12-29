"""Replace explicitly mapped CAD occurrences with installed ROS 2 macros."""

from __future__ import annotations

import copy
import logging
import re
from contextlib import contextmanager
from dataclasses import dataclass, field
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
import yaml
from lxml import etree

from .geometry import (
    fmt_urdf_vec,
    set_urdf_origin,
    urdf_link_world_poses,
    urdf_origin_matrix,
)
from .joint_types import has_range
from .jointcfg import ConfigError, loads
from .linkref import link_key
from .model import (
    _subassembly_instances,
    _up_axis_matrix,
    build_model,
    occurrence_color,
    safe_name,
)
from .package_revision import (
    PACKAGE_NAME,
    _installed_urdf_dir,
    child_work_dir,
    diagnose_package_revision,
    package_xacro_entry,
)
from .pbr import part_identity
from .state import GraphState
from .subassembly_xacro import (
    _PREFIX,
    _XACRO,
    ASSEMBLY_MOUNT,
    PACKAGE_MOUNT_MARKER,
    PACKAGE_MOUNT_ROOT,
    PACKAGE_ROOT_POSE,
    _joint_link,
    package_axis_correction,
    package_native_axis,
)
from .sw2urdf_import.bridge import _payload_component_path
from .sw2urdf_import.nested import instance_prefix
from .sw2urdf_import.payload import parse_sw2urdf_payload

_LOG = logging.getLogger(__name__)


class PackageJointConfigError(ValueError):
    """A ROS 2 package's joint config could not be read."""


@contextmanager
def package_joint_config_errors(package, path):
    try:
        yield
    except (ConfigError, OSError, UnicodeError, yaml.YAMLError) as exc:
        mark = getattr(exc, "problem_mark", None)
        location = f" (line {mark.line + 1}, column {mark.column + 1})" if mark else ""
        detail = getattr(exc, "problem", None) or getattr(exc, "strerror", None)
        raise PackageJointConfigError(
            f"Cannot read joint config for ROS 2 package {package!r} "
            f"({Path(path).name}){location}: {detail or str(exc)}"
        ) from exc


def mapped_urdf_notice(display_name):
    return (f"This mapped ROS 2 export has no flattened URDF. Expand {display_name} "
            "in the sourced ROS workspace and resolve its package mesh paths before "
            "using it with MuJoCo or other URDF tools. "
            "Run the CAD checks on the original graph package.")


@dataclass
class PackageMount:
    package: str
    prefix: str
    boundary: str
    links: set[str]
    joints: set[str]
    references: dict[str, str]
    outgoing: dict[str, tuple[str, np.ndarray]] = field(default_factory=dict)
    native_axis: str | None = None
    entry: tuple[str, str] | None = None
    moving_origin: dict[str, str] | None = None
    root_pose: np.ndarray | None = None
    stub_from_cad: np.ndarray | None = None
    at_base: bool = False
    rgba: str | None = None


def read_package_config(pkg_dir, robot_name):
    path = Path(pkg_dir, f"{robot_name}.joints.yaml")
    if path.is_file():
        with path.open(encoding="utf-8-sig") as stream:
            config = loads(stream.read())
        if isinstance(config, dict):
            if "configurations" in config:
                from .jointcfg import for_graph

                graph = Path(pkg_dir, "graph.json")
                if graph.is_file():
                    return for_graph(config, GraphState.load(str(graph)))
            return config
    return {}


def package_instances(graph):
    return {name: path for path, matches in _subassembly_instances(graph).items()
            for name, _ in matches}


def _package_mount_stems(instance):
    legacy_stem = safe_name(instance_prefix(instance))
    stem = legacy_stem if instance.isascii() else safe_name(instance.replace("/", "__"))
    return stem, legacy_stem


def package_mount_settings(instance, spec):
    """Read both the shorthand and the expanded package mapping syntax."""
    stem, _ = _package_mount_stems(instance)
    default_prefix = stem + "_"
    if isinstance(spec, dict):
        return spec.get("package"), spec.get("prefix", default_prefix)
    return spec, default_prefix


def _mapped_package_entry(instance, spec):
    if not isinstance(spec, dict) or not ({"urdf_stem", "macro"} & spec.keys()):
        return None
    stem = spec.get("urdf_stem")
    if not isinstance(stem, str) or not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.-]*", stem):
        raise ValueError(f"packages: invalid urdf_stem for {instance!r}: {stem!r}")
    macro = spec.get("macro", re.sub(r"\W", "_", stem))
    if not isinstance(macro, str) or not re.fullmatch(r"[A-Za-z0-9_]+", macro):
        raise ValueError(f"packages: invalid macro for {instance!r}: {macro!r}")
    return f"{stem}.urdf.xacro", macro


def validated_package_mounts(instances, parent_package, packages):
    if not isinstance(packages, dict):
        raise ValueError("packages: expected a mapping from CAD instances to ROS packages")
    prefixes = set()
    entries = {}
    for instance, spec in packages.items():
        child_work_dir(".", spec)
        if instance not in instances:
            raise ValueError(f"packages: unknown subassembly instance {instance!r}")
        if any(other.startswith(instance + "/") for other in packages if other != instance):
            raise ValueError(f"packages: overlapping mappings beneath {instance!r}")
        package, prefix = package_mount_settings(instance, spec)
        if not isinstance(package, str) or not PACKAGE_NAME.fullmatch(package):
            raise ValueError(f"packages: invalid ROS package for {instance!r}: {package!r}")
        if package == parent_package:
            raise ValueError(f"packages: {instance!r} cannot include its parent package")
        if not isinstance(prefix, str) or not re.fullmatch(r"[a-zA-Z0-9_]*", prefix):
            raise ValueError(f"packages: invalid prefix for {instance!r}: {prefix!r}")
        if prefix in prefixes:
            raise ValueError(f"packages: duplicate prefix {prefix!r}")
        entry = _mapped_package_entry(instance, spec)
        if entry is not None and entries.setdefault(package, entry) != entry:
            raise ValueError(f"packages: conflicting xacro entries for {package!r}")
        prefixes.add(prefix)
        yield instance, package, prefix, entry


def _component_chain(graph, path):
    assembly = graph
    chain = []
    for segment in path.split("/"):
        if assembly is None:
            return None
        component = next((c for c in assembly.components if c.name == segment), None)
        if component is None:
            return None
        chain.append(component)
        assembly = graph.subassemblies.get(component.part_path)
    return chain


def _component_link(graph, path):
    """Resolve a captured occurrence path to its normal expanded link name."""
    chain = _component_chain(graph, path)
    return safe_name("__".join(c.link_name for c in chain)) if chain else None


def _mount_rgba(graph, instance):
    # Never infer assembly paint from a part's material, even when all the
    # visible parts happen to be the same colour.
    chain = _component_chain(graph, instance)
    if not chain:
        return None
    path = chain[0].name
    color = chain[0].color
    for part in chain[1:]:
        path += "/" + part.name
        color = occurrence_color(color, graph.deep_colors, path, part)
    if color is None:
        return None
    if len(color) != 4 or not all(0 <= v <= 1 for v in color):
        raise ValueError(f"packages: invalid RGBA for {instance!r}")
    return fmt_urdf_vec(color)


def _mate_owners(graph, instance):
    """Index inner mate owners by the external CAD occurrence path."""
    components = instance.split("/")
    assembly = graph
    scope = ""
    targets = {}
    for occurrence in components:
        for edge in assembly.edges:
            if occurrence not in (edge.a, edge.b):
                continue
            other = edge.b if edge.a == occurrence else edge.a
            external_occurrence = scope + other
            for mate in edge.mates or ():
                owners = [p if p.startswith(scope) else scope + p
                          for p in mate.owners or () if p]
                internal = [p for p in owners if p.startswith(instance + "/")]
                if not internal:
                    continue
                external = [p for p in owners if p.startswith(external_occurrence + "/")]
                for endpoint in external or [external_occurrence]:
                    # The other endpoint may itself have been collapsed.
                    while endpoint.startswith(external_occurrence):
                        targets.setdefault(endpoint, set()).update(internal)
                        if endpoint == external_occurrence:
                            break
                        endpoint = endpoint.rsplit("/", 1)[0]
        scope += occurrence + "/"
        part = next(c for c in assembly.components if c.name == occurrence)
        assembly = graph.subassemblies.get(part.part_path)
    return targets


def _installed_link_frames(package, mapped_entry, *, need_links):
    """Read the packaged URDF at the same zero pose used by its module."""
    directory = _installed_urdf_dir(package)
    if directory is None:
        return None
    try:
        if mapped_entry is None:
            entry = package_xacro_entry(directory, package)
            if entry is None:
                return None
            path, macro = entry
            if macro is None:
                macro = etree.parse(str(path)).find(_XACRO + "macro")
        else:
            filename, name = mapped_entry
            path = directory / filename
            macro = etree.parse(str(path)).find(f"{_XACRO}macro[@name='{name}']")
        if macro is None:
            return None
        native_axis = package_native_axis(macro, package)
        mounted = macro.find(f"{_XACRO}if[@value='{ASSEMBLY_MOUNT}']")
        scope = mounted if mounted is not None else macro
        connector = next(joint for joint in scope.findall("joint")
                         if _joint_link(joint, "parent") in ("${parent}", "${parent_link}"))
        child = _joint_link(connector, "child")
        if child is None:
            return None
        base = child.removeprefix(_PREFIX)
        prop = macro.find(f"{_XACRO}property[@name='{PACKAGE_ROOT_POSE}']")
        root_pose = None
        if prop is not None:
            values = prop.get("value", "").split()
            root_pose = urdf_origin_matrix(etree.Element(
                "origin", xyz=" ".join(values[:3]), rpy=" ".join(values[3:])))
        root_only = base, {}, {}, native_axis, root_pose, {}
        if not need_links:
            return root_only
        candidates = sorted(directory.glob("*.urdf"))
        stem = package if path.name.endswith(".module.xacro") else path.name.removesuffix(".urdf.xacro")
        standard = directory / f"{stem}.urdf"
        if standard in candidates:
            candidates = [standard]
        parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
        if len(candidates) == 1:
            robot = ET.parse(candidates[0], parser=parser).getroot()
        elif not candidates:
            robot = _installed_composed_robot(path, parser)
            if robot is None:
                return root_only
        else:
            return root_only
        poses = urdf_link_world_poses(robot)
        if mounted is not None and "world" in poses:
            # The standalone URDF calls the assembly frame world.
            poses[base] = poses.pop("world")
        if base not in poses:
            return root_only
    except (OSError, StopIteration, ET.ParseError, etree.XMLSyntaxError):
        return None
    folded = {}
    for link in robot.findall("link"):
        for block in link:
            if block.tag in ("visual", "collision"):
                name = part_identity(block).get("part")
                if name:
                    folded.setdefault(name, set()).add(link.get("name"))
    outputs = {link_key(link): link.get("name") for link in robot.findall("link")}
    return base, poses, folded, native_axis, root_pose, outputs


def _installed_composed_robot(path, parser):
    if path.name.endswith(".module.xacro"):
        candidates = sorted(path.parent.glob("*.display.xacro"))
    else:
        stem = path.name.removesuffix(".urdf.xacro")
        candidates = [path.with_name(f"{stem}_control.urdf.xacro")]
    if len(candidates) != 1 or not candidates[0].is_file():
        return None
    try:
        from xacro import XacroException, process_file
    except ImportError:
        return None
    try:
        return ET.fromstring(process_file(str(candidates[0])).toxml(), parser=parser)
    except XacroException:
        return None


def _annotation_assignments(sub, base):
    if sub is None or not sub.sw2urdf_config_xml:
        return {}
    annotation = parse_sw2urdf_payload(sub.sw2urdf_config_xml)
    if not annotation:
        return {}
    assignments = {}
    for entry in (annotation["root"], *annotation["links"]):
        link = base if entry is annotation["root"] else safe_name(entry["link_name"])
        components = entry["components"] or []
        main = entry.get("main_component") or (components[0] if components else None)
        for pid in components:
            owner = _payload_component_path(pid, sub.sw2urdf_pid_names)
            if owner:
                assignments[owner] = link, pid != main
    return assignments


def _owning_link(graph, owner, instance, base, poses, folded, assignments, outputs=None):
    local = owner.removeprefix(instance + "/")
    ancestor = local
    while ancestor and ancestor not in assignments:
        ancestor = ancestor.rpartition("/")[0]
    if ancestor:
        target, member = assignments[ancestor]
        is_folded = member or ancestor != local
    else:
        native = _component_link(graph, owner)
        namespace = _component_link(graph, instance)
        target = native.removeprefix(namespace + "__") if native and namespace else None
        is_folded = False
    # A child can rename a CAD member, including a case-only collision.
    # Its stamped key identifies the actual installed link unambiguously.
    target = (outputs or {}).get(target, target)
    if target not in poses:
        containing = folded.get(target, set())
        if len(containing) == 1:
            target, = containing
        elif not containing and target and target.lower() in poses:
            return target.lower(), is_folded
        elif len(poses) == 1:
            target = base
        else:
            return None, False
        is_folded = True
    return target, is_folded


def _flat_joint_parents(graph, instance, config):
    """Use the flat build's tree to resolve an outside part with competing mates."""
    ancestors = [instance]
    while "/" in ancestors[-1]:
        ancestors.append(ancestors[-1].rsplit("/", 1)[0])
    model = build_model(graph, config=config, force_expand=ancestors)
    occurrences = {component.link_name: component.name for component in model.components}
    return {occurrences[joint.child]: occurrences[joint.parent] for joint in model.joints
            if joint.child in occurrences and joint.parent in occurrences}


def _outgoing_package_mates(graph, path, instance, package, joints, names, config, entry):
    targets = _mate_owners(graph, instance)
    output_endpoints = {}
    for endpoint in targets:
        output_name = (names.get(endpoint) if names is not None
                       else _component_link(graph, endpoint))
        if output_name:
            output_endpoints.setdefault(output_name, set()).add(endpoint)
    mates = []
    for joint in joints:
        child = _joint_link(joint, "child")
        endpoints = output_endpoints.get(child)
        if endpoints:
            mates.append((joint, endpoints))
        elif targets and not joint.get("name", "").startswith("dummy_joint"):
            _LOG.warning("packages: cannot match outgoing child %r to a CAD mate for %r; "
                         "using the package root", child, instance)
    frames = _installed_link_frames(package, entry, need_links=bool(mates))
    base, poses, folded, native_axis, root_pose, outputs = frames or (None, {}, {}, None, None, {})
    if not poses:
        if mates:
            _LOG.warning("packages: cannot read link frames for %r; using its root for mates to %r",
                         package, instance)
        return base, {}, native_axis, root_pose
    assignments = _annotation_assignments(graph.subassemblies.get(path), base)
    outgoing = {}
    flat_parents = None
    for joint, endpoints in mates:
        owners = set().union(*(targets[endpoint] for endpoint in endpoints))
        resolved = {owner: _owning_link(graph, owner, instance, base, poses, folded, assignments, outputs)
                    for owner in sorted(owners)}
        links = {target for target, _ in resolved.values()}
        if len(links) != 1:
            if flat_parents is None:
                flat_parents = _flat_joint_parents(graph, instance, config)
            selected = {flat_parents.get(endpoint) for endpoint in endpoints} & owners
            if len(selected) == 1:
                owner, = selected
                resolved = {owner: resolved[owner]}
                links = {resolved[owner][0]}
        if len(links) != 1 or None in links:
            _LOG.warning("packages: cannot resolve mate owners %s to one link in %r; using root %r",
                         ", ".join(resolved), package, base)
            continue
        target, = links
        for owner, (_, is_folded) in resolved.items():
            if is_folded:
                _LOG.warning("packages: mate owner %r is folded in %r; using link %r",
                             owner, package, target)
        if target != base:
            outgoing[joint.get("name")] = (target, np.linalg.solve(poses[target], poses[base]))
    return base, outgoing, native_axis, root_pose


def extract_package_mounts(root, pkg_dir, parent_package, packages,
                           occurrence_links=None, config=None):
    """Leave a geometry-free attachment stub until the parent frames are baked."""
    if not isinstance(packages, dict):
        raise ValueError("packages: expected a mapping from CAD instances to ROS packages")
    if not packages:
        return []
    graph = GraphState.load(Path(pkg_dir, "graph.json"))
    instances = package_instances(graph)
    mounts = []
    settings = list(validated_package_mounts(instances, parent_package, packages))
    entries = {package: entry for _, package, _, entry in settings if entry is not None}
    for instance, package, prefix, _ in settings:
        stem, legacy_stem = _package_mount_stems(instance)
        links = {link.get("name"): link for link in root.findall("link")}
        joints = root.findall("joint")
        namespace = stem + "__"
        members = {name for name in links if name.startswith(namespace)}
        if stem != legacy_stem and stem not in links and not members:
            # Nested SW2URDF annotations can use the older ASCII-only namespace.
            stem = legacy_stem
            namespace = stem + "__"
            members = {name for name in links if name.startswith(namespace)}
        # Parent-generated datum ports stay with the parent and follow the imported link.
        members.difference_update(
            _joint_link(joint, "child") for joint in joints
            if joint.get("name", "").startswith("dummy_joint"))
        if stem in links:
            members.add(stem)
        boundary = [joint for joint in joints if _joint_link(joint, "child") in members
                    and _joint_link(joint, "parent") not in members]
        if len(boundary) != 1 or not (boundary[0].get("type") == "fixed" or has_range(boundary[0].get("type"))):
            raise ValueError(
                f"packages: {instance!r} needs one fixed, prismatic or revolute attachment in the parent")
        attachment = boundary[0]
        child = _joint_link(attachment, "child")
        references = {name: prefix + name.removeprefix(namespace) for name in members}
        outgoing = {}
        native_axis = None
        # Expanded SW2URDF links already attach at their authored base datum.
        at_base = child != stem or len(members) > 1
        root_pose = None
        stub_from_cad = None
        authored_mount = attachment.get("name") == namespace + "mount_joint"
        if not authored_mount:
            base = None
            if child == stem and len(members) == 1:
                external = [joint for joint in joints if _joint_link(joint, "parent") == child]
                base, outgoing, native_axis, root_pose = _outgoing_package_mates(
                    graph, instances[instance], instance, package, external,
                    occurrence_links, config or {}, entries.get(package))
                if root_pose is not None:
                    # An authored stub frame can differ from the CAD occurrence.
                    # Capture its mesh transform before clearing the placeholder.
                    visual = links[child].find("visual")
                    if visual is not None:
                        stub_from_cad = urdf_origin_matrix(visual.find("origin"))
            references[child] = prefix + (base or "base_link")
        installed_targets = set(references.values()) | {prefix + link for link, _ in outgoing.values()}
        moving = attachment.get("type") != "fixed"
        retained = links.keys() - members
        if moving:
            retained.add(child)
        if installed_targets & retained:
            raise ValueError(f"packages: prefix {prefix!r} collides with a parent link")
        internal_joints = {
            joint.get("name"): joint for joint in joints
            if _joint_link(joint, "child") in members and joint is not attachment
        }
        moving_origin = None
        if moving:
            # Keep the same frame a fixed attachment would use. Dedicated
            # mount joints already use the authored datum. Otherwise the
            # visual locates the occurrence or expanded root part at the pivot.
            moving_origin = {}
            if not authored_mount:
                visual = links[child].find("visual")
                if visual is None:
                    _LOG.warning("packages: no occurrence visual for %r; mounting at the joint frame",
                                 instance)
                elif (origin := visual.find("origin")) is not None:
                    moving_origin = dict(origin.attrib)
            references.pop(child)
        references.update({name: prefix + name.removeprefix(namespace)
                           for name in internal_joints})
        visible = any(links[name].find("visual") is not None for name in members)
        rgba = _mount_rgba(graph, instance) if visible else None
        for name in members:
            links[name].clear()
            links[name].set("name", name)
        diagnose_package_revision(
            graph, instances[instance], instance, package,
            work_dir=child_work_dir(pkg_dir, packages[instance]),
        )
        mounts.append(PackageMount(package, prefix, attachment.get("name"),
                                   members, set(internal_joints), references, outgoing, native_axis,
                                   entries.get(package), moving_origin=moving_origin,
                                   root_pose=root_pose, stub_from_cad=stub_from_cad, at_base=at_base,
                                   rgba=rgba))
    return mounts


def check_package_loop_closures(closures, mounts):
    """Parent runtime IK can only solve constraints on parent-owned geometry."""
    if not closures or not closures.get("closures"):
        return
    referenced = set(closures.get("independent", ())) | set(closures.get("dependent", ()))
    for closure in closures["closures"]:
        referenced.update((closure.get("link_a"), closure.get("link_b")))
    imported = set()
    for mount in mounts:
        imported.update(mount.references)
        if mount.moving_origin is None:
            imported.add(mount.boundary)
    conflicts = sorted(referenced & imported)
    if conflicts:
        names = ", ".join(conflicts)
        raise ValueError(f"loop_closures: parent constraints reference imported links or joints: {names}")


def _mount_up_axis(joint, up_axis, cad_root):
    if up_axis is None:
        return "native"
    return up_axis if cad_root and _joint_link(joint, "child") == _PREFIX + cad_root else "y"


def _move_joint(joint, pose):
    # set_urdf_origin otherwise creates a stdlib element in an lxml tree.
    if joint.find("origin") is None:
        joint.insert(0, etree.Element("origin"))
    set_urdf_origin(joint, pose)


def retarget_package_mates(xacro_root, mounts, up_axis=None, cad_root=None):
    """Move the outgoing joint frames before any joints become macro calls."""
    robot = xacro_root.find(_XACRO + "macro")
    joints = {joint.get("name"): joint for joint in robot.findall("joint")}
    for mount in mounts:
        if not mount.outgoing and mount.root_pose is None:
            continue
        boundary = joints[_PREFIX + mount.boundary]
        mount_axis = _mount_up_axis(boundary, up_axis, cad_root)
        correction = (package_axis_correction(mount.native_axis, mount_axis)
                      if mount.native_axis and mount_axis != "native" else np.eye(4))
        package_from_parent = correction.T
        offset = None
        if mount.root_pose is not None:
            # Move the connector from the CAD instance to the child root.
            # Parent-owned descendants must stay in their original CAD poses.
            stub_from_cad = mount.stub_from_cad
            if stub_from_cad is None:
                axis = mount.native_axis if mount_axis == "native" else mount_axis
                stub_from_cad = _up_axis_matrix(axis).T
            offset = stub_from_cad @ mount.root_pose @ correction.T
        if mount.moving_origin is not None:
            # The pivot stays in the parent. Only the fixed connector to the
            # imported root moves, so other descendants keep their frames.
            if offset is None:
                offset = urdf_origin_matrix(ET.Element("origin", mount.moving_origin))
            else:
                connector = ET.Element("joint")
                set_urdf_origin(connector, offset)
                mount.moving_origin = dict(connector.find("origin").attrib)
            package_from_parent = correction.T @ np.linalg.inv(offset)
        elif offset is not None and not np.allclose(offset, np.eye(4), atol=1e-12, rtol=0):
            _move_joint(boundary, urdf_origin_matrix(boundary.find("origin")) @ offset)
            inverse = np.linalg.inv(offset)
            stub = _joint_link(boundary, "child")
            for joint in joints.values():
                if _joint_link(joint, "parent") == stub:
                    _move_joint(joint, inverse @ urdf_origin_matrix(joint.find("origin")))
        for name, (target, transform) in mount.outgoing.items():
            joint = joints[_PREFIX + name]
            joint.find("parent").set("link", _PREFIX + mount.prefix + target)
            _move_joint(joint, transform @ package_from_parent @ urdf_origin_matrix(joint.find("origin")))


def _color_warning(parent, package, condition):
    warn = etree.SubElement(parent, _XACRO + "if", value=condition)
    warn.text = "${xacro.warning('Rebuild " + package + " for instance colour; keeping child materials')}"


def compose_package_mounts(xacro_root, mounts, up_axis=None, cad_root=None):
    robot = xacro_root.find(_XACRO + "macro")
    namespaces = {mount.package: f"sw2robot_import_{mount.package}" for mount in mounts}
    mapped_entries = {mount.package: mount.entry for mount in mounts if mount.entry is not None}
    entries = {}
    adapters = []
    unsourced = set()
    color_packages = set()
    for package, namespace in reversed(namespaces.items()):
        entry = mapped_entries.get(package)
        if entry is None and (directory := _installed_urdf_dir(package)) is not None:
            installed = package_xacro_entry(directory, package)
            if installed is not None:
                path, macro = installed
                entry = path.name, macro.get("name") if macro is not None else None
                if macro is not None and "sw2robot_rgba:=" in macro.get("params", ""):
                    color_packages.add(package)
        if entry is None:
            filename = f"{namespace}.xacro"
            unsourced.add(package)
            color_packages.add(package)
            adapters.append((filename, _unsourced_mount_adapter(xacro_root, package)))
            macro_name = "mount"
        else:
            filename, macro_name = entry
            filename = f"$(find {package})/urdf/{filename}"
        name = macro_name or f"{package}_module"
        entries[package] = f"{namespace}.{name}", macro_name is not None
        xacro_root.insert(0, etree.Element(_XACRO + "include", filename=filename, ns=namespace))
        if package in mapped_entries:
            # Keep the explicitly configured include in the main file, even
            # when the package is unavailable until expansion.
            color_packages.add(package)
            wrapper = namespace + "_mount"
            dispatch = etree.SubElement(xacro_root, _XACRO + "macro", name=wrapper,
                                        params="parent_link prefix mount_joint up_axis xyz rpy sw2robot_rgba")
            _dispatch_color(dispatch, dispatch, package, namespace, name,
                            parent_link="${parent_link}", up_axis="${up_axis}")
            entries[package] = wrapper, True
    references = {}
    for mount in mounts:
        joint = robot.find(f"joint[@name='{_PREFIX}{mount.boundary}']")
        parent = _joint_link(joint, "parent")
        prefix = _PREFIX + mount.prefix
        origin = joint.find("origin")
        axis = _mount_up_axis(joint, up_axis, cad_root)
        if mount.moving_origin is not None:
            parent = _joint_link(joint, "child")
            origin = etree.Element("origin", mount.moving_origin)
        pose = origin.attrib if origin is not None else {}
        macro_name, modern = entries[mount.package]
        if mount.rgba and mount.package not in color_packages:
            _LOG.warning("packages: %s lacks instance colour support; keeping child materials "
                         "for %r. Rebuild the child package.", mount.package, mount.prefix)
        elif mount.package not in color_packages:
            # An enclosing assembly can still supply paint at expansion time.
            _color_warning(robot, mount.package, "${bool(sw2robot_rgba)}")
        if modern:
            call = etree.Element(
                _XACRO + macro_name,
                parent_link=parent, prefix=prefix, mount_joint="2" if mount.at_base else "1",
                up_axis=axis,
                xyz=pose.get("xyz", "0 0 0"), rpy=pose.get("rpy", "0 0 0"))
            if mount.package in color_packages:
                call.set("sw2robot_rgba", "${sw2robot_rgba or " + repr(mount.rgba or "") + "}")
        else:
            call = etree.Element(
                _XACRO + macro_name, parent=parent, prefix=prefix)
            call.append(copy.deepcopy(origin) if origin is not None else etree.Element("origin"))
            robot.insert(robot.index(joint), etree.Element(
                _XACRO + "property", name="sw2robot_mount_up_axis", value=axis))
        if mount.moving_origin is None:
            robot.replace(joint, call)
        else:
            joint.addnext(call)
        for element in list(robot):
            if not isinstance(element.tag, str):
                continue
            name = element.get("name", "").removeprefix(_PREFIX)
            reference = element.get("reference", "").removeprefix(_PREFIX)
            if ((element.tag == "link" and name in mount.links and element.get("name") != parent)
                    or (element.tag == "joint" and name in mount.joints)
                    or (element.tag == "gazebo" and reference in mount.links)):
                robot.remove(element)
        for old, new in mount.references.items():
            if mount.package in unsourced and not mount.at_base and old in mount.links:
                # Resolve the assembly frame from the included package, retaining
                # the historical base_link fallback for older macros.
                new = mount.prefix + "${" + namespaces[mount.package] + "." + PACKAGE_MOUNT_ROOT + "}"
            references[_PREFIX + old] = _PREFIX + new
    for element in robot.iter():
        for attribute in ("link", "joint", "reference", "parent", "parent_link"):
            value = element.get(attribute)
            if value in references:
                element.set(attribute, references[value])
    return adapters


def _dispatch_color(body, warning_scope, package, namespace, name, **args):
    # A wrapper can include a generated robot without accepting its optional
    # parameter. Only forward colour to the advertised macro.
    supports_color = f"{namespace}.get('sw2robot_mount_color', '') == {name!r}"
    _color_warning(warning_scope, package, "${bool(sw2robot_rgba) and not (" + supports_color + ")}")
    for tag in ("if", "unless"):
        branch = etree.SubElement(body, _XACRO + tag, value="${" + supports_color + "}")
        child = etree.SubElement(branch, _XACRO + f"{namespace}.{name}", **args,
                                 prefix="${prefix}", mount_joint="${mount_joint}", xyz="${xyz}", rpy="${rpy}")
        if tag == "if":
            child.set("sw2robot_rgba", "${sw2robot_rgba}")


def _unsourced_mount_adapter(xacro_root, package):
    # The parent always uses the modern call shape, including when reframing
    # a mount at its own root. A legacy module can replace the shim inside
    # this adapter's namespace while keeping its original block interface.
    adapter = etree.Element("robot", nsmap=xacro_root.nsmap)
    directory = f"$(find {package})/urdf"
    etree.SubElement(adapter, _XACRO + "include",
                     filename=f"{directory}/{package}.urdf.xacro", ns="main", optional="true")
    etree.SubElement(adapter, _XACRO + "property", name=PACKAGE_MOUNT_ROOT,
                     value="${main.get('" + PACKAGE_MOUNT_ROOT + "', 'base_link')}")
    default = etree.SubElement(adapter,
        _XACRO + "macro", name=f"{package}_module",
        params="parent prefix *origin")
    legacy = etree.SubElement(adapter, _XACRO + "unless",
                              value="${main.get('" + PACKAGE_MOUNT_MARKER + "', False)}")
    etree.SubElement(legacy, _XACRO + "include",
                     filename=f"{directory}/{package}.module.xacro", optional="true")
    mount = etree.SubElement(adapter, _XACRO + "macro", name="mount",
                             params="parent_link prefix mount_joint up_axis xyz rpy sw2robot_rgba:=''")
    etree.SubElement(mount, _XACRO + "property", name="sw2robot_mount_up_axis", value="${up_axis}")
    _dispatch_color(default, mount, package, "main", package,
                    parent_link="${parent}", up_axis="${sw2robot_mount_up_axis}")
    call = etree.SubElement(mount, _XACRO + f"{package}_module",
                            parent="${parent_link}", prefix="${prefix}")
    etree.SubElement(call, "origin", xyz="${xyz}", rpy="${rpy}")
    return etree.tostring(adapter, pretty_print=True, encoding="utf-8")
