"""Replace explicitly mapped CAD occurrences with installed ROS 2 macros."""

from __future__ import annotations

import copy
import re
from dataclasses import dataclass
from pathlib import Path

import yaml
from lxml import etree

from .model import _subassembly_instances, safe_name
from .package_revision import PACKAGE_NAME, diagnose_package_revision
from .state import GraphState
from .subassembly_xacro import _PREFIX, _XACRO, _joint_link
from .sw2urdf_import.nested import instance_prefix


@dataclass
class PackageMount:
    package: str
    prefix: str
    boundary: str
    links: set[str]
    joints: set[str]
    references: dict[str, str]


def read_package_config(pkg_dir, robot_name):
    path = Path(pkg_dir, f"{robot_name}.joints.yaml")
    if path.is_file():
        with path.open(encoding="utf-8-sig") as stream:
            config = yaml.safe_load(stream)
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


def validated_package_mounts(instances, parent_package, packages):
    if not isinstance(packages, dict):
        raise ValueError("packages: expected a mapping from CAD instances to ROS packages")
    prefixes = set()
    for instance, spec in packages.items():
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
        prefixes.add(prefix)
        yield instance, package, prefix


def extract_package_mounts(root, pkg_dir, parent_package, packages):
    """Leave a geometry-free attachment stub until the parent frames are baked."""
    if not isinstance(packages, dict):
        raise ValueError("packages: expected a mapping from CAD instances to ROS packages")
    if not packages:
        return []
    graph = GraphState.load(Path(pkg_dir, "graph.json"))
    instances = package_instances(graph)
    mounts = []
    for instance, package, prefix in validated_package_mounts(
        instances, parent_package, packages,
    ):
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
        if len(boundary) != 1 or boundary[0].get("type") != "fixed":
            raise ValueError(f"packages: {instance!r} needs one fixed attachment in the parent")
        attachment = boundary[0]
        child = _joint_link(attachment, "child")
        references = {name: prefix + name.removeprefix(namespace) for name in members}
        if attachment.get("name") != namespace + "mount_joint":
            references[child] = prefix + "base_link"
        if set(references.values()) & (links.keys() - members):
            raise ValueError(f"packages: prefix {prefix!r} collides with a parent link")
        internal_joints = {
            joint.get("name"): joint for joint in joints
            if _joint_link(joint, "child") in members and joint is not attachment
        }
        references.update({name: prefix + name.removeprefix(namespace)
                           for name in internal_joints})
        for name in members:
            links[name].clear()
            links[name].set("name", name)
        diagnose_package_revision(graph, instances[instance], instance, package)
        mounts.append(PackageMount(package, prefix, attachment.get("name"),
                                   members, set(internal_joints), references))
    return mounts


def check_package_loop_closures(closures, mounts):
    """Parent runtime IK can only solve constraints on parent-owned geometry."""
    if not closures or not closures.get("closures"):
        return
    referenced = set(closures.get("independent", ())) | set(closures.get("dependent", ()))
    for closure in closures["closures"]:
        referenced.update((closure.get("link_a"), closure.get("link_b")))
    imported = set().union(*(mount.links | mount.joints | {mount.boundary} for mount in mounts))
    conflicts = sorted(referenced & imported)
    if conflicts:
        names = ", ".join(conflicts)
        raise ValueError(f"loop_closures: parent constraints reference imported links or joints: {names}")


def compose_package_mounts(xacro_root, mounts, up_axis=None, cad_root=None):
    robot = xacro_root.find(_XACRO + "macro")
    namespaces = {mount.package: f"sw2robot_import_{mount.package}" for mount in mounts}
    for package, namespace in reversed(namespaces.items()):
        xacro_root.insert(0, etree.Element(
            _XACRO + "include", filename=f"$(find {package})/urdf/{package}.module.xacro",
            ns=namespace))
    references = {}
    for mount in mounts:
        joint = robot.find(f"joint[@name='{_PREFIX}{mount.boundary}']")
        name = f"{namespaces[mount.package]}.{mount.package}_module"
        call = etree.Element(_XACRO + name,
                             parent=_joint_link(joint, "parent"), prefix=_PREFIX + mount.prefix)
        origin = joint.find("origin")
        call.append(copy.deepcopy(origin) if origin is not None else etree.Element("origin"))
        axis = up_axis if cad_root and _joint_link(joint, "child") == _PREFIX + cad_root else "y"
        # Xacro forwards this caller property into new modules. Older modules
        # retain their existing interface and expand without it.
        robot.insert(robot.index(joint), etree.Element(
            _XACRO + "property", name="sw2robot_mount_up_axis",
            value=axis if up_axis is not None else "native"))
        robot.replace(joint, call)
        for element in list(robot):
            if not isinstance(element.tag, str):
                continue
            name = element.get("name", "").removeprefix(_PREFIX)
            reference = element.get("reference", "").removeprefix(_PREFIX)
            if ((element.tag == "link" and name in mount.links)
                    or (element.tag == "joint" and name in mount.joints)
                    or (element.tag == "gazebo" and reference in mount.links)):
                robot.remove(element)
        references.update({_PREFIX + old: _PREFIX + new for old, new in mount.references.items()})
    for element in robot.iter():
        for attribute in ("link", "joint", "reference", "parent"):
            value = element.get(attribute)
            if value in references:
                element.set(attribute, references[value])
