"""Compose ROS 2 xacro modules from the exported poses and geometry."""

from __future__ import annotations

import copy
import logging
import ntpath
import os
import re
from collections import Counter

from lxml import etree

from .geometry import fmt_urdf_vec, matrix_to_xyz_rpy, urdf_origin_matrix
from .model import _subassembly_instances, _up_axis_matrix, safe_name
from .state import GraphState
from .sw2urdf_import.nested import instance_prefix
from .sw2urdf_import.payload import parse_sw2urdf_payload

_XACRO = "{http://ros.org/wiki/xacro}"
_PREFIX = "${prefix}"
PACKAGE_MOUNT_MARKER = "sw2robot_package_mount_interface"
PACKAGE_ROOT_POSE = "sw2robot_package_root_pose"
PACKAGE_MOUNT_ROOT = "sw2robot_package_mount_root"
# mount_joint is false for standalone, 1 for an assembly pose, and 2 when
# the parent already located the annotated base. Both mounts name the joint.
ASSEMBLY_MOUNT = "${mount_joint == 1}"
_LOG = logging.getLogger(__name__)
_RESERVED = {"arg", "attribute", "call", "element", "if", "include",
             "insert_block", "macro", "property", "unless"}


def _include(root, name):
    root.insert(0, etree.Element(_XACRO + "include",
                                filename=f"{name}.urdf.xacro"))


def package_axis_correction(native_axis, mount_axis):
    """Convert a package-root transform to the caller's mount axes."""
    return _up_axis_matrix(mount_axis).T @ _up_axis_matrix(native_axis)


def package_native_axis(macro, package_name):
    """Read the native axis from a generated root-reframe property."""
    name = f"sw2robot_reframe_{package_name}_root"
    prop = macro.find(f"{_XACRO}property[@name='{name}']")
    if prop is not None:
        for native, other in (("y", "z"), ("z", "y")):
            if prop.get("value") in {
                "${sw2robot_mount_up_axis == '" + other + "'}",
                "${up_axis == '" + other + "'}",
            }:
                return native
    return None


def _reframe_package_root(macro, package_name, root_link, up_axis, *, standalone=False):
    """Express root-owned origins in the frame selected by the importing parent."""
    other_axis = "y" if up_axis == "z" else "z"
    # An origin block can expand inside another package's macro scope.
    reframe = f"sw2robot_reframe_{package_name}_root"
    if standalone:
        reframe += "_standalone"
    correction = package_axis_correction(up_axis, other_axis)
    root = next(link for link in macro.findall("link") if link.get("name") == root_link)
    blocks = [block for block in root if block.tag in ("visual", "collision", "inertial")]
    blocks.extend(joint for joint in macro.findall("joint")
                  if _joint_link(joint, "parent") == root_link)
    blocks.extend(call for call in macro if call.get("parent") == root_link
                  and call.find("origin") is not None)
    for block in blocks:
        original = block.find("origin")
        xyz, rpy = matrix_to_xyz_rpy(correction @ urdf_origin_matrix(original))
        converted = {"xyz": fmt_urdf_vec(xyz), "rpy": fmt_urdf_vec(rpy)}
        condition = "${" + reframe + "}"
        if original is None or any(attr not in original.attrib for attr in converted):
            use_converted = etree.Element(_XACRO + "if", value=condition)
            if original is None:
                etree.SubElement(use_converted, "origin", **converted)
                block.insert(0, use_converted)
            else:
                framed_origin = copy.deepcopy(original)
                framed_origin.attrib.update(converted)
                use_converted.append(framed_origin)
                previous = original.getprevious()
                if previous is not None and previous.tag is etree.Comment:
                    # Xacro removes comments immediately before a directive.
                    previous.tail = "\n\n"
                block.insert(block.index(original), use_converted)
                use_native = etree.Element(_XACRO + "unless", value=condition)
                block.replace(original, use_native)
                use_native.append(original)
            continue
        for attr, value in converted.items():
            native = original.get(attr)
            original.set(attr, "${" + f"{value!r} if {reframe} else {native!r}" + "}")
    for call in macro:
        if call.get("parent_link") != root_link or "mount_joint" not in call.attrib:
            continue
        origin = etree.Element("origin", xyz=call.get("xyz"), rpy=call.get("rpy"))
        xyz, rpy = matrix_to_xyz_rpy(correction @ urdf_origin_matrix(origin))
        for attr, value in (("xyz", xyz), ("rpy", rpy)):
            native = call.get(attr)
            call.set(attr, "${" + f"{fmt_urdf_vec(value)!r} if {reframe} else {native!r}" + "}")
    condition = f"up_axis == '{other_axis}'"
    if standalone:
        condition += " and mount_joint != 1"
    macro.insert(0, etree.Element(
        _XACRO + "property", name=reframe,
        value="${" + condition + "}", lazy_eval="false"))


def _mount_materials(macro):
    """Keep each original material unless the caller paints this occurrence."""
    condition = "${sw2robot_rgba != ''}"
    for visual in macro.iter("visual"):
        original = visual.find("material")
        if original is not None:
            fallback = etree.Element(_XACRO + "unless", value=condition)
            visual.replace(original, fallback)
            fallback.append(original)
        override = etree.SubElement(visual, _XACRO + "if", value=condition)
        material = etree.SubElement(override, "material", name=_PREFIX + "sw2robot_mount_color")
        etree.SubElement(material, "color", rgba="${sw2robot_rgba}")


def enable_package_mounts(robot_xacro, package_name, root_link, up_axis=None,
                          cad_from_root=None, *, world_joint=None):
    """Add mount options to the main robot macro without changing its defaults."""
    macro = robot_xacro.find(_XACRO + "macro")
    etree.SubElement(robot_xacro, _XACRO + "property", name=PACKAGE_MOUNT_MARKER, value="true")
    etree.SubElement(robot_xacro, _XACRO + "property", name="sw2robot_mount_color",
                     value=macro.get("name"))
    # The caller may already own world, even when mounting below another link.
    mount_root = root_link
    if world_joint is not None:
        mount_root = "mount_world"
        names = {link.get("name") for link in macro.findall("link")}
        while _PREFIX + mount_root in names:
            mount_root += "_"
    # Unsourced parents learn the assembly connector only at expansion time.
    etree.SubElement(robot_xacro, _XACRO + "property", name=PACKAGE_MOUNT_ROOT,
                     value=mount_root)
    macro.set("params", macro.get("params") + " up_axis:=native mount_joint:=0 sw2robot_rgba:=''")
    _mount_materials(macro)
    joints = macro.findall("joint")
    connector = next((joint for joint in joints
                      if _joint_link(joint, "parent") == "${parent_link}"
                      and _joint_link(joint, "child") == _PREFIX + root_link), None)
    if connector is None or connector.find("origin") is None:
        raise ValueError("ROS 2 robot xacro is missing its root connector")
    if up_axis is not None:
        _reframe_package_root(macro, package_name, _PREFIX + root_link, up_axis,
                              standalone=world_joint is not None)
        if cad_from_root is not None:
            # The importing assembly needs the CAD pose even when the
            # standalone macro's connector defaults to the identity.
            xyz, rpy = matrix_to_xyz_rpy(cad_from_root)
            etree.SubElement(macro, _XACRO + "property", name=PACKAGE_ROOT_POSE,
                             value=fmt_urdf_vec([*xyz, *rpy]))
    joint_names = {joint.get("name") for joint in joints}
    if world_joint is not None:
        joint_names.add(_PREFIX + world_joint[0])
    name = "mount_joint"
    suffix = 2
    while _PREFIX + name in joint_names:
        name = f"mount_joint_{suffix}"
        suffix += 1
    connector.set(
        "name",
        "${'%s' % prefix + " + repr(name) + " if mount_joint else '%s_to_%s%s' % "
        + "(parent_link, prefix, " + repr(root_link + "_joint") + ")}",
    )
    if world_joint is not None:
        # The wrapper supplies world for standalone use. A parent's explicit
        # pose places the assembly frame, so restore the joint below it.
        joint_name, xyz, rpy = world_joint
        mounted = etree.SubElement(macro, _XACRO + "if", value=ASSEMBLY_MOUNT)
        attachment = copy.deepcopy(connector)
        attachment.find("child").set("link", _PREFIX + mount_root)
        for attr, value in (("xyz", xyz), ("rpy", rpy)):
            connector.find("origin").set(attr, "${" + f"{attr} or {value!r}" + "}")
            attachment.find("origin").set(attr, "${" + attr + " or '0 0 0'}")
        mounted.append(attachment)
        etree.SubElement(mounted, "link", name=_PREFIX + mount_root)
        hang = etree.SubElement(mounted, "joint", name=_PREFIX + joint_name, type="fixed")
        etree.SubElement(hang, "parent", link=_PREFIX + mount_root)
        etree.SubElement(hang, "child", link=_PREFIX + root_link)
        etree.SubElement(hang, "origin", xyz=xyz, rpy=rpy)
        etree.SubElement(macro, _XACRO + "unless", value=ASSEMBLY_MOUNT).append(connector)
        if up_axis is not None:
            _reframe_package_root(mounted, package_name, _PREFIX + mount_root, up_axis)
            macro.insert(0, mounted[0])  # expose the native axis to package readers


def annotated_instances(pkg_dir):
    try:
        graph = GraphState.load(os.path.join(pkg_dir, "graph.json"))
    except (OSError, ValueError):
        # ROS packaging also accepts a standalone URDF with no CAD graph.
        return []
    if not graph.subassemblies:
        return []
    instances = []
    for path, occurrences in _subassembly_instances(graph).items():
        sub = graph.subassemblies.get(path)
        if sub is None or not sub.sw2urdf_config_xml:
            continue
        payload = parse_sw2urdf_payload(sub.sw2urdf_config_xml)
        if payload is None:
            continue
        for instance, _ in occurrences:
            raw_prefix = instance_prefix(instance) + "__"
            prefix = safe_name(raw_prefix + "mount_joint").removesuffix("mount_joint")
            links = {safe_name(raw_prefix + link["link_name"]) for link in payload["links"]}
            instances.append((path, prefix, links))
    return sorted(instances, key=lambda item: -len(item[1]))


def _module_name(path, used):
    stem = ntpath.splitext(ntpath.basename(path))[0]
    stem = re.sub(r"[^A-Za-z0-9_]", "_", stem)
    if not stem or not re.match(r"[A-Za-z_]", stem):
        stem = "_" + stem
    name = stem
    number = 2
    while name.casefold() in used or name in _RESERVED:
        name = f"{stem}_{number}"
        number += 1
    used.add(name.casefold())
    return name


def _joint_link(joint, tag):
    element = joint.find(tag)
    return element.get("link") if element is not None else None


def _keep_inline(prefix, reason):
    _LOG.warning("Keeping subassembly %s inline in the robot xacro: %s",
                 prefix.removeprefix(_PREFIX), reason)


def _module_elements(robot, prefix, calls, annotated_links):
    """Find the emitted instance, using its #18 mount or a parent-owned root."""
    # Generated datum ports use robot-level joint names (dummy_joint_*),
    # so keep them in the parent scope while their links target the module.
    joints = [joint for joint in robot.findall("joint")
              if joint.get("name", "").startswith(prefix)
              and (_joint_link(joint, "child") or "").startswith(prefix)]
    if not joints:
        # A parent annotation can preempt the entire instance.
        return None
    names = {_joint_link(joint, "child") for joint in joints}
    boundary = [joint for joint in joints if _joint_link(joint, "parent") not in names]
    if not boundary:
        return _keep_inline(prefix, "no attachment joint found")
    parent = _joint_link(boundary[0], "parent")
    if not parent:
        return _keep_inline(prefix, "attachment joint has no parent link")
    if any(_joint_link(joint, "parent") != parent for joint in boundary):
        return _keep_inline(prefix, "attachment joints use different parent links")

    # A mimic can refer to a joint outside the module. Keep this occurrence
    # in scope of the parent macro so its external reference remains valid.
    joint_names = {joint.get("name") for joint in joints}
    if any(mimic.get("joint") not in joint_names
           for joint in joints for mimic in joint.findall("mimic")):
        return _keep_inline(prefix, "a mimic joint refers to a joint outside the module")

    mount = next((joint for joint in boundary
                  if joint.get("name") == prefix + "mount_joint"), None)
    if mount is not None and len(boundary) != 1:
        return _keep_inline(prefix, "the authored mount has multiple attachment joints")
    if mount is None and not any(_joint_link(joint, "child") in annotated_links
                                 for joint in boundary):
        return _keep_inline(prefix, "no attachment joint matches the annotation")
    # When the parent names the whole instance as its own link, it owns the
    # root and its joint. Export the remaining annotated contents separately.
    elements = [el for el in robot if el in joints
                or (el.tag == "link" and el.get("name") in names)
                or (el.tag == "gazebo" and el.get("reference") in names)
                or (el in calls and el.get("prefix", "").startswith(prefix)
                     and el.get("parent") in names)]
    block_joint = boundary[0] if len(boundary) == 1 else None
    return elements, parent, block_joint, mount is None


def _module_body(elements, instance_prefix, parent, block_joint):
    body = []
    for element in elements:
        node = copy.deepcopy(element)
        for part in node.iter():
            if not isinstance(part.tag, str):
                continue
            for attr in ("name", "link", "joint", "reference", "parent", "prefix"):
                value = part.get(attr, "")
                if value == parent and (part.tag == "parent" or attr == "parent"):
                    part.set(attr, "${parent}")
                elif value.startswith(instance_prefix):
                    part.set(attr, _PREFIX + value[len(instance_prefix):])
            if part.text is not None and not part.text.strip():
                part.text = None
            if part.tail is not None and not part.tail.strip():
                part.tail = None
        if element is block_joint:
            origin = node.find("origin")
            insert = etree.Element(_XACRO + "insert_block", name="origin")
            if origin is None:
                node.insert(0, insert)
            else:
                node.replace(origin, insert)
        body.append(node)
    return body


def split_subassembly_macros(xacro_root, instances, robot_macro, urdf_stem,
                             reserved_names=(), package_root=None):
    """Replace equivalent emitted instances with calls to one document macro.

    The already-exported URDF owns every pose and mesh reference, including
    occurrence-specific changes. Distinct bodies from the same document get
    distinct definitions so a flexible or overridden instance keeps its data.
    """
    if not instances:
        return []
    robot = xacro_root.find(_XACRO + "macro")
    used = {name.casefold() for name in (
        robot_macro, f"{robot_macro}_ros2_control", urdf_stem, f"{urdf_stem}_control",
        *reserved_names,
    )}
    counts = Counter(prefix for _, prefix, _ in instances)
    definitions = {}
    calls = {}
    files = []
    for path, prefix, links in instances:
        if counts[prefix] != 1:
            _keep_inline(prefix, "more than one occurrence has the same sanitized prefix")
            continue
        prefix = _PREFIX + prefix
        module = _module_elements(
            robot, prefix, calls, {_PREFIX + link for link in links})
        if module is None:
            continue
        elements, parent, block_joint, parent_owns_root = module
        if block_joint is None and package_root is not None and parent == _PREFIX + package_root:
            # A multi-joint boundary has no caller-owned origin. Keep those
            # joints available to the reusable package's root-frame conversion.
            continue
        body = _module_body(elements, prefix, parent, block_joint)
        key = path, parent_owns_root, tuple(
            etree.tostring(el, method="c14n", with_comments=False) for el in body)
        if key not in definitions:
            stem = path
            if parent_owns_root:
                base, ext = ntpath.splitext(path)
                stem = f"{base}_contents{ext}"
            name = definitions[key] = _module_name(stem, used)
            root = etree.Element("robot", nsmap=xacro_root.nsmap)
            for dependency in dict.fromkeys(calls[el] for el in elements if el in calls):
                _include(root, dependency)
            macro = etree.SubElement(root, _XACRO + "macro", name=name,
                                     params="parent prefix *origin")
            macro.extend(body)
            # A split macro can also be invoked outside the robot macro.
            macro.insert(0, etree.Element(_XACRO + "property", name="sw2robot_rgba", default=""))
            _mount_materials(macro)
            files.append((f"{name}.urdf.xacro", etree.tostring(
                root, pretty_print=True, xml_declaration=True, encoding="utf-8")))
        name = definitions[key]
        call = etree.Element(_XACRO + name, parent=parent, prefix=prefix)
        origin = block_joint.find("origin") if block_joint is not None else None
        call.append(copy.deepcopy(origin) if origin is not None else etree.Element("origin"))
        robot.insert(robot.index(elements[0]), call)
        for element in elements:
            robot.remove(element)
            calls.pop(element, None)
        calls[call] = name
    for name in dict.fromkeys(calls.values()):
        _include(xacro_root, name)
    return files
