"""Compare installed ROS description packages with saved CAD graph snapshots."""

from __future__ import annotations

import filecmp
import hashlib
import json
import logging
import ntpath
import os
import re
from pathlib import Path

from lxml import etree

from .cad_source import MANIFEST_FILE
from .state import GraphState

REVISION_FILE = "sw2robot_revision.json"
PACKAGE_NAME = re.compile(r"[a-z][a-z0-9_]*")
_REVISION_VERSION = 1
_LOG = logging.getLogger(__name__)
_MACRO = "{http://ros.org/wiki/xacro}macro"


def _json(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"))


def _rounded(value):
    if isinstance(value, float):
        # Ignore numerical noise between document-local and standalone extracts.
        return round(value, 10) or 0.0
    if isinstance(value, list):
        return [_rounded(item) for item in value]
    if isinstance(value, dict):
        return {key: _rounded(item) for key, item in value.items()}
    return value


def _revision(graph, assembly, seen=frozenset()):
    """Hash assembly-local data shared by GraphState and SubGraph."""
    components = []
    for component in assembly.components:
        item = component.model_dump(mode="json", exclude={
            "link_name", "mesh_file", "appearance", "dof", "mass_inherited_from",
        })
        path = component.part_path
        if path:
            item["part_path"] = ntpath.basename(path).casefold()
        child = graph.subassemblies.get(path) if component.is_subassembly else None
        if child is not None and path not in seen:
            item["assembly_revision"] = _revision(graph, child, seen | {path})
        components.append(item)
    data = {"components": sorted(components, key=lambda item: item["name"]),
            "ground": sorted(assembly.ground),
            "sw2urdf_config_xml": assembly.sw2urdf_config_xml}
    edges = []
    for edge in assembly.edges:
        item = _rounded(edge.model_dump(mode="json"))
        # Extraction iterates a frozenset to label the undirected endpoints.
        item["a"], item["b"] = sorted((edge.a, edge.b))
        item["types"] = sorted(edge.types)
        if item["mates"]:
            item["mates"] = sorted(item["mates"], key=_json)
        edges.append(item)
    data["edges"] = sorted(edges, key=_json)
    if assembly.assembly_mates:
        data["assembly_mates"] = {
            part: sorted((_rounded(m.model_dump(mode="json")) for m in mates), key=_json)
            for part, mates in assembly.assembly_mates.items()
        }
    for name in ("limit_joints", "coordinate_systems", "reference_axes"):
        items = [_rounded(item.model_dump(mode="json")) for item in getattr(assembly, name)]
        data[name] = sorted(items, key=_json)
    return hashlib.sha256(_json(_rounded(data)).encode("utf-8")).hexdigest()


def revision_metadata(pkg_dir):
    """Return optional revision metadata for a saved assembly graph."""
    try:
        graph = GraphState.load(Path(pkg_dir, "graph.json"))
    except (OSError, ValueError):
        return None
    if not graph.components:
        return None
    return (_json({"version": _REVISION_VERSION, "graph_sha256": _revision(graph, graph)})
            + "\n").encode("utf-8")


def _ament_shares():
    for prefix in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep):
        if prefix:
            yield Path(prefix, "share")


def _installed_urdf_dir(package):
    for share in _ament_shares():
        marker = share / "ament_index/resource_index/packages" / package
        if marker.is_file():
            return share / package / "urdf"
    return None


def _local_package_urdf_dir(package, parent_dir):
    """Find a generated package at the saved destination or beside the parent."""
    from .ros_export import read_ros_package_destination

    parent = Path(parent_dir).resolve()
    roots = [parent.parent]
    try:
        destination = read_ros_package_destination(parent)
        if destination:
            roots.insert(0, (parent / destination).resolve())
    except (OSError, ValueError, RuntimeError):
        pass
    source = next((folder for folder in parent.parents if folder.name == "src"), None)
    if source is not None:
        roots.append(source)
    searched = []
    parser = etree.XMLParser(resolve_entities=False, no_network=True)
    for root in dict.fromkeys(roots):
        candidate = root / package
        manifest = candidate / "package.xml"
        searched.append(str(manifest))
        if candidate == parent:
            continue
        try:
            name = etree.parse(str(manifest), parser).findtext("name")
        except (OSError, etree.XMLSyntaxError):
            continue
        if name == package:
            return candidate / "urdf", []
    return None, searched


def package_xacro_entry(directory, package):
    """Find the reusable main macro, or the legacy module in older exports."""
    standard = directory / f"{package}.urdf.xacro"
    for path in dict.fromkeys([standard, *sorted(directory.glob("*.urdf.xacro"))]):
        try:
            macro = etree.parse(str(path)).find(_MACRO)
        except (OSError, etree.XMLSyntaxError):
            continue
        if macro is not None and "mount_joint:=0" in macro.get("params", "").split():
            return path, macro
    legacy = directory / f"{package}.module.xacro"
    if legacy.is_file():
        return legacy, None
    return None


def installed_module_packages():
    """List installed packages with the module entry point, in index precedence."""
    seen = set()
    modules = []
    for share in _ament_shares():
        markers = share / "ament_index/resource_index/packages"
        if not markers.is_dir():
            continue
        for marker in markers.iterdir():
            package = marker.name
            if package in seen or not PACKAGE_NAME.fullmatch(package) or not marker.is_file():
                continue
            seen.add(package)
            if package_xacro_entry(share / package / "urdf", package):
                modules.append(package)
    return sorted(modules)


def child_work_dir(parent_dir, spec):
    """Resolve a configured child working folder relative to the parent."""
    if not isinstance(spec, dict) or "work_dir" not in spec:
        return None
    relative = spec["work_dir"]
    if (not isinstance(relative, str) or not relative.strip() or "\x00" in relative
            or Path(relative).anchor or ntpath.splitdrive(relative)[0]
            or relative.startswith("\\")):
        raise ValueError("packages: work_dir must be a relative path")
    return Path(parent_dir, relative.replace("\\", "/"))


def child_metadata_path(work_dir, urdf_dir, filename):
    """Prefer working metadata and fall back to a ROS package copy."""
    if work_dir is not None:
        working = work_dir / filename
        if working.is_file():
            return working
    return urdf_dir / filename if urdf_dir is not None else None


def _installed_export_differs(work_dir, installed, package):
    """Compare the saved export's model files with the sourced installation."""
    if work_dir is None:
        return False
    try:
        exported_urdf, _ = _local_package_urdf_dir(package, work_dir)
        if exported_urdf is None or package_xacro_entry(exported_urdf, package) is None:
            return False
        exported = exported_urdf.parent
        manifest = exported / ".sw2robot-generated.json"
        if manifest.is_file():
            entries = json.loads(manifest.read_text(encoding="utf-8"))
            if not isinstance(entries, dict):
                return False
            paths = (Path(name) for name in entries)
        else:
            paths = (source.relative_to(exported) for source in (exported / "urdf").rglob("*"))
        for relative in paths:
            # Root files and executable scripts are not installed into share.
            if (len(relative.parts) < 2 or relative.anchor or ".." in relative.parts
                    or relative.parts[0] == "scripts"
                    or relative.name in (REVISION_FILE, MANIFEST_FILE)):
                continue
            source = exported / relative
            if not source.is_file():
                continue
            target = installed.parent / relative
            if not target.is_file() or (
                not source.samefile(target) and not filecmp.cmp(source, target, shallow=False)
            ):
                return True
    except (OSError, ValueError, RuntimeError):
        # The export can be unavailable or its paths unreadable.
        return False
    return False


def package_revision_diagnostic(graph, path, instance, package, *, work_dir=None):
    """Return the export warning for an unresolved or stale module, if any."""
    diagnostic, skipped, stale = package_revision_status(
        graph, path, instance, package, work_dir=work_dir)
    if stale:
        label = diagnostic or f"packages: {instance!r} uses {package!r}"
        diagnostic = (f"{label}. The installed package differs from the latest child export; "
                      "reinstall the child and source its workspace")
    if not skipped:
        return diagnostic
    warning = ("The CAD-source check was skipped because the child working folder "
               "is unavailable and the installed package has no CAD-source manifest. "
               "To enable the check, set work_dir to the child working folder.")
    label = diagnostic or f"packages: {instance!r} uses {package!r}"
    return f"{label}. {warning}"


def package_revision_status(graph, path, instance, package, *, work_dir=None):
    """Return the revision diagnostic, CAD-source skip flag, and install mismatch flag."""
    urdf = _installed_urdf_dir(package)
    label = f"packages: {instance!r} uses {package!r}"
    if urdf is None:
        return (f"{label}, which is not installed in the sourced ROS workspace; "
                "source the child workspace to verify its CAD revision and link frames"), False, False
    if package_xacro_entry(urdf, package) is None:
        return f"{label}, but its installed xacro entry point is missing", False, False
    revision = child_metadata_path(work_dir, urdf, REVISION_FILE)
    work_unavailable = work_dir is None or not work_dir.is_dir()
    skipped = work_unavailable and not (urdf / MANIFEST_FILE).is_file()
    if not revision.is_file() and work_unavailable:
        if skipped:
            problem = "its legacy revision metadata is missing"
        else:
            problem = ("its child working folder is unavailable and there is no legacy revision "
                       "metadata; set work_dir to verify its CAD revision")
    else:
        problem = _revision_problem(graph, path, revision)
    stale = _installed_export_differs(work_dir, urdf, package)
    return (f"{label}, but {problem}" if problem else None), skipped, stale


def _revision_problem(graph, path, revision):
    try:
        metadata = json.loads(revision.read_text(encoding="utf-8"))
        digest = metadata.get("graph_sha256") if isinstance(metadata, dict) else None
        if (not isinstance(digest, str) or len(digest) != 64
                or metadata.get("version") != _REVISION_VERSION):
            raise ValueError("unsupported revision metadata")
    except (OSError, ValueError):
        return ("revision metadata is missing or unsupported; "
                "re-export the child with --package-revision or package_revision: true "
                "to verify its CAD revision")
    assembly = graph.subassemblies.get(path)
    if assembly is None or not assembly.components:
        return "the saved parent CAD graph has no subassembly revision to compare"
    if digest != _revision(graph, assembly, frozenset({path})):
        return ("the installed package revision does not match the saved CAD "
                "subassembly graph; check the exported configuration and reinstall the child")
    return None


def diagnose_package_revision(graph, path, instance, package, *, work_dir=None):
    """Warn about unresolved dependencies or stale metadata without blocking export."""
    diagnostic = package_revision_diagnostic(graph, path, instance, package, work_dir=work_dir)
    if diagnostic:
        _LOG.warning("%s", diagnostic)
