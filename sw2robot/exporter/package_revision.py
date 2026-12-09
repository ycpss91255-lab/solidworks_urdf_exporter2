"""Compare installed ROS description packages with saved CAD graph snapshots."""

from __future__ import annotations

import hashlib
import json
import logging
import ntpath
import os
from pathlib import Path

from .state import GraphState

REVISION_FILE = "sw2robot_revision.json"
_REVISION_VERSION = 1
_LOG = logging.getLogger(__name__)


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
    for name in ("limit_joints", "coordinate_systems", "reference_axes"):
        items = [_rounded(item.model_dump(mode="json")) for item in getattr(assembly, name)]
        data[name] = sorted(items, key=_json)
    return hashlib.sha256(_json(_rounded(data)).encode("utf-8")).hexdigest()


def revision_metadata(pkg_dir):
    """Return optional installable metadata for a saved assembly graph."""
    try:
        graph = GraphState.load(Path(pkg_dir, "graph.json"))
    except (OSError, ValueError):
        return None
    if not graph.components:
        return None
    return (_json({"version": _REVISION_VERSION, "graph_sha256": _revision(graph, graph)})
            + "\n").encode("utf-8")


def _installed_urdf_dir(package):
    for prefix in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep):
        if prefix:
            share = Path(prefix, "share")
            marker = share / "ament_index/resource_index/packages" / package
            if marker.is_file():
                return share / package / "urdf"
    return None


def diagnose_package_revision(graph, path, instance, package):
    """Warn about unresolved dependencies or stale metadata without blocking export."""
    urdf = _installed_urdf_dir(package)
    label = f"packages: {instance!r} uses {package!r}"
    if urdf is None:
        _LOG.warning("%s, which is not installed in the sourced ROS workspace", label)
        return
    if not (urdf / f"{package}.module.xacro").is_file():
        _LOG.warning("%s, but its installed xacro entry point is missing", label)
        return
    try:
        metadata = json.loads((urdf / REVISION_FILE).read_text(encoding="utf-8"))
        digest = metadata.get("graph_sha256") if isinstance(metadata, dict) else None
        if (not isinstance(digest, str) or len(digest) != 64
                or metadata.get("version") != _REVISION_VERSION):
            raise ValueError("unsupported revision metadata")
    except (OSError, ValueError):
        _LOG.warning("%s, but installed revision metadata is missing or unsupported; "
                     "re-export the child with --package-revision or package_revision: true "
                     "and reinstall it to verify its CAD revision", label)
        return
    assembly = graph.subassemblies.get(path)
    if assembly is None or not assembly.components:
        _LOG.warning("%s, but the saved parent CAD graph has no subassembly revision to compare",
                     label)
    elif digest != _revision(graph, assembly, frozenset({path})):
        _LOG.warning("%s, but the installed package revision does not match the saved CAD "
                     "subassembly graph; check the exported configuration and reinstall the child",
                     label)
