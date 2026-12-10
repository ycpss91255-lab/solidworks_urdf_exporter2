"""Settings and freshness for a ROS 2 package exported beside a CAD session."""

import hashlib
import json
from pathlib import Path

from . import jointcfg
from .ros_export import (
    _atomic_write,
    ros_pkg_name,
    write_ros_description_package,
)


def _state_path(pkg_dir, stem):
    return Path(pkg_dir, "urdf", f"{stem}.ros2-package.json")


def _read_state(pkg_dir, stem):
    try:
        return json.loads(_state_path(pkg_dir, stem).read_text(encoding="utf-8"))
    except FileNotFoundError:
        return None


def _source_fingerprint(pkg_dir, stem):
    source = Path(pkg_dir, "urdf", f"{stem}.urdf").read_bytes()
    config = Path(pkg_dir, f"{stem}.joints.yaml")
    return [
        hashlib.sha256(source).hexdigest(),
        hashlib.sha256(config.read_bytes()).hexdigest() if config.is_file() else None,
    ]


def _generated_fingerprint(pkg_dir, paths):
    # Meshes can be large. Stat each generated file to detect missing or
    # changed outputs without re-reading every mesh on each status request.
    parent = Path(pkg_dir).absolute().parent
    stats = [(parent / path).stat() for path in paths]
    return [[stat.st_size, stat.st_mtime_ns] for stat in stats]


def package_status(pkg_dir, stem):
    try:
        state = _read_state(pkg_dir, stem)
        if state is None:
            return {"enabled": False, "up_to_date": False}
        current = (
            state["source"] == _source_fingerprint(pkg_dir, stem)
            and bool(state["paths"])
            and state["generated"] == _generated_fingerprint(pkg_dir, state["paths"])
        )
        return {"enabled": True, "up_to_date": current}
    except (OSError, ValueError, KeyError, TypeError):
        return {"enabled": True, "up_to_date": False}


def write_tracked_package(pkg_dir, stem, options, config, *, variant=False, **current):
    state_path = _state_path(pkg_dir, stem)
    state = {"options": options}
    if variant:
        # Variant builds leave the normal build's sidecars alone.
        state["variant_data"] = {**current, "mass_only": sorted(current["mass_only"] or ())}
    # A partial or failed write must leave the package eligible for retry.
    _atomic_write(state_path, json.dumps(state).encode("utf-8"))
    source = _source_fingerprint(pkg_dir, stem)
    writer_options = dict(options)
    if writer_options["package_revision"] is None:
        writer_options["package_revision"] = config.get("package_revision")
    paths = []
    result = write_ros_description_package(
        pkg_dir, stem, str(Path(pkg_dir).absolute().parent), ros_version=2,
        colors=config.get("colors"), materials=config.get("materials"),
        generated_paths=paths, **writer_options, **current)
    if _source_fingerprint(pkg_dir, stem) == source:
        state.update(source=source, paths=paths,
                     generated=_generated_fingerprint(pkg_dir, paths))
        _atomic_write(state_path, json.dumps(state).encode("utf-8"))
    return result


def forget_overwritten_package(pkg_dir, stem, pkg_name):
    state = _read_state(pkg_dir, stem)
    if state and ros_pkg_name(stem, state["options"]["pkg_name"]) == ros_pkg_name(stem, pkg_name):
        _state_path(pkg_dir, stem).unlink(missing_ok=True)


def regenerate_package(pkg_dir, stem, *, config=None, **current):
    state = _read_state(pkg_dir, stem)
    if state is None:
        return None
    if config is None:
        from .state import GraphState

        graph = GraphState.load(str(Path(pkg_dir, "graph.json")))
        config_path = Path(pkg_dir, f"{graph.robot_name}.joints.yaml")
        config = jointcfg.load(config_path) if config_path.is_file() else {}
    return write_tracked_package(
        pkg_dir, stem, state["options"], config or {},
        variant="variant_data" in state, **(current or state.get("variant_data", {})))
