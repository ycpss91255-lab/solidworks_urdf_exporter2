"""Settings and freshness for a ROS 2 package exported beside a CAD session."""

import hashlib
import json
import os
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

from sw2robot.exporter.sectioncfg import colors_section, materials_section

from . import jointcfg
from .ros_export import (
    _atomic_write,
    _iter_sources,
    _own_pkg_names,
    read_ros_package_destination,
    ros_pkg_name,
    save_ros_package_destination,
    validate_ros_package_layout,
    write_ros_description_package,
)
from .state import GraphState


def _state_path(pkg_dir, stem):
    return Path(pkg_dir, "urdf", f"{stem}.ros2-package.json")


def _read_state(pkg_dir, stem):
    try:
        return json.loads(_state_path(pkg_dir, stem).read_text(encoding="utf-8"))
    except FileNotFoundError:
        return None


def _load_export_config(path):
    config = jointcfg.load(path)
    if not isinstance(config, dict):
        raise ValueError("expected a joint config mapping")
    if "configurations" in config:
        config = jointcfg.for_graph(config, GraphState.load(str(path.parent / "graph.json")))
    return config


def _export_config_digest(path):
    if not path.is_file():
        return None
    config = _load_export_config(path)
    # Acknowledgements only control editor review badges and export prompts.
    # Preserve the order of all other settings that the exporter may consume.
    config.pop("joint_reviewed", None)
    config.pop("mass_reviewed", None)
    payload = yaml.safe_dump(config, sort_keys=False).encode("utf-8")
    return hashlib.sha256(payload).hexdigest()


def _source_fingerprint(pkg_dir, stem, config_stem):
    pkg_dir = Path(pkg_dir).resolve()
    source = Path(pkg_dir, "urdf", f"{stem}.urdf").read_bytes()
    config = Path(pkg_dir, f"{config_stem}.joints.yaml")
    root = ET.fromstring(source)
    names = _own_pkg_names(pkg_dir)
    meshes = {}
    for name in sorted(set(_iter_sources(root, str(pkg_dir), names, ("visual", "collision")))):
        stats = Path(name).stat()
        meshes[Path(name).relative_to(pkg_dir).as_posix()] = [
            stats.st_size, stats.st_mtime_ns, stats.st_ctime_ns,
        ]
    return [
        hashlib.sha256(source).hexdigest(),
        _export_config_digest(config),
        meshes,
    ]


def _generated_fingerprint(destination, paths):
    # Meshes can be large. Stat each generated file to detect missing or
    # changed outputs without re-reading every mesh on each status request.
    stats = [(destination / path).stat() for path in paths]
    return [[stat.st_size, stat.st_mtime_ns] for stat in stats]


def _destination(pkg_dir):
    saved = read_ros_package_destination(pkg_dir)
    if saved:
        return (Path(pkg_dir).resolve() / saved).resolve()
    return Path(pkg_dir).absolute().parent.resolve()


def _relative_destination(pkg_dir, destination):
    try:
        return os.path.relpath(destination, Path(pkg_dir).resolve())
    except ValueError:  # Windows drives cannot be addressed relatively.
        return str(destination)


def _tracked_destination(pkg_dir, state):
    destination = state.get("destination")
    if destination is None:
        return _destination(pkg_dir)
    return (Path(pkg_dir).resolve() / destination).resolve()


def package_status(pkg_dir, stem):
    try:
        state = _read_state(pkg_dir, stem)
        if state is None:
            return {"enabled": False, "up_to_date": False}
        destination = _tracked_destination(pkg_dir, state)
        current = (
            destination == _destination(pkg_dir)
            and state["source"] == _source_fingerprint(pkg_dir, stem, state["config_stem"])
            and bool(state["paths"])
            and state["generated"] == _generated_fingerprint(destination, state["paths"])
        )
        return {"enabled": True, "up_to_date": current}
    except (OSError, ValueError, KeyError, TypeError, ET.ParseError, yaml.YAMLError):
        return {"enabled": True, "up_to_date": False}


def _variant_snapshot(config, current):
    return {
        "variant_data": {**current, "mass_only": sorted(current["mass_only"] or ())},
        "variant_config": {key: config.get(key) for key in
                           ("colors", "materials", "package_revision")},
    }


def remember_variant_build(pkg_dir, stem, config, current):
    state = _read_state(pkg_dir, stem)
    if state and "variant_data" in state:
        state.update(_variant_snapshot(config, current))
        state.pop("source", None)
        _atomic_write(_state_path(pkg_dir, stem), json.dumps(state).encode("utf-8"))


def capture_package_source(pkg_dir, stem):
    try:
        return _source_fingerprint(pkg_dir, stem, stem)
    except (OSError, ValueError, ET.ParseError, yaml.YAMLError):
        return None


def remember_written_package(pkg_dir, stem, destination, options, paths, source):
    """Track an editor disk export without regenerating the files in its ZIP."""
    if source is None or capture_package_source(pkg_dir, stem) != source:
        return
    state = {"options": options, "config_stem": stem,
             "destination": _relative_destination(pkg_dir, destination),
             "source": source, "paths": paths,
             "generated": _generated_fingerprint(destination, paths)}
    _atomic_write(_state_path(pkg_dir, stem), json.dumps(state).encode("utf-8"))


def write_tracked_package(pkg_dir, stem, options, config, *, variant_base=None,
                          destination=None, colcon_ignore=False, remember_destination=False,
                          **current):
    state_path = _state_path(pkg_dir, stem)
    config_stem = variant_base or stem
    destination = Path(destination).resolve() if destination is not None else _destination(pkg_dir)
    validate_ros_package_layout(
        pkg_dir, destination, ros_pkg_name(stem, options["pkg_name"]),
        colcon_ignore=colcon_ignore)
    if remember_destination:
        save_ros_package_destination(pkg_dir, destination)
    state = {"options": options, "config_stem": config_stem,
             "destination": _relative_destination(pkg_dir, destination)}
    if variant_base:
        # Variant builds leave the normal build's sidecars alone.
        state.update(_variant_snapshot(config, current))
    # A partial or failed write must leave the package eligible for retry.
    _atomic_write(state_path, json.dumps(state).encode("utf-8"))
    source = _source_fingerprint(pkg_dir, stem, config_stem)
    writer_options = dict(options)
    if writer_options["package_revision"] is None:
        writer_options["package_revision"] = config.get("package_revision")
    paths = []
    result = write_ros_description_package(
        pkg_dir, stem, destination, ros_version=2,
        colors=colors_section(config), materials=materials_section(config),
        package_config=config, generated_paths=paths, colcon_ignore=colcon_ignore, **writer_options, **current)
    if _source_fingerprint(pkg_dir, stem, config_stem) == source:
        state.update(source=source, paths=paths,
                     generated=_generated_fingerprint(destination, paths))
        _atomic_write(state_path, json.dumps(state).encode("utf-8"))
    return result


def forget_overwritten_package(pkg_dir, stem, pkg_name, destination):
    state = _read_state(pkg_dir, stem)
    if (state and _tracked_destination(pkg_dir, state) == Path(destination).resolve()
            and ros_pkg_name(stem, state["options"]["pkg_name"]) == ros_pkg_name(stem, pkg_name)):
        _state_path(pkg_dir, stem).unlink(missing_ok=True)


def clear_package_destination(pkg_dir):
    """Disable live refresh for disk exports and clear their shared destination."""
    tracked = list(Path(pkg_dir, "urdf").glob("*.ros2-package.json"))
    changed = bool(tracked or read_ros_package_destination(pkg_dir))
    for path in tracked:
        path.unlink(missing_ok=True)
    save_ros_package_destination(pkg_dir, None)
    return changed


def regenerate_package(pkg_dir, stem, *, config=None, **current):
    state = _read_state(pkg_dir, stem)
    if state is None:
        return None
    config_stem = state["config_stem"]
    variant = "variant_data" in state
    if config is None:
        config_path = Path(pkg_dir, f"{config_stem}.joints.yaml")
        config = (_load_export_config(config_path) if config_path.is_file()
                  else state.get("variant_config", {}))
    return write_tracked_package(
        pkg_dir, stem, state["options"], config or {},
        variant_base=config_stem if variant else None,
        **(current or state.get("variant_data", {})))
