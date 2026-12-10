"""Settings and freshness for a ROS 2 package exported beside a CAD session."""

import hashlib
import json
from pathlib import Path

from . import jointcfg
from .ros_export import (
    _atomic_write,
    ros_pkg_name,
    ros_urdf_stem,
    write_ros_description_package,
)


def _state_path(pkg_dir, stem):
    return Path(pkg_dir, "urdf", f"{stem}.ros2-package.json")


def _read_state(pkg_dir, stem):
    try:
        return json.loads(_state_path(pkg_dir, stem).read_text(encoding="utf-8"))
    except FileNotFoundError:
        return None


def _fingerprint(pkg_dir, stem, options):
    pkg_dir = Path(pkg_dir).resolve()
    name = ros_pkg_name(stem, options["pkg_name"])
    urdf_name = ros_urdf_stem(name, options["urdf_name"])
    paths = (
        pkg_dir / "urdf" / f"{stem}.urdf",
        pkg_dir.parent / name / "package.xml",
        pkg_dir.parent / name / "urdf" / f"{urdf_name}.urdf",
    )
    try:
        return [hashlib.sha256(path.read_bytes()).hexdigest() for path in paths]
    except OSError:
        return None


def package_status(pkg_dir, stem):
    try:
        state = _read_state(pkg_dir, stem)
        if state is None:
            return {"enabled": False, "up_to_date": False}
        fingerprint = _fingerprint(pkg_dir, stem, state["options"])
        return {"enabled": True, "up_to_date": fingerprint is not None
                and fingerprint == state["fingerprint"]}
    except (OSError, ValueError, KeyError, TypeError):
        return {"enabled": True, "up_to_date": False}


def write_tracked_package(pkg_dir, stem, options, config, *, variant=False, **current):
    def save(fingerprint):
        state = {"options": options, "fingerprint": fingerprint}
        if variant:
            # Variant builds leave the normal build's sidecars alone.
            state["variant_data"] = {**current, "mass_only": sorted(current["mass_only"] or ())}
        _atomic_write(_state_path(pkg_dir, stem), json.dumps(state).encode("utf-8"))

    # A partial or failed write must leave the package eligible for retry.
    save(None)
    source = Path(pkg_dir, "urdf", f"{stem}.urdf")
    source_digest = hashlib.sha256(source.read_bytes()).hexdigest()
    writer_options = dict(options)
    if writer_options["package_revision"] is None:
        writer_options["package_revision"] = config.get("package_revision")
    result = write_ros_description_package(
        pkg_dir, stem, str(Path(pkg_dir).absolute().parent), ros_version=2,
        colors=config.get("colors"), materials=config.get("materials"),
        **writer_options, **current)
    fingerprint = _fingerprint(pkg_dir, stem, options)
    if fingerprint and fingerprint[0] == source_digest:
        save(fingerprint)
    return result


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
