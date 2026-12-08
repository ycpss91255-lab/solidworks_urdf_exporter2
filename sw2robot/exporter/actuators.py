"""Read the optional per-robot actuator profile against the exported URDF."""

from dataclasses import dataclass
from math import isfinite
from pathlib import Path

import yaml


class _UniqueLoader(yaml.SafeLoader):
    def construct_mapping(self, node, deep=False):
        self.flatten_mapping(node)
        result = {}
        for key_node, value_node in node.value:
            key = self.construct_object(key_node, deep=deep)
            if key in result:
                raise ValueError(f"duplicate actuator profile key {key!r}")
            result[key] = self.construct_object(value_node, deep=deep)
        return result


@dataclass(frozen=True)
class Actuator:
    mode: str
    angular: bool
    kp: float
    kd: float
    armature: float | None
    effort: float | None
    velocity: float | None
    lower: float | None
    upper: float | None
    damping: float | None
    friction: float | None
    extras: dict


_MOVABLE = {"revolute", "continuous", "prismatic"}


def _number(entry, joint, key, *, positive=False):
    value = entry[key]
    bound = "positive" if positive else "nonnegative"
    error = f"actuator {joint!r}: {key} must be finite and {bound}"
    try:
        if type(value) not in (int, float):
            raise ValueError(error)
        value = float(value)
    except OverflowError as exc:
        raise ValueError(error) from exc
    if (not isfinite(value)
            or value < 0 or (positive and value == 0)):
        raise ValueError(error)
    return value


def _urdf_number(element, joint, key):
    if element is None or key not in element.attrib:
        return None
    error = f"actuator {joint!r}: URDF {element.tag}.{key} must be finite"
    try:
        value = float(element.attrib[key])
    except ValueError as exc:
        raise ValueError(error) from exc
    if not isfinite(value):
        raise ValueError(error)
    return value


def _limit(entry, joint, key, hard):
    # URDF writers commonly use zero for an unspecified effort or speed cap.
    if hard == 0:
        hard = None
    if hard is not None and (not isfinite(hard) or hard < 0):
        raise ValueError(f"actuator {joint!r}: invalid URDF {key} {hard}")
    if key not in entry:
        return hard
    value = _number(entry, joint, key, positive=True)
    if hard is not None and value > hard:
        raise ValueError(f"actuator {joint!r}: {key} exceeds URDF limit {hard}")
    return value


def read_actuators(pkg_dir, robot_name, root):
    """Return None for legacy exports, or resolved settings for movable joints."""
    path = Path(pkg_dir) / f"{robot_name}.actuators.yaml"
    if not path.is_file():
        return None
    try:
        profile = yaml.load(path.read_text(encoding="utf-8"), Loader=_UniqueLoader)
    except (ValueError, TypeError, yaml.YAMLError) as exc:
        raise ValueError(f"{path.name}: {exc}") from exc
    if (not isinstance(profile, dict) or set(profile) != {"schema_version", "actuators"}
            or profile["schema_version"] != "1.0"
            or not isinstance(profile["actuators"], dict)):
        raise ValueError(f'{path.name}: expected schema_version "1.0" and an actuators mapping')
    entries = profile["actuators"]
    joints = {j.get("name"): j for j in root.findall("joint")
              if j.get("type") in _MOVABLE and j.find("mimic") is None}
    for name in entries:
        if not isinstance(name, str):
            raise ValueError(f"actuator {name!r}: quote joint names parsed as YAML scalars")
        if name not in joints:
            raise ValueError(f"actuator {name!r}: expected a known movable, non-mimic joint")
    return {name: _resolve(name, joint, entries.get(name, {"mode": "passive"}))
            for name, joint in joints.items()}


def _resolve(name, joint, entry):
    mode = entry.get("mode") if isinstance(entry, dict) else None
    angular = joint.get("type") != "prismatic"
    kp, kd, kv, armature = (("kp_Nm_rad", "kd_Nms_rad", "kv_Nms_rad", "armature_kgm2")
                             if angular else ("kp_N_m", "kd_Ns_m", "kv_Ns_m", "armature_kg"))
    if mode == "position":
        required = {kp, kd}
    elif mode == "velocity":
        required = {kv}
    elif mode in ("effort", "passive"):
        required = set()
    else:
        raise ValueError(f"actuator {name!r}: invalid or missing mode {mode!r}")
    allowed = required | {"mode", armature, "effort_limit", "velocity_limit", "extras"}
    for field in entry:
        if field not in allowed:
            raise ValueError(f"actuator {name!r}: {field} is invalid in {mode} mode")
    for field in sorted(required):
        if field not in entry:
            raise ValueError(f"actuator {name!r}: missing {field}")
    extras = entry.get("extras", {})
    if not isinstance(extras, dict):
        raise ValueError(f"actuator {name!r}: extras must be a mapping")
    limit = joint.find("limit")
    dynamics = joint.find("dynamics")
    return Actuator(
        mode, angular,
        _number(entry, name, kp, positive=True) if mode == "position" else 0.0,
        _number(entry, name, kv, positive=True) if mode == "velocity" else
        _number(entry, name, kd) if mode == "position" else 0.0,
        _number(entry, name, armature) if armature in entry else None,
        _limit(entry, name, "effort_limit", _urdf_number(limit, name, "effort")),
        _limit(entry, name, "velocity_limit", _urdf_number(limit, name, "velocity")),
        _urdf_number(limit, name, "lower") if joint.get("type") != "continuous" else None,
        _urdf_number(limit, name, "upper") if joint.get("type") != "continuous" else None,
        _urdf_number(dynamics, name, "damping"), _urdf_number(dynamics, name, "friction"), extras,
    )
