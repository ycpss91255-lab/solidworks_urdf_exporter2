"""Write the configured Isaac articulation with the existing USD converter."""

import math


def write_actuated_usd(urdf_path, usd_path, profile):
    try:
        from pxr import Sdf, UsdPhysics
    except ImportError as exc:
        raise ValueError("configured Isaac export requires the usd-core package") from exc

    from skrobot.export.usd import _BASE_JOINTS, urdf_to_usd
    from skrobot.urdf.sanitize import unique_sanitized_names
    from skrobot.utils.urdf import URDF

    urdf = URDF.load(str(urdf_path))
    names = unique_sanitized_names(
        [joint.name for joint in urdf.joints], reserved=_BASE_JOINTS)
    stage = urdf_to_usd(urdf, str(usd_path), auto_gain=False, recompute_inertia=False,
                        drive_stiffness=0.0, drive_damping=0.0)
    for name, spec in profile.items():
        prim = stage.GetPrimAtPath(f"/robot/joints/{names[name]}")
        if not prim:
            raise ValueError(f"actuator {name!r}: joint missing from USD")
        units = "angular" if spec.angular else "linear"
        scale = math.pi / 180 if spec.angular else 1.0
        drive = UsdPhysics.DriveAPI(prim, units)
        drive.CreateStiffnessAttr(spec.kp * scale)
        drive.CreateDampingAttr(spec.kd * scale)
        if spec.effort is not None:
            drive.CreateMaxForceAttr(spec.effort)
        if spec.armature is not None or spec.velocity is not None:
            prim.AddAppliedSchema("PhysxJointAPI")
        if spec.armature is not None:
            prim.CreateAttribute("physxJoint:armature", Sdf.ValueTypeNames.Float).Set(
                spec.armature)
        if spec.velocity is not None:
            prim.CreateAttribute("physxJoint:maxJointVelocity", Sdf.ValueTypeNames.Float).Set(
                spec.velocity / scale)
    stage.GetRootLayer().Save()
