"""Joint configuration: a YAML the user edits to pin down the real kinematics.

Auto mate-based detection can only guess (a concentric mate might be a hinge, a
bolt circle, a bearing or a servo output -- indistinguishable from mates alone).
So ``export`` writes a template listing every mate-connected pair with its mate
types and a suggested joint type; edit it and re-run with ``--config``.

The ``joints`` list IS the kinematic tree: each entry's ``parent``/``child``
defines an edge (child moves relative to parent).  Re-wire ``parent``/``child``
to fix the chain (e.g. make the arm a child of the servo horn so it follows the
horn), and set ``type`` per edge.  Components not listed are attached to the
base with a fixed joint.

Format::

    base: KHFS5                       # base/root link (name or substring)
    joints:
      - parent: KRS3300_scale_12
        child:  small_diameter_hornB_2
        type:   revolute              # fixed | revolute | prismatic | continuous | planar | floating
        # lower: -1.57                 # optional limits (rad/m)
        # upper:  1.57
        # axis_point: [x, y, z]        # optional: override world axis point
        # axis_dir:   [x, y, z]        # optional: world axis / planar normal
        # flip_axis: true              # optional: reverse the + direction (the
        #                              # editor's `f`; lower/upper and mimic
        #                              # here are then in the flipped sense)

A planar joint allows two in-plane translations and rotation about its normal.
Use ``axis_dir`` for a document-frame normal. It defaults to the CAD mate axis
or a coincident/distance plane normal when available, and to document +Z
otherwise. ``axis_point`` sets the plane origin when supplied with the normal. A floating joint has six coordinates
and uses the child frame. Neither type uses scalar limits, mimic or actuators.
The web viewer offers individual pose inputs for their coordinates.

ROS 2 descriptions preserve both joint types. KDL-based robot_state_publisher
does not publish their motion: planar is static and floating is skipped.
Scalar ros2_control controllers
exclude them, and the generated Gazebo launch reports them as unsupported by
URDF-to-SDF spawning. The sensor bridge configuration remains available.
MuJoCo package conversion reports an error for these joints instead of
welding them. MuJoCo's separate floating-base option still applies to the root.

CAD link inertial overrides use URDF link coordinates and SI units::

    inertial:
      fingertip_back_1:
        mass: 0.42                # kg
        com: [0.01, 0.02, 0.03]  # metres
        rpy: [0, 0, 0.1]         # radians
        ixx: 0.002               # kg m^2, about the CoM in the inertial frame
        ixy: 0.0001
        ixz: 0
        iyy: 0.003
        iyz: 0
        izz: 0.004

Omitted fields retain the computed values. The mass panel displays stored
overrides and the current exported values. In CAD mode, POST the same fields
with a displayed ``link`` name to ``/api/set_inertial``. Omitted fields keep their
stored settings, null removes a field override, and ``clear: true`` removes all
overrides for that link. Selecting a target mass or density in the editor releases an
explicit inertial mass. Generated mirror links can have their own overrides.
The resulting tensor must be positive definite and its principal moments must
satisfy the triangle inequality.

An authored base coordinate system supplies the root position and rotation
as drawn. With no authored base frame, the root uses the assembly axes at the
base component's origin. The default is ``up_axis: y``. Opt in with
``up_axis: z`` to map CAD +X/+Y/+Z to URDF +X/+Z/-Y.
For an assembly-aligned root, ``root_rpy`` (radians) applies after this
conversion, followed by ``root_xyz`` and ``root_z_offset`` (metres in the rotated
frame). The exporter warns when these settings would modify an authored frame.
URDF and ROS 2 xacro use the same root pose. Set ``keep_hidden: true``
to export all hidden components as frame-only links. By default, only hidden
components needed to support joints on visible parts are retained.

Prefer ``world_link`` for an extra root fixed to the selected base at a
coordinate system inside a component::

    world_link: "mount <plate-1>"
    world_link_name: module_root

The frame reference uses the same syntax as ``frames:``, including nested
instance paths such as ``mount <module-1/plate-1>``. The coordinate system
supplies the entire root pose. The default link name is ``world`` for a
component frame and the frame's name for an assembly frame.
``root_link_name`` still names the base link under the fixed joint.
Use ``frames:`` when the frame itself needs to be a node referenced by
explicit ``joints:`` entries.

Rename links / joints in the emitted URDF (the web editor writes these when you
rename in the viewer).  Keyed by the COMPONENT link name / the ``parent__child``
joint name. Non-ASCII names are transliterated (測試零件 -> CeShiLingJian),
clashes get _2, _3, and mesh filenames follow the final link name. Legacy
c_... keys still work and print a note. The value is the display name::

    link_names:
      fingertip_back_1: distal          # <link name="distal"> + refs follow
    joint_names:
      fingertip_front_2__fingertip_back_1: distal_joint

Build the half of a symmetric robot that was never modelled: an assembly of
torso + one arm + one leg becomes a whole robot, by reflecting each limb through
the base link's sagittal plane (links, joints, inertials and meshes)::

    mirror_limbs:
      - root: right_arm_0             # the link the limb hangs from
        plane: xz                    # base_link plane: xz (default) | yz | xy
        rename: {right: left}         # substring substitution for the new names

Joint limits carry over unchanged and the axis sign is set so that driving the
generated joint and its twin to the SAME q gives a mirror-symmetric pose.  The
generated links are exact reflections and have no CAD behind them, so anything
genuinely asymmetric on that side (a cable tray, a one-sided gripper) is NOT
modelled; each generated link is listed in the build log.

Build variants: coarser robots from the same model, each collapsed CAD
sub-assembly one link (see :mod:`sw2robot.exporter.variant`; built with
``--variant NAME``, never read by the normal build)::

    variants:
      modules:
        default: no_expand              # auto | expand | no_expand
        subassemblies: {arm-1: expand}
        links:
          leg_left_1:
            origin: {link: leg_left_1__thigh_1}
            joint: {type: revolute, lower: -1.57, upper: 1.57}
        drop_joints: []

Module interface (robot-compiler / NejiNeji).  The emitted URDF renames the root
link to ``base_link`` (= input port / ``from_coords``); override or disable::

    root_link_name: base_link          # set falsy ('') to keep the part's name

Declare output ports (``to_coords``) -- each becomes an empty ``dummy_link`` on a
fixed joint that robot-compiler picks up as a connectable port::

    ports:
      - parent: linkB_2                # tip link the connector hangs off
        xyz: [0, 0, 0.05]              # dummy_link origin in that link's frame
        rpy: [0, 0, 0]                 # orient so +Z = outgoing connector axis
        # name: dummy_link             # optional (auto: dummy_link, dummy_link2..)
"""

from __future__ import annotations

import yaml

from sw2robot._text_io import open_lf

from .geometry import fmt_urdf_num


def yaml_num(v):
    """A float as YAML text that reads back as the same float.

    ``fmt_urdf_num`` (``%.10g``) keeps the value; a dot is added to an
    exponent form (``1e-05`` -> ``1.0e-05``) because YAML 1.1, as PyYAML
    reads it, takes a float without one for a string."""
    s = fmt_urdf_num(v)
    if "e" in s and "." not in s:
        mant, exp = s.split("e")
        s = f"{mant}.0e{exp}"
    return s


def _inline_map(d, keys):
    """A YAML flow-mapping ``{k: v, ...}`` for present float keys, or ''."""
    if not isinstance(d, dict):
        return ""
    parts = [f"{k}: {float(d[k]):g}" for k in keys
             if d.get(k) is not None]
    return "{" + ", ".join(parts) + "}" if parts else ""


def _physics_yaml_lines(j):
    """joints.yaml lines for a joint's optional actuator/physics fields."""
    lines = []
    eff = getattr(j, "effort", None)
    vel = getattr(j, "velocity", None)
    if eff is not None:
        lines.append(f"    effort:   {float(eff):g}")
    if vel is not None:
        lines.append(f"    velocity: {float(vel):g}")
    dyn = _inline_map(getattr(j, "dynamics", None), ("damping", "friction"))
    if dyn:
        lines.append(f"    dynamics: {dyn}")
    saf = _inline_map(getattr(j, "safety", None),
                      ("soft_lower_limit", "soft_upper_limit",
                       "k_position", "k_velocity"))
    if saf:
        lines.append(f"    safety_controller: {saf}")
    cal = _inline_map(getattr(j, "calibration", None), ("rising", "falling"))
    if cal:
        lines.append(f"    calibration: {cal}")
    return lines


def write_template(model, path):
    lines = [
        "# Joint config -- this IS the kinematic tree.  Edit parent/child to",
        "# re-wire the chain and 'type' per edge, then re-run:",
        "#   uv run python -m sw2robot.exporter.export <asm> --config this_file.yaml",
        "# type: fixed | revolute | prismatic | continuous | planar | floating",
        "# Sub-assemblies with moving internals expand automatically;",
        "# override with  expand: [name-substr]  /  no_expand: [name-substr]",
        "# Embedded SW2URDF CoordSys/RefAxis config auto-applies when present;",
        "# set sw2urdf_config: off | require  to disable or enforce it, or",
        "#   sw2urdf_config: sw2urdf_compat  to migrate the add-in's OWN output --",
        "#   authored axis signs and its mass/inertia, instead of re-deriving",
        "# A CAD-only part (a dummy axis) can stay in the tree but export as a",
        "# bare frame -- no visual, no collision, no inertial:",
        "#   frame_only: [<part or link name>, ...]   (editor: the row checkbox)",
        "# A link that is only a coordinate system -- the root, or a grouping",
        "# frame other links hang from (rows below can name it as a parent):",
        "#   frames:",
        "#     - {name: base_link, frame: Origin_global}",
        "#     - {name: rack_01, parent: base_link, frame: 'mount <rack-1>'}",
        "# Named SolidWorks coordinate systems become frame-only links (an",
        "# empty dummy_link on a fixed joint -- no visual/collision/inertial),",
        "# on the part/sub-assembly they were drawn in.  Turn off or pick:",
        "#   coordinate_system_links: off | all | [<CoordSys name>, ...]",
        "# Gazebo sensors for the ROS 2 export's gz_sim.launch.py, each on a",
        "# URDF link (a coordinate-system link puts one exactly where drawn);",
        "# type: imu | contact, topic default /<name>, update_rate default 100:",
        "#   gazebo_sensors:",
        "#     - {name: body_imu, type: imu, link: base_link}",
        "#     - {name: foot_contact, type: contact, link: foot, update_rate: 50}",
        "#   optional pose: [x, y, z, roll, pitch, yaw] in the link's frame",
        "#   (a turned IMU gets its own frame link <name>_frame to report in);",
        "#   a contact sensor's collisions: [<URDF collision name>, ...]",
        "# Per-link <collision> geometry (default: the CAD mesh, as the visual;",
        "# inertia never depends on it).  mode: mesh | hull | coacd | file | none",
        "# plus primitives (link frame, m/rad) that replace or add to it:",
        "#   collision:",
        "#     <link>: {mode: coacd, coacd: {quality: fine, threshold: 0.05}}",
        "#     <link>: {mode: file, file: meshes/<part>_collision.stl}",
        "#     <link>:",
        "#       combine: replace            # or add",
        "#       primitives:",
        "#         - {name: arc_0, type: cylinder, xyz: [0, 0, 0], rpy: [0, 0, 0],",
        "#            radius: 0.01, length: 0.03}   # box: size [x, y, z];",
        "#           # sphere: radius; capsule: radius + length (along local Z)",
        "# Model only half a symmetric robot and generate the rest -- links,",
        "# joints, inertials and meshes reflected through a base_link plane",
        "# (same q on both sides = mirror pose; limits carry over unchanged):",
        "#   mirror_limbs:",
        "#     - {root: right_arm_0, plane: xz, rename: {right: left}}",
        "# Build variants (--variant NAME): the same model with CAD",
        "# sub-assemblies as single links; the normal build ignores them:",
        "#   variants:",
        "#     modules: {default: no_expand, subassemblies: {arm-1: expand}}",
        "# A CAD reference axis can define ONE joint the mates do not show:",
        "#   axis_joints: [{axis: <RefAxis name>, parent: <part>, child: <part>}]",
        "#   (the pair may have no mate at all -- a forgotten constraint)",
        "# Optional per-joint actuator/physics (movable joints only):",
        "#   effort: 5   velocity: 2   dynamics: {damping: 0.1, friction: 0.0}",
        "#   safety_controller: {soft_lower_limit: -1, soft_upper_limit: 1,"
        " k_position: 100, k_velocity: 10}   calibration: {rising: 0.0}",
        f"base: {model.base_link}",
        "joints:",
    ]
    for j in model.joints:
        hint = (" # mates: " + ", ".join(j.mate_types)) if j.mate_types else ""
        if getattr(j, "geo_note", None):
            hint += (" | " if hint else " # ") + j.geo_note
        lines.append(f"  - parent: {j.parent}")
        lines.append(f"    child:  {j.child}")
        lines.append(f"    type:   {j.jtype}{hint}")
        # round-trip the travel range so re-running --config keeps it -- a joint
        # WITHOUT a SolidWorks limit mate (a promoted concentric slide) has no
        # other home for its limits, so omitting them here silently reset it to
        # the default on the next build.  continuous joints have no endpoints.
        if j.jtype in ("revolute", "prismatic") \
                and j.lower is not None and j.upper is not None:
            lines.append(f"    lower: {yaml_num(j.lower)}")
            lines.append(f"    upper: {yaml_num(j.upper)}")
        # round-trip an axis the pair's mates do not give back (a slide found
        # by the closed-loop analysis, say): without it the joint reads back
        # with no axis and silently becomes fixed.  Assembly frame, metres.
        if getattr(j, "axis_for_config", False) and j.sw_axis_dir is not None:
            if j.config_axis_point is not None:
                pt = ", ".join(f"{float(x):.9g}" for x in j.config_axis_point)
                lines.append(f"    axis_point: [{pt}]")
            d = ", ".join(f"{float(x):.9g}" for x in j.sw_axis_dir)
            lines.append(f"    axis_dir: [{d}]")
        # round-trip the mimic coupling: a config rebuild (the editor's path)
        # takes the directed branch, which does NOT re-run the auto four-bar /
        # gear detection -- so without this the auto-detected <mimic> (and its
        # cubic ``poly`` for the ROS 2 loop relay) silently vanishes on the next
        # build.  Loader: resolve_directed reads this dict back verbatim.
        m = getattr(j, "mimic", None)
        if m and m.get("joint"):
            lines.append("    mimic:")
            lines.append(f"      joint: {m['joint']}")
            lines.append(f"      multiplier: {float(m.get('multiplier', 1.0)):g}")
            lines.append(f"      offset: {float(m.get('offset', 0.0)):g}")
            if m.get("poly"):
                poly = ", ".join(repr(float(x)) for x in m["poly"])
                lines.append(f"      poly: [{poly}]")
        # round-trip optional joint physics so editor / hand edits survive a
        # rebuild and a re-extract (the editor rebuilds from this config, which
        # would otherwise drop these -- same reasoning as limits/mimic above).
        lines.extend(_physics_yaml_lines(j))
    # robot-compiler module interface (root is emitted as base_link by default)
    lines.append("")
    lines.append("# --- robot-compiler module interface (optional) ---")
    lines.append("# up_axis: z   # opt in to Z-up when there is no authored base frame")
    lines.append("# root_link_name: base_link   # input port; '' keeps the part name")
    lines.append("# ports:                       # output connectors (-> dummy_link)")
    lines.append("#   - parent: <tip link>       # xyz/rpy in that link's frame,")
    lines.append("#     xyz: [0, 0, 0]           # +Z = outgoing connector axis")
    lines.append("#     rpy: [0, 0, 0]")
    # reference: every mate-connected pair, so the chain can be re-wired
    lines.append("")
    lines.append("# --- all mate-connected pairs (for reference; re-wire above) ---")
    for e in sorted(model.detected_edges, key=lambda x: x["between"]):
        a, b = e["between"]
        lines.append(f"#   {a}  <->  {b}   ({', '.join(e['mates'])})")
    with open_lf(path) as f:
        f.write("\n".join(lines) + "\n")
    return path


def load(path):
    with open(path, encoding="utf-8") as f:
        return yaml.safe_load(f) or {}


def configuration_layers(config):
    """Split the shared settings and the named configuration overlays."""
    shared = dict(config)
    sections = shared.pop("configurations", {})
    if not isinstance(sections, dict) or any(
        not isinstance(name, str) or not name or not isinstance(values, dict)
        for name, values in sections.items()
    ):
        raise ValueError("configurations must map configuration names to setting mappings")
    return shared, sections


def merge_settings(shared, override):
    """Merge mapping keys recursively. Lists and scalar values replace defaults."""
    merged = dict(shared)
    for key, value in override.items():
        if isinstance(value, dict) and isinstance(shared.get(key), dict):
            value = merge_settings(shared[key], value)
        merged[key] = value
    return merged


def configuration_orphans(sections, graph):
    available = set(graph.configurations)
    if graph.configuration:
        available.add(graph.configuration)
    return sorted(sections.keys() - available) if available else []


def for_graph(config, graph):
    return for_configuration(config, graph.configuration)


def for_configuration(config, name):
    shared, sections = configuration_layers(config)
    return merge_settings(shared, sections.get(name, {}))
