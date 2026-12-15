"""Extract a link/joint model from a SolidWorks assembly document.

Policy: one top-level component = one URDF link.  The link tree is a spanning
tree over the mate-connectivity graph rooted at a base component.

Joint type per tree edge is inferred from the mates connecting the two links:
a **CONCENTRIC** mate (shared cylinder axis) makes the edge **revolute** about
that axis; otherwise the edge is **fixed**.  (This family of assemblies is fully
constrained -- closed loops -- so ``GetRemainingDOFs`` yields no movable DOF;
the concentric-axis heuristic recovers the intended hinges.)

Frames: each link gets an *anchor* frame.  Revolute links anchor a world-aligned
frame on the rotation axis (so the URDF joint rotates the part about the real
hinge line); other links anchor their own component frame.  The mesh is placed
back with the link's ``<visual>`` origin.
"""

from __future__ import annotations

import os
import re
from dataclasses import dataclass, field

import numpy as np
from anyascii import anyascii
from skrobot.coordinates.math import (
    matrix_relative,
    rotation_translation2matrix,
    rpy2homogeneous,
)

from .cad_motion import TOP_LEVEL, apply_locks, locks_by_instance, read_overrides
from .geometry import matrix_to_xyz_rpy, transform_to_matrix
from .inertia import (
    InertialOverrideError,
    normalize_inertial_override,
    solidworks_solid_volume,
)
from .instance_tree import InstanceTree
from .state import (
    AssemblyMate,
    ComponentState,
    CoordinateSystemState,
    GraphState,
    LimitJoint,
    MateEdge,
    MateGeo,
    ReferenceAxisState,
    SolvingMode,
    SourceInfo,
    SubGraph,
)
from .sw2urdf_import import (
    compose_nested_payloads,
    detect_sw2urdf_reference_geometry,
    parse_sw2urdf_payload,
    reconstruct_sw2urdf_config,
    reconstruct_sw2urdf_config_from_payload,
    reconstruct_sw2urdf_config_geometric,
)
from .sw2urdf_import._common import _axis_line, frame_link_key
from .swcom import as_iface, raise_if_dead, safe_call, safe_prop

MATE_TYPES = {0: "COINCIDENT", 1: "CONCENTRIC", 2: "PERPENDICULAR",
              3: "PARALLEL", 4: "TANGENT", 5: "DISTANCE", 6: "ANGLE",
              7: "UNIVERSALJOINT", 8: "SYMMETRIC", 9: "CAMFOLLOWER",
              10: "GEAR", 11: "WIDTH", 12: "LOCKTOSKETCH", 13: "RACKPINION",
              14: "SCREW", 15: "LINEARCOUPLER", 16: "PROFILECENTER",
              17: "SLOT", 18: "PATH", 19: "HINGE", 20: "LOCK"}
CONCENTRIC = 1
LOCK = 20
# Two parts whose distances to 'Origin_global' differ by no more than this are a
# tie, so neither is taken as the base from the SW2URDF marker.
SW2URDF_BASE_TIE_TOLERANCE = 1e-5


def safe_name(raw):
    return _ascii_name(anyascii(str(raw)))


def legacy_safe_name(raw):
    """Apply the ASCII-only naming rule used by older exports."""
    return _ascii_name(raw)


def _ascii_name(raw):
    s = re.sub(r"[^0-9A-Za-z_]+", "_", raw)
    s = s.strip("_")
    if not s or s[0].isdigit():
        s = "c_" + s
    return s


def unique_name(base, used, *, case_sensitive=True):
    """Allocate and reserve a name in traversal order.

    Parameters
    ----------
    base : str
        The name to use when it is still free.
    used : set of str
        Names (or case-folded names) already taken; the allocated name is
        added to it.
    case_sensitive : bool, optional
        Compare names as written (the default, so ``Arm_1`` and ``arm_1``
        are distinct link names).  ``False`` compares them case-folded; use
        it only for names that become file names, which collide on a
        case-insensitive file system such as Windows'.

    Returns
    -------
    str
        ``base``, or ``base_2``, ``base_3`` ... for the first free one.
    """
    def key(name):
        return name if case_sensitive else name.casefold()

    name, suffix = base, 2
    while key(name) in used:
        name = f"{base}_{suffix}"
        suffix += 1
    used.add(key(name))
    return name


# Standard-hardware nomenclature, matched (case-insensitively) against BOTH a
# part's containing library FOLDER and its own name.  A bolt threaded into a
# tapped hole shows up as a concentric mate, which the joint classifier would
# otherwise read as a hinge -- so every screw/nut/washer/pin spawns a spurious
# revolute (and, mate-less mirror copies inherit one from a twin).  CAD does not
# expose a clean "I am a fastener" flag here (these are an in-house purchased-
# parts library, not SolidWorks Toolbox, and the threads are modelled geometry,
# not cosmetic-thread features), so we key off the catalogue naming that the
# library does carry.  EN + JP tokens; the size pattern (M3x6, FS-M3) is the
# unambiguous fastener tell.
# 'screw'/'pin' are bounded so they fire on the hardware noun but NOT on
# compound part names that merely contain them -- NejiNeji's "screwlock" /
# "ScrewRing" connectors and "Pinion" gears are structural, not fasteners.
# 'washer' is not bounded on the left ("lockwasher", "springwasher" are
# hardware) but skips "dishwasher": an appliance whose door and racks move.
_FASTENER_WORD = re.compile(
    r"(?i)(?:bolt|screw(?![a-z])|hex[\s_-]*socket|socket[\s_-]*head|"
    r"(?<!dish)washer|"
    r"[\s_-]nut\b|clinch|self[\s_-]*clinch|rivet|dowel|"
    # 'pin' as a part, not a pin COUNT ("40 pin", "2-pin") or an electrical
    # pin header / connector / socket
    r"(?<![a-z0-9])(?<![0-9][\s_-])pin(?![a-z])"
    r"(?![\s_-]*(?:header|connector|socket))|"
    r"[\s_-]stud\b|fastener|(?<![a-z])vida(?![a-z])|"   # vida = screw (TR)
    r"螺[絲丝栓帽母釘钉]|[墊垫][片圈]|鉚釘|铆钉|"
    r"ねじ|ネジ|ビス|ボルト|ナット|ワッシャ|座金|止めねじ|皿ねじ|"
    r"(?<!\d)ピン(?!ヘッダ|ソケット|コネクタ))")
# e.g. M3x6, M3X8, FS-M3, M4x10 -- a metric size designation, the strongest
# tell.  chr(0xD7) = the full-width multiplication sign some catalogues use
_FASTENER_SIZE = re.compile(
    r"(?i)(?<![a-z0-9])(?:fs[\s_-]*)?m\d+(?:\.\d+)?\s*[x"
    + chr(0xD7) + r"]\s*\d+")
# Asian catalogue code: head letter (P pan, K countersunk, T truss) + end letter
# (A pointed self-tapping, B blunt self-tapping, M machine) + d x L, as servo
# kits list their screws ("PA2x6", "PM2x4", "KB3*8").  Source:
# https://www.ekinsun.com/custom-fasteners/fastener-types-chart/
_FASTENER_CATALOG_CODE = re.compile(
    r"(?i)(?<![a-z0-9])[pkt][abm]\d+(?:\.\d+)?\s*[x*" + chr(0xD7) + r"]\s*\d+")
# MISUMI catalogue numbers used as the part name: CB<d>-<L> socket head cap
# screw, SCB the stainless one ("SCB2.5-6", saved as "SCB2_5_6"), LBNR / SLBNR
# hex nut, CBSS / CBSTS (stainless) the extra-low-head cap screw.  Matched
# as the WHOLE name (an instance suffix "-1" allowed), so a
# board or bracket that merely starts with "CB" stays a part.  Sources:
# https://us.misumi-ec.com/vona2/detail/110100141750/ (CB),
# https://us.misumi-ec.com/vona2/detail/110300239250/ (SCB),
# https://uk.misumi-ec.com/vona2/detail/110300250630/ (SLBNR),
# https://uk.misumi-ec.com/vona2/detail/110302603510/ (CBSS, CBSTS)
# MSSF / MSSFS (stainless) hex-socket set screws, flat end ("MSSF2_3"):
# https://us.misumi-ec.com/vona2/detail/110302679970/ (MSSF)
# A 3D-printed copy of one may carry its material after the code
# ("CB3_8_pla", "SLBNR3_pla"); only a print material is accepted there.
_PRINT_MATERIAL = r"(?:[-_](?:pla|abs|petg|asa|tpu|nylon|pa12|resin))?"
_FASTENER_MISUMI_CODE = re.compile(
    r"(?i)(?:^|[/\\])(?:s?cb(?:ss|sts)?\d+(?:[._]\d+)?[-_]\d+|s?lbnr\d+(?:[._]\d+)?"
    r"|mssfs?\d+(?:[._]\d+)?[-_]\d+)"
    + _PRINT_MATERIAL + r"(?:-\d+)?$")
# MISUMI parts that sit still once assembled though their mates leave them
# free: CIMRS shim rings, threaded on a shaft with only a concentric mate, and
# HBLFSN / HBLFSSW reversing frame brackets, mated to slide in an extrusion
# slot until their bolts are tightened.  The code starts the name (a mirrored
# copy may carry the "ﾐﾗｰ" / "ミラー" prefix); what follows is its size and
# option ("CIMRS4-9-0.2", "HBLFSN6_SEP_3", "HBLFSSW6-SET.stp").  Sources:
# https://us.misumi-ec.com/vona2/detail/110302677870/ (CIMRS),
# https://th.misumi-ec.com/en/vona2/detail/110300442340/ (HBLFSN6),
# https://th.misumi-ec.com/en/vona2/detail/110311296629/ (HBLFSSW6)
_FIXED_MISUMI_CODE = re.compile(
    r"(?i)(?:^|[/\\])(?:ﾐﾗｰ|ミラー)?(?:cimrs|hblfs(?:n|sw))\d+(?![0-9a-z])")
# a bare metric thread call-out used as a stand-alone library folder (e.g. "M3")
_FASTENER_FOLDER_BARE = re.compile(r"(?i)^(?:fs[\s_-]*)?m\d+(?:[\s_-]\w+)*$")
# The size pattern above only fires on the "M4x8" form, but purchased-hardware
# catalogue numbers often carry the thread as a plain delimited field instead
# ("SSFJW8-31-M4-N4"), which would otherwise spawn a spurious revolute per screw.
# Require the WHOLE token to be M<digits>, so longer codes that merely START
# with M ("MB080xxxxxxDNx00", "MRA080BC055DSE00", "MAGNET") are left alone.
# A part of an expanded sub-assembly is named "<instance>/<part>", so the
# token may also start the name's last segment ("unit-1/M3-10-spacer-2").
# A metric thread is at most two digits (M1.6 ... M64); a longer number is a
# model code ("M2006", a geared motor), not a thread.
_FASTENER_THREAD_TOKEN = re.compile(
    r"(?i)(?:^|[\s_/\\-])m\d{1,2}(?:\.\d+)?(?=[\s_-]|$)")
# A lead / ball / feed screw is the DRIVEN shaft of a linear axis, not
# hardware: it spins in its bearings and that rotation is a real motion.  The
# bare 'screw' noun (and its M8x300-style size) would weld it, so these
# compound names in the PART name veto the match.  Not the folder: a library
# folder named "BallScrew" may still hold the bolts that mount it.
_MOTION_SCREW = re.compile(
    r"(?i)(?:lead|ball|feed|trapezoidal|acme)[\s_-]*screw|"
    r"screw[\s_-]*(?:rod|shaft|spindle)|"
    r"送りねじ|送りネジ|ボールねじ|ボールネジ|台形ねじ|リードスクリュー|"
    r"(?:[滾滚]珠|梯形)螺[絲丝]")


def is_fastener_part(name, part_path, extra=None, keep=None):
    """True if ``name``/``part_path`` looks like standard fastener hardware.

    ``extra`` -- additional case-insensitive substrings that also mark a
    fastener (config ``fastener:``); ``keep`` -- substrings that VETO the match
    (config ``not_fastener:``), so a wrongly-caught part stays a real link."""
    hay_name = name or ""
    # part_path is captured on Windows (backslash separators) but the build runs
    # on any OS, so split on BOTH separators rather than os.path (which only
    # honours the host's) -- otherwise the library folder is unreadable on Linux
    folder = ""
    if part_path:
        segs = [s for s in re.split(r"[\\/]+", part_path) if s]
        folder = segs[-2] if len(segs) >= 2 else ""
    hay = f"{folder}/{hay_name}"
    low = hay.lower()
    if keep and any(k.lower() in low for k in keep):
        return False
    if extra and any(e.lower() in low for e in extra):
        return True
    if _MOTION_SCREW.search(hay_name):
        return False
    if (_FASTENER_WORD.search(hay) or _FASTENER_SIZE.search(hay)
            or _FASTENER_CATALOG_CODE.search(hay)
            or _FASTENER_THREAD_TOKEN.search(hay_name)
            or _FASTENER_MISUMI_CODE.search(hay_name)
            or _FIXED_MISUMI_CODE.search(hay_name)):
        return True
    # a leaf part sitting directly in a folder whose whole name is a thread
    # call-out ("Bolt/", "M3/") -- folder is the library category, very reliable
    if folder and _FASTENER_FOLDER_BARE.match(folder):
        return True
    return False


# Motors and servos by catalogue name: Robstride, Dynamixel (XL/XM/XC/XH/XD
# + three digits, MX-), and any brushless motor named by its KV rating.  The
# bare word "motor" counts too, unless the part is a mount or a speed
# controller named after one ("motor_mount", "esc_t_motor_air_40A").
_SERVO_NAME = r"robstride|dynamixel|(?<![a-z])(?:x[lmchd]|mx)[\s_-]?\d{3}"
_SERVO_ASSEMBLY = re.compile(
    r"(?i)(?:x[lmchd]|mx)[\s_,.-]?(?:x[lmchd][\s_,.-]?)?\d{3}[\w,.\s-]{0,16}"
    r"|(?:robstride|dynamixel)[\w,.\s-]{0,16}")
_ACTUATOR_NAME = re.compile(
    r"(?i)" + _SERVO_NAME + r"|(?<![a-z0-9])kv\d{3,}"
    r"|(?<![a-z])motor(?![\s_-]*(?:mount|holder|bracket|base|plate|cover|cap|box))")
# A T-Motor speed controller is named by its current rating ("F35A", "air_40A"),
# and its propellers by the brand ("T-motor-CFProp-15x5"): neither is a motor.
_NOT_ACTUATOR_NAME = re.compile(
    r"(?i)(?<![a-z])esc(?![a-z])|horn|prop|blade|(?<![a-z0-9])(?:f|air[\s_-]?)\d+a(?![a-z0-9])")
# the drive classes of joints no motor turns (Joint.drive)
UNDRIVEN = ("shaft", "hardware", "free")
# a joint counts as on a motor's axis within these (metres, |cos|)
_ACTUATED_AXIS_TOL = 2e-3
_ACTUATED_PARALLEL = 0.999


def is_actuator_part(name, extra=None, keep=None):
    """True if component ``name`` looks like a motor or servo.

    ``extra`` -- substrings that also mark one (config ``actuators:``);
    ``keep`` -- substrings that veto the match (config ``not_actuator:``).
    """
    path = (name or "").split("/")
    own = path[-1]
    low = own.lower()
    if keep and any(k.lower() in low for k in keep):
        return False
    if extra and any(e.lower() in low for e in extra):
        return True
    if _NOT_ACTUATOR_NAME.search(own):
        return False
    # a servo modelled as an assembly (its case and horn as parts): the case
    # is named for the servo only through the sub-assembly that holds it.
    # That sub-assembly must be the servo itself ("XL,XC-330.stp-1"), not a
    # module that merely mounts one ("gimbal_xh430_module-1").
    return bool(_ACTUATOR_NAME.search(own)
                or (len(path) > 1 and _SERVO_ASSEMBLY.fullmatch(path[-2])))


def _on_line(point, direction, line):
    """True if the axis ``(point, direction)`` lies on ``line`` (point, dir)."""
    lp, ld = (np.asarray(v, float) for v in line)
    d = np.asarray(direction, float)
    nd, nl = float(np.linalg.norm(d)), float(np.linalg.norm(ld))
    if nd < 1e-9 or nl < 1e-9:
        return False
    d, ld = d / nd, ld / nl
    if abs(float(d @ ld)) < _ACTUATED_PARALLEL:
        return False
    v = np.asarray(point, float) - lp
    return float(np.linalg.norm(v - ld * float(v @ ld))) <= _ACTUATED_AXIS_TOL


# Pulleys, gears and sprockets carry a motor's turn to another shaft
# ("HTPB50S3M060": a 50-tooth S3M pulley).  Idlers and tensioners only guide
# a belt, and a cap, holder or belt ("S3M219", "60S3M276U") is not a shaft.
_TRANSMISSION_NAME = re.compile(
    r"(?i)pulley|pully|gear|sprocket|htp[bm]\d|(?<=\d)s\dm\d")
_NOT_TRANSMISSION_NAME = re.compile(r"(?i)idler|tensioner|cap|holder|belt|htbn")
# a timing belt: wraps the pulleys, so it lies on their axis, but is no link
# ("S3M219"; MISUMI HTBN "HTBN171S3M-60", whose code also names its pitch)
_BELT_NAME = re.compile(r"(?i)belt|htbn\d|(?<![a-z0-9])s\dm\d+(?![a-z])")
# a belt or gear pair joins two parallel shafts at most this far apart (metres)
_TRANSMISSION_REACH = 0.3


def _mate_lines(comps, adjacency, names):
    """``(point, direction, link)`` for each mate axis on a part in ``names``.

    Adjacency is keyed by component name, which an expanded assembly can
    repeat; of the parts so named, the axis goes to the one nearest it.
    """
    named = {}
    for c in comps:
        if c.name in names:
            named.setdefault(c.name, []).append(c)
    out = []
    for key, rec in adjacency.items():
        if rec.get("axis") is None:
            continue
        p, d = rec["axis"]
        here = np.asarray(p, float)
        for n in key:
            if named.get(n):
                c = min(named[n], key=lambda c: float(
                    np.linalg.norm(np.asarray(c.world)[:3, 3] - here)))
                out.append((p, d, c.link_name))
    return out


def _transmission_lines(comps, adjacency, actuators, lines):
    """The shafts a motor turns through pulleys and gears.

    A pulley or gear is driven when it sits on a motor axis, touches a motor,
    or is named for one ("servo_pulley"); a parallel one within
    ``_TRANSMISSION_REACH`` of a driven one is then taken to share its belt or
    mesh with it.  Belts are rarely mated, so the coupling is read from where
    the parts are, not from mates.  Returns ``(point, direction, part)`` for
    the axes of the driven parts' mates, ``part`` being the pulley's or
    gear's link name.
    """
    names = {c.name for c in comps
             if _TRANSMISSION_NAME.search(c.name.split("/")[-1])
             and not _NOT_TRANSMISSION_NAME.search(c.name.split("/")[-1])}
    if not names:
        return []
    parts = {c.link_name: c for c in comps if c.name in names}
    axes = {n: [] for n in parts}
    for p, d, link in _mate_lines(comps, adjacency, names):
        axes[link].append((p, d))
    touches = {c.link_name for c in comps if c.name in names
               and any(c.name in key and any(m in actuators for m in key
                                             if m != c.name)
                       for key in adjacency)}
    lines = list(lines)
    found = []

    def on_shaft(n):
        return any(_on_line(p, d, ln[:2]) for p, d in axes[n] for ln in lines)

    driven = {n for n in parts
              if axes[n] and (n in touches or on_shaft(n)
                              or re.search(r"(?i)servo|motor",
                                           parts[n].name.split("/")[-1]))}
    todo = list(driven)
    while todo:
        n = todo.pop()
        # every driven part keeps its own axes, even on a line another part
        # already gave: which driver a joint goes to is decided by distance
        new = [(p, d, n) for p, d in axes[n]]
        lines += new
        found += new
        here = np.asarray(parts[n].world)[:3, 3]
        dirs = [np.asarray(d, float) / np.linalg.norm(d) for _, d in axes[n]]
        for m in parts:
            if m in driven or not axes[m]:
                continue
            near = (np.linalg.norm(np.asarray(parts[m].world)[:3, 3] - here)
                    <= _TRANSMISSION_REACH)
            parallel = any(
                abs(float(np.asarray(d, float) @ e)) / np.linalg.norm(d)
                >= _ACTUATED_PARALLEL for _, d in axes[m] for e in dirs)
            if (near and parallel) or on_shaft(m):
                driven.add(m)
                todo.append(m)
    return found


def _fix_joint(j):
    j.jtype, j.lower, j.upper = "fixed", None, None
    j.effort = j.velocity = j.dynamics = j.safety = j.calibration = None
    j.mimic = None


def _actuated_decisions(joints, comps, adjacency, extra=None, keep=None,
                        authored=()):
    """Which movable joints a motor turns: ``({joint: (class, reason)},
    n_motors, n_axes)``, the classes as ``review_joint_drives`` lists them.

    A motor's axes are those of its mates that carry one (the output shaft
    and its bearings) and of the movable joints on the motor itself; to these
    come the shafts it turns through pulleys and gears
    (``_transmission_lines``).  Each axis belongs to the motor, pulley or
    gear it came from, its *driver*.  A movable joint off every axis is
    ``free``: a spacer or clamp left free by its mates turns about no motor
    (so is one driven by a wire or air; list its parts under ``actuators:``).

    A driver turns one joint in each direction it has (``motor``).  The
    others on it -- the motor body free in its mount while the horn turns
    the next link, a clamp or bearing on the shaft a pulley turns -- are
    ``shaft``.  The one that turns is, of the joints that do not carry a
    motor driver on their moving side (the horn's link, not the servo body;
    the propeller, not the motor can), the one that moves the most parts.  A
    joint on several drivers' axes (left and right hips on one line) goes to
    the driver nearest it.  A belt or a fastener is ``hardware``; a joint
    without a recorded world axis is ``unknown``, and one named in
    ``authored`` (an SW2URDF configuration defines it) is ``authored``.
    """
    movable = ("revolute", "continuous", "prismatic")
    actuators = {c.name for c in comps
                 if is_actuator_part(c.name, extra=extra, keep=keep)}
    motor_links = {c.link_name for c in comps if c.name in actuators}
    by_link = {c.link_name: c for c in comps}
    # Drivers are named by LINK: an expanded assembly can hold several parts
    # of one component name (four servos all "XL330-1", one per arm module).
    # the horn of a servo modelled as an assembly turns on its output shaft:
    # its mates give that axis though the horn is not the motor
    horns = {c.name for c in comps
             if len(c.name.split("/")) > 1
             and _SERVO_ASSEMBLY.fullmatch(c.name.split("/")[-2])}
    lines = [(p, d, ln) for p, d, ln in
             _mate_lines(comps, adjacency, actuators | horns)]
    # a motor mated only by faces (a propeller seated by two tangent mates)
    # has no mate axis; the joint the tree gives the motor itself carries it
    for j in joints:
        if j.jtype not in movable or j.sw_axis_dir is None:
            continue
        for end in (j.parent, j.child):
            if end in motor_links:
                lines.append((j.sw_axis_point, j.sw_axis_dir, end))
    lines += _transmission_lines(comps, adjacency, actuators, lines)

    children = {}
    for j in joints:
        children.setdefault(j.parent, []).append(j.child)

    def subtree(link):
        out, todo = set(), [link]
        while todo:
            n = todo.pop()
            if n not in out:
                out.add(n)
                todo += children.get(n, [])
        return out

    def where(link):
        return np.asarray(by_link[link].world)[:3, 3]

    decisions = {}
    groups = {}
    for j in joints:
        if j.jtype not in movable:
            continue
        if j.name in authored:
            decisions[j.name] = ("authored", "defined by the SW2URDF "
                                 "configuration")
            continue
        if j.sw_axis_dir is None:
            decisions[j.name] = ("unknown", "no recorded axis")
            continue
        drivers = {ln[2] for ln in lines
                   if _on_line(j.sw_axis_point, j.sw_axis_dir, ln[:2])}
        child = by_link.get(j.child)
        if child is not None and _BELT_NAME.search(child.name.split("/")[-1]):
            decisions[j.name] = ("hardware", "a belt")
            continue
        if child is not None and getattr(child, "is_fastener", False):
            # a set screw in a pulley's hub lies on its shaft, and turns
            # with it
            decisions[j.name] = ("hardware", "a fastener")
            continue
        if not drivers:
            decisions[j.name] = ("free", "no motor on its axis")
            continue
        pt = np.asarray(j.sw_axis_point, float)
        driver = min(sorted(drivers),
                     key=lambda n: float(np.linalg.norm(where(n) - pt)))
        # one group per driver and DIRECTION: a gimbal joint whose child is
        # the rotor's motor turns about another axis than the rotor does.
        # Parallel axes stay one group -- a motor's or pulley's mounting
        # screws are parallel to its shaft and turn nothing.
        same = groups.setdefault(driver, [])
        d = np.asarray(j.sw_axis_dir, float)
        for g in same:
            e = np.asarray(g[0].sw_axis_dir, float)
            if abs(float(d @ e)) >= _ACTUATED_PARALLEL * float(
                    np.linalg.norm(d) * np.linalg.norm(e)):
                g.append(j)
                break
        else:
            same.append([j])
    for driver, js in ((d, g) for d, gs in groups.items() for g in gs):
        kind = "a motor" if driver in motor_links else "a pulley or gear"
        moving = {j.name: subtree(j.child) for j in js}
        carries = {j.name: driver in motor_links and driver in moving[j.name]
                   for j in js}
        best = min(js, key=lambda j: (carries[j.name], -len(moving[j.name]),
                                      j.name))
        for j in js:
            decisions[j.name] = (
                ("motor", f"turned by {kind} ({driver})") if j is best
                else ("shaft", f"rides with {best.name}"))
    return decisions, len(actuators), len(lines)


def review_joint_drives(joints, comps, adjacency, extra=None, keep=None,
                        authored=()):
    """Tag every movable joint with how likely a motor turns it.

    Sets ``Joint.drive`` to one of ``motor`` (on a motor's axis, or a shaft
    it turns through pulleys or gears), ``authored`` (an SW2URDF joint),
    ``shaft`` (on a driven axis, but another joint there is the one that
    turns), ``hardware`` (a belt or fastener), ``free`` (no motor on its
    axis: most often hardware the mates leave free) or ``unknown`` (no axis
    recorded), and ``Joint.drive_note`` to the reason.  Changes nothing
    else; ``keep_actuated_joints`` acts on the same decisions.
    """
    decisions, _, _ = _actuated_decisions(joints, comps, adjacency,
                                          extra=extra, keep=keep,
                                          authored=authored)
    for j in joints:
        j.drive, j.drive_note = decisions.get(j.name, (None, None))
    return decisions


def keep_actuated_joints(joints, comps, adjacency, extra=None, keep=None,
                         authored=()):
    """Fix every movable joint that no motor turns (config
    ``actuated_joints_only: true``).  See ``_actuated_decisions`` for which
    joints those are.  Returns the names of the joints made fixed."""
    decisions, n_motors, n_lines = _actuated_decisions(
        joints, comps, adjacency, extra=extra, keep=keep, authored=authored)
    fixed = []
    for j in joints:
        cls, why = decisions.get(j.name, (None, None))
        if cls in UNDRIVEN:
            _fix_joint(j)
            fixed.append((j.name, why))
    kept = sum(j.jtype in ("revolute", "continuous", "prismatic")
               for j in joints)
    print(f"      actuated joints only: {n_motors} motor(s), "
          f"{n_lines} driven axis/axes; {kept} movable joint(s) kept, "
          f"{len(fixed)} fixed")
    # every one, so a real joint fixed by mistake can be found and listed
    # under actuators:
    for name, why in fixed:
        print(f"        fixed ({why}): {name}")
    return [n for n, _ in fixed]


def _sw_mass_props(mp):
    """(mass, com3, inertia6) of a part from its SolidWorks ``IMassProperty``.

    The inertia tensor is taken ABOUT THE CENTRE OF MASS, in the part's own
    coordinate axes (the frame the mesh is exported in), in SI units (kg, m,
    kg.m^2).  We reconstruct it from the principal moments + principal axes,
    both of which the classic ``IMassProperty`` exposes::

        I_part = R^T @ diag(Px, Py, Pz) @ R

    where ``R``'s rows are the three principal-axis unit vectors expressed in
    the part frame (SolidWorks returns them as three consecutive triples).
    Returns ``(mass, com, None)`` when a valid mass/COM exist but no inertia
    tensor can be marshalled (mass/COM are kept -- the mass editor uses them --
    and the inertia falls back to the mesh estimate downstream), and
    ``(None, None, None)`` only when even mass/COM are unavailable/degenerate."""
    # Force SI output if this build's interface exposes the toggle
    # (IMassProperty2); the classic IMassProperty is already SI, so the
    # attribute is simply absent and this is a no-op.
    try:
        mp.UseSystemUnits = True
    except Exception:
        pass

    def _arr(names, n):
        # SolidWorks' typelib spells these "Principle*" (sic); some builds
        # expose only that name and some the corrected "Principal*" -- try
        # each, as a property first, then as a no/one-arg method (the getter
        # marshals as a method on certain pywin32/typelib combinations).
        for name in names if isinstance(names, tuple) else (names,):
            v = safe_prop(mp, name)
            if v is None:
                for args in ((), (0,)):
                    try:
                        v = getattr(mp, name)(*args)
                        break
                    except Exception:
                        v = None
            try:
                vals = [float(x) for x in v]
            except (TypeError, ValueError):
                continue
            if len(vals) == n:
                return vals
        return None

    def _axis(k):
        for name in ("PrincipalAxesOfInertia", "PrincipleAxesOfInertia"):
            try:
                vals = [float(x) for x in getattr(mp, name)(k)]
            except Exception:
                continue
            if len(vals) == 3:
                return vals
        return None

    try:
        mass = safe_prop(mp, "Mass")
        mass = float(mass) if mass is not None else None
    except (TypeError, ValueError):
        mass = None
    com = _arr("CenterOfMass", 3)
    if not (mass and mass > 0 and com and np.all(np.isfinite(com))):
        return None, None, None
    com = [float(x) for x in com]
    pm = _arr(("PrincipalMomentsOfInertia", "PrincipleMomentsOfInertia"), 3)
    pax = _arr(("PrincipalAxesOfInertia", "PrincipleAxesOfInertia",
                "IGetPrincipleAxesOfInertia"), 9)
    if pax is None:
        # SolidWorks 2024's late binding gives one axis per call
        # (PrincipleAxesOfInertia(k), k = 0..2), not all nine at once
        rows = [_axis(k) for k in range(3)]
        if all(r is not None for r in rows):
            pax = [x for r in rows for x in r]
    if pm and pax and np.all(np.isfinite(pm)) and np.all(np.isfinite(pax)):
        R = np.asarray(pax, float).reshape(3, 3)  # rows = principal axes (part frame)
        I = R.T @ np.diag(pm) @ R                   # tensor about COM, part axes
        inertia6 = (float(I[0, 0]), float(I[0, 1]), float(I[0, 2]),
                    float(I[1, 1]), float(I[1, 2]), float(I[2, 2]))
        return mass, com, inertia6
    # 9-element tensor about the COM, straight from the API -- some builds
    # give this where the principal decomposition is not marshallable
    t9 = _arr(("MomentOfInertia", "GetMomentOfInertia"), 9)
    if t9 and np.all(np.isfinite(t9)):
        I = np.asarray(t9, float).reshape(3, 3)
        # SolidWorks' products are +int xy dm, URDF's (and the tensor the
        # principal path builds) -int xy dm: off the diagonal it is negated
        inertia6 = (float(I[0, 0]), -float(I[0, 1]), -float(I[0, 2]),
                    float(I[1, 1]), -float(I[1, 2]), float(I[2, 2]))
        return mass, com, inertia6
    # no usable tensor: keep mass + COM (the mass editor / rescale still use
    # them); the inertia falls back to the mesh estimate downstream
    return mass, com, None


def _sw_mass_overridden(mp):
    """Did the user manually override mass properties on this part in the
    SolidWorks "Override Mass Properties" dialog?

    When true, the reported ``Mass`` is a deliberate user value rather than the
    material/geometry default, so the mass editor must not flag it as unset.
    The override booleans live on different interface versions under different
    names, so probe each defensively (``safe_prop`` returns None on a missing
    attribute); any one being set counts as an override."""
    return any(bool(safe_prop(mp, a)) for a in (
        "OverrideMass", "OverrideCenterOfMass", "OverrideMomentsOfInertia"))


def _read_part_props(md, is_assembly=False):
    """``(material, density, sw_dict|None)`` read straight from a component's doc.

    ``md`` is an ``IModelDoc2`` of the component -- a ``.SLDPRT``, or a
    ``.SLDASM`` when the link is a sub-assembly (``is_assembly``).  ``sw_dict``
    is ``{"mass","com","inertia"}`` in that document's own frame (SI, the frame
    its mesh is exported in) or None when the SolidWorks-native mass properties
    are unavailable.  All lookups are best-effort: any failure just leaves that
    field None."""
    material = density = appearance = None
    if not is_assembly:
        material, density = _part_material(md)
        appearance = _part_appearance(md)
    return material, density, _sw_props_of(md), appearance


def _part_appearance(md):
    """The SolidWorks APPEARANCE of a part (its ``.p2m``), as the path under
    the ``materials`` library folder (``metal/aluminum/satin finish
    aluminum``), or None.

    Read with ``IModelDocExtension.GetRenderMaterials2(swThisDisplayState)``;
    the first appearance is the part-level one on every part checked (a
    part-only colour comes back as ``color.p2m``, which :mod:`pbr` treats as
    "unknown finish").  The appearance is the one thing that tells a PBR
    renderer chrome from ABS -- see :mod:`sw2robot.exporter.pbr`.
    Best-effort: any COM failure leaves it None."""
    try:
        ext = as_iface(md, "IModelDoc2").Extension
        ext = as_iface(ext, "IModelDocExtension")
        mats = ext.GetRenderMaterials2(1, None)        # swThisDisplayState
    except Exception:
        return None
    if not mats:
        return None
    for mat in mats:
        try:
            name = getattr(mat, "FileName", None)
        except Exception:
            name = None
        if not name:
            continue
        name = str(name).replace("\\", "/")
        marker = "/materials/"
        i = name.lower().rfind(marker)
        if i >= 0:
            name = name[i + len(marker):]
        if name.lower().endswith(".p2m"):
            name = name[:-4]
        return name
    return None


_SW_THIS_CONFIGURATION = 1      # swInConfigurationOpts_e.swThisConfiguration


def component_appearance_color(ct):
    """RGBA (0..1) of an appearance set ON the component ``ct`` in its parent
    assembly, or None when the component shows its part's own appearance.

    A component-level appearance lives in the parent assembly's display state,
    not in the part document, so neither the part's ``GetRenderMaterials2``
    nor the per-part mesh sees it (fork issue #66).  It is read from the
    component itself: ``HasMaterialPropertyValues`` says whether there is one,
    and ``GetMaterialPropertyValues2(swThisConfiguration)`` (falling back to
    the ``MaterialPropertyValues`` property) gives ``[R, G, B, ambient,
    diffuse, specular, shininess, transparency, emission]``, colours 0..1 and
    -1 for "not set".  Best-effort: any COM failure leaves it None."""
    if ct is None:
        return None
    if safe_call(ct, "HasMaterialPropertyValues") is False:
        return None
    vals = safe_call(ct, "GetMaterialPropertyValues2",
                     _SW_THIS_CONFIGURATION, None)
    if not _material_values_set(vals):
        vals = safe_prop(ct, "MaterialPropertyValues")
    if not _material_values_set(vals):
        return None
    rgb = [float(v) for v in list(vals)[:3]]
    alpha = 1.0
    try:
        transparency = float(list(vals)[7])
        if 0.0 <= transparency <= 1.0:
            alpha = 1.0 - transparency
    except (IndexError, TypeError, ValueError):
        pass
    return [*rgb, alpha]


def _material_values_set(vals):
    """Do ``vals`` (a MaterialPropertyValues array) carry a real colour?"""
    try:
        rgb = [float(v) for v in list(vals)[:3]]
    except (TypeError, ValueError):
        return False
    return len(rgb) == 3 and all(0.0 <= v <= 1.0 for v in rgb)


def _part_material(md):
    """``(material name, density)`` of a PART, or ``(None, None)``.

    Assemblies are deliberately excluded: an assembly's ``Density`` is just its
    total mass over its total volume -- 123 kg/m3 for one real torso, because a
    zero-density envelope body inflates the volume -- which is meaningless as a
    material and actively harmful if it ever reached the mesh-estimate fallback.
    The MASS of an assembly is read all the same; only this is part-only."""
    material = density = None
    try:
        pd = as_iface(md, "IPartDoc")
        res = pd.GetMaterialPropertyName2("", "")
        if isinstance(res, (tuple, list)):
            res = next((x for x in res if x), None)
        material = str(res) if res else None
    except Exception:
        pass
    try:
        mp = _mass_property(md)
        d = getattr(mp, "Density", None)
        if d and d > 1.0:               # kg/m^3
            density = float(d)
    except Exception:
        pass
    return material, density


def _mass_property(md):
    """``IMassProperty`` of a document (part OR assembly)."""
    mdoc = as_iface(md, "IModelDoc2")
    ext = as_iface(mdoc.Extension, "IModelDocExtension")
    mp = ext.CreateMassProperty
    return mp() if callable(mp) else mp


def _sw_props_of(md):
    """``{"mass","com","inertia"[, "overridden"]}`` in the DOCUMENT's own frame,
    or None.

    ``CreateMassProperty`` works the same on an assembly document as on a part,
    and returns the assembly's totals in ITS own coordinate system -- which is
    the frame that sub-assembly's mesh is exported in, exactly as for a part.
    That matters because a link is very often a sub-assembly: on one humanoid
    every one of its 21 links was, so skipping them left every link with no
    SolidWorks mass at all and the whole robot fell back to convex-hull
    estimates (one 12.36 kg torso came out as 37.51 kg, and drifted between runs
    with the meshes it was derived from)."""
    try:
        mp = _mass_property(md)
        mass, com, inertia6 = _sw_mass_props(mp)
        sw = None
        if mass is not None:
            sw = {"mass": mass, "com": com, "inertia": inertia6}
        # a manual SW mass-properties override means the mass is a deliberate
        # value, not the material/geometry default -- the mass editor must not
        # flag it (see _sw_mass_overridden)
        if _sw_mass_overridden(mp):
            sw = (sw or {})
            sw["overridden"] = True
        return sw
    except Exception:
        return None


@dataclass
class Component:
    name: str
    link_name: str
    part_path: str | None
    is_subassembly: bool
    world: np.ndarray            # 4x4 component local->world (assembled pose)
    fixed: bool
    dof: int
    mesh_file: str | None = None
    visual_xyz: list = field(default_factory=lambda: [0, 0, 0])
    visual_rpy: list = field(default_factory=lambda: [0, 0, 0])
    material: str | None = None      # SolidWorks material name
    density: float | None = None     # kg/m^3 from that material
    # the SolidWorks appearance (.p2m under the materials library, e.g.
    # 'metal/aluminum/satin finish aluminum'); what the PBR export keys on
    appearance: str | None = None
    # one RGBA (0..1) for the part when its mesh has no colour, or the
    # appearance set on this component in its parent assembly (which the
    # per-part mesh does not carry) -- graph.json ``color``; written as the
    # URDF <visual> <material>
    color: list | None = None
    # the SolidWorks configuration this INSTANCE references.  Two instances of
    # one part file can reference different configurations with different
    # geometry (a length-configured tube: '180cm_shoulder_L120' vs
    # '180cm_wrist_L75') -- sharing one mesh/mass across them renders both as
    # the same variant, so exports must key on (part_path, configuration)
    configuration: str | None = None
    # SolidWorks-native mass properties (part-local frame, SI), preferred over
    # the mesh estimate when present -- see skrobot.utils.inertia.transform_inertial
    sw_mass: float | None = None              # kg
    sw_com: list | None = None                # centre of mass [x,y,z] (m)
    sw_inertia: list | None = None            # (ixx,ixy,ixz,iyy,iyz,izz) about COM
    # True when the user manually overrode mass properties in SolidWorks'
    # "Override Mass Properties" dialog: the sw_mass is then a deliberate value,
    # not the material/geometry default -- so the mass editor must not flag it.
    sw_mass_overridden: bool = False
    # basename(s) of the part file this component's mass properties were taken
    # from because it is a SolidWorks MIRROR COPY that lost its source's
    # per-body materials / mass override -- see exporter.mirror.  Provenance
    # only: the values themselves are already in sw_mass/sw_com/sw_inertia.
    mass_inherited_from: str | None = None
    # link_name this component was generated from by reflecting a whole limb
    # through the robot's sagittal plane (config `mirror_limbs:`, see
    # exporter.limb_mirror).  Set only on GENERATED links -- they have no CAD
    # behind them, so nothing downstream should treat them as extracted parts.
    mirrored_from: str | None = None
    # set when a per-link density override (config / web editor) should drive
    # the inertial, overriding the SolidWorks-native values
    density_override: bool = False
    # volume (m^3) of the solid behind sw_mass, taken from the SolidWorks
    # mass and material density before a density override replaces the latter
    # (see inertia.solidworks_solid_volume); None when it cannot be derived
    sw_volume: float | None = None
    # per-link target mass (kg): the inertial is rescaled to this exact weight
    # (config `masses:` / the web editor), mutually exclusive with a density
    # override -- see skrobot.utils.inertia.rescale_inertial_to_mass
    mass_target: float | None = None
    # a complete <inertial> to emit as-is, already in the LINK frame:
    # {'mass': kg, 'com': [x,y,z], 'inertia': (ixx,ixy,ixz,iyy,iyz,izz)}.
    # Set by `sw2urdf_config: sw2urdf_compat` from the add-in's own payload so
    # migrated URDF keeps SW2URDF's physics instead of a mesh estimate.
    inertial_override: dict | None = None
    # Partial joints.yaml settings in the final working link frame.
    cad_inertial: dict | None = None
    cad_inertial_reframe: tuple | None = None
    # standard hardware (screw/bolt/nut/washer/pin): weld it FIXED to whatever it
    # fastens and never let it be a tree parent -- see is_fastener_part
    is_fastener: bool = False
    # a child of an EXPANDED sub-assembly that is fixed to that sub-assembly's
    # own frame (Fix, or mated to its origin): the part the rest of the unit
    # moves relative to.  When the unit has no mates outside, the tree hangs it
    # from here -- not from whichever child sits nearest -- see _expand_one
    sub_anchor: bool = False
    # the expanded instances whose frame this child is fixed to: its own
    # sub-assembly, and each enclosing one whose frame-fixed child was the
    # sub-assembly this child came from -- see _lock_mate_less_children
    frame_anchor_of: tuple = ()
    # mass-only: emit <inertial> but no <visual>/<collision>, and lump the
    # inertial into the fixed parent on export (config `mass_only:` / the editor)
    mass_only: bool = False
    # frame-only: emit the link as a bare coordinate frame -- no <visual>, no
    # <collision>, no <inertial>.  For a part that exists in CAD only to carry a
    # frame or an axis (a 'dummy_axis'), whose shape AND weight are fictional.
    # Unlike mass_only this is allowed on a movable link: the point is that the
    # part is not real, so there is no honest mass to keep.
    # (config `frame_only:` / the editor's per-link checkbox)
    frame_only: bool = False
    cad_frame: str | None = None
    # a ``name`` for this link's <collision> elements: set on the parts of a
    # build variant's link, so each folded collision still says which part it
    # came from (a Gazebo contact sensor on that part selects them by it)
    collision_name: str | None = None
    # the link's collision geometry from the joint config's ``collision:``
    # (a sw2robot.exporter.collision.LinkCollision); None = the CAD mesh, as
    # the visual.  It never feeds the inertial.
    collision: object | None = None
    solving: SolvingMode | None = None


@dataclass
class Joint:
    name: str
    parent: str
    child: str
    jtype: str
    xyz: list = field(default_factory=lambda: [0, 0, 0])
    rpy: list = field(default_factory=lambda: [0, 0, 0])
    axis: list | None = None
    lower: float | None = None
    upper: float | None = None
    # actuator limits: None -> the URDF writer's defaults (effort 10, velocity 3.14)
    effort: float | None = None
    velocity: float | None = None
    # optional URDF joint physics (set via joints.yaml or the editor overlay);
    # each is None when unset so the element is simply omitted:
    #   dynamics    -> <dynamics damping= friction=>
    #   safety      -> <safety_controller soft_lower_limit= soft_upper_limit=
    #                                     k_position= k_velocity=>
    #   calibration -> <calibration rising= falling=>
    dynamics: dict | None = None
    safety: dict | None = None
    calibration: dict | None = None
    mate_types: list = field(default_factory=list)
    # mimic coupling (closed-loop / geared): {joint, multiplier, offset}
    mimic: dict | None = None
    # debug: the SolidWorks concentric-axis line in WORLD coords (revolute only)
    sw_axis_point: list | None = None
    sw_axis_dir: list | None = None
    # the axis is not what the pair's edge gives a joints.yaml row, so the
    # template writes it (axis_point/axis_dir) to read back the same joint;
    # the point is the joint origin actually used, in WORLD coords
    axis_for_config: bool = False
    config_axis_point: list | None = None
    # human-readable reason from the geometric classifier (template comment)
    geo_note: str | None = None
    # how likely a motor turns this movable joint (review_joint_drives):
    # motor / authored / shaft / hardware / free / unknown, and why
    drive: str | None = None
    drive_note: str | None = None
    reference_axis: str | None = None
    # the build turns the axis around when the row's parent and child are
    # swapped (a limit mate's axis, oriented for the child: _oriented_limit),
    # so the joint value keeps its motion without converting the row; see
    # JointsDoc.reverse_row
    axis_follows_child: bool = False
    # the position in the config's joints: list of the row this joint was
    # built from; None for a joint no row made
    row: int | None = None


@dataclass
class Port:
    """An output connection port (robot-compiler / NejiNeji ``to_coords``).

    Emitted as an empty ``dummy_link`` attached by a fixed joint to a tip link.
    ``xyz``/``rpy`` are in ``parent_link``'s frame; the port's +Z should point
    along the outgoing connector axis (robot-compiler auto-aligns on +Z).
    ``parent_link`` holds the component link name; the URDF writer remaps it if
    it is the root (-> ``base_link``)."""
    name: str
    parent_link: str
    xyz: list = field(default_factory=lambda: [0, 0, 0])
    rpy: list = field(default_factory=lambda: [0, 0, 0])
    # optional explicit fixed-joint name; the URDF writer auto-derives one from
    # ``name`` when this is empty.
    joint_name: str = ""
    cad_frame: str | None = None
    cad_owner: str | None = None


@dataclass
class RobotModel:
    name: str
    components: list
    joints: list
    base_link: str
    detected_edges: list = field(default_factory=list)
    # robot-compiler module interface: output ports + the URDF name the root
    # link is written as (the convention is ``base_link`` = input port).
    ports: list = field(default_factory=list)
    root_link_name: str = "base_link"
    # closed-loop (four-bar / parallel) data for the runtime-IK relay:
    # {closures:[{link_a,link_b,point,axis}], dependent:[...], independent:[...]}
    loop_closures: dict | None = None
    # link names an SW2URDF config declares as members of their parent link
    # (several loose components per link): the writer lumps them so the URDF
    # has the link granularity the config author intended.
    lumped_links: list = field(default_factory=list)
    up_axis: str = "y"
    root_frame: str = ""
    authored_root: bool = False
    # Graph instance paths bound to configured SW2URDF visuals.
    configured_components: set[str] = field(default_factory=set)
    # CAD reference lines expressed in the owning URDF link frame.
    reference_axes: list = field(default_factory=list)
    authored_root_frame_name: str | None = None
    dropped_hidden: list[str] = field(default_factory=list)
    cad_from_root: np.ndarray | None = None
    root_frame_name: str | None = None
    # the config's `joint_names:` keyed by joint id (jointref.JointIndex):
    # a key naming a reversed row's pair is moved to the row's id
    joint_names: dict = field(default_factory=dict)


_NOTED_SHADOWED_LEGACY_KEYS = set()


def legacy_link_aliases(comps):
    """Map old ASCII-only link keys of non-ASCII parts to their components.

    Before non-ASCII names were transliterated, ``座標系1-3`` became
    ``c_1_3``.  Such old keys keep resolving to their part.  Parts named in
    ASCII have no alias: their link name never changed.

    An old key that is also the current name of another part cannot be an
    alias -- the current name wins -- and a note says so once, so a config
    written before the change does not silently land on the other part.

    Parameters
    ----------
    comps : list of Component
        The components, in extraction order (the order old suffixes were
        allocated in).

    Returns
    -------
    dict
        ``{old key: Component}`` for the unambiguous old keys.
    """
    current = {}
    for c in comps:
        for name in (c.name, c.link_name):
            current.setdefault(name, c)
    used, aliases = set(), {}
    for comp in comps:
        old = unique_name(legacy_safe_name(comp.name), used, case_sensitive=True)
        if old == comp.link_name or str(comp.name).isascii():
            continue
        owner = current.get(old)
        if owner is None:
            aliases[old] = comp
        elif owner is not comp:
            key = (old, comp.name, owner.name)
            if key not in _NOTED_SHADOWED_LEGACY_KEYS:
                _NOTED_SHADOWED_LEGACY_KEYS.add(key)
                print(f"note: '{old}' was the old link name of part "
                      f"'{comp.name}' (now '{comp.link_name}'), but it is "
                      f"now the link name of part '{owner.name}'; a config "
                      f"key '{old}' refers to '{owner.name}'.  Use "
                      f"'{comp.link_name}' for '{comp.name}'.")
    return aliases


def _note_legacy_link(comp, old):
    if not isinstance(comp, Component):
        return
    noted = getattr(comp, "_noted_legacy_links", None)
    if noted is None:
        noted = comp._noted_legacy_links = set()
    if old not in noted:
        print(f"note: joints.yaml key '{old}' is the old name of link "
              f"'{comp.link_name}'; use '{comp.link_name}'")
        noted.add(old)


def canonical_link_key(ref, aliases):
    comp = aliases.get(ref)
    if comp is None:
        return ref
    _note_legacy_link(comp, ref)
    return comp.link_name


def canonical_link_overrides(comps, overrides):
    """Resolve old mapping keys, preferring explicitly supplied current keys."""
    aliases = legacy_link_aliases(comps) if overrides else {}
    resolved = {}
    for key, value in overrides.items():
        current = canonical_link_key(key, aliases)
        if key == current or current not in overrides:
            resolved[current] = value
    return resolved


def _match_component(comps, ref, aliases=None):
    """Resolve a config reference (link name, exact or substring) to Name2."""
    for c in comps:
        if c.link_name == ref or c.name == ref:
            return c.name
    if aliases is None:
        aliases = legacy_link_aliases(comps)
    if ref in aliases:
        _note_legacy_link(aliases[ref], ref)
        return aliases[ref].name
    for c in comps:
        if ref in c.link_name or ref in c.name:
            return c.name
    return None


def _collapsed_ref_candidates(comps, ref):
    """Preserved sub-assemblies whose expanded child name is referenced.

    ``joints.yaml`` is intentionally authored against the fully-expanded tree.
    When a later build keeps a CAD sub-assembly collapsed with ``no_expand``,
    entries such as ``arm-1/plate-1`` or ``arm_1__plate_1`` should still point
    at the preserved ``arm-1`` component instead of being treated as missing.
    """
    raw = str(ref)
    safe = safe_name(raw)
    out = []
    for c in comps:
        prefs = (
            c.name + "/",
            safe_name(c.name) + "/",
            c.link_name + "__",
        )
        if raw.startswith(prefs) or safe.startswith(c.link_name + "__"):
            out.append(c.name)
    if not out:
        for old, comp in legacy_link_aliases(comps).items():
            if raw.startswith(old + "__"):
                _note_legacy_link(comp, old)
                out.append(comp.name)
    return out


def _collapsed_anchor_for(comps, ref):
    cands = _collapsed_ref_candidates(comps, ref)
    return sorted(cands, key=lambda c: (-len(c), c))[0] if cands else None


def _expanded_members(comps, ref):
    """Components inside the expanded sub-assembly ``ref`` names.

    A joints.yaml written by a build that kept a sub-assembly whole names it
    by its link name (``leg_1__foot_1``) or instance path (``leg-1/foot-1``).
    Once a later build expands that sub-assembly, no component carries the
    name; its parts are named below it (``leg_1__foot_1__horn_1``).

    Parameters
    ----------
    comps : list of Component
        The model's components.
    ref : str
        A joints.yaml link reference.

    Returns
    -------
    list of str
        Name2 of every component below ``ref``, in ``comps`` order; empty when
        a component matches ``ref`` exactly or nothing sits below it.
    """
    raw = str(ref)
    if any(c.link_name == raw or c.name == raw for c in comps):
        return []
    link_prefix = safe_name(raw) + "__"
    path_prefix = raw + "/"
    return [c.name for c in comps
            if c.link_name.startswith(link_prefix)
            or c.name.startswith(path_prefix)]


def _expanded_anchor(comps, ref):
    """The part an expanded sub-assembly ``ref`` names is fixed by.

    A build that keeps a sub-assembly whole gives its link the sub-assembly's
    own frame, which is the frame of the child fixed to it (Fix, or mated to
    its origin).  Once the sub-assembly is expanded, that child is the part
    the same reference means.

    Parameters
    ----------
    comps : list of Component
        The model's components.
    ref : str
        A link reference, such as a joints.yaml ``base:``.

    Returns
    -------
    Component or None
        The member fixed to the sub-assembly's frame (standard hardware
        last, then by name); None when ``ref`` names no expanded
        sub-assembly or none of its members is fixed to its frame.
    """
    members = _expanded_members(comps, ref)
    if not members:
        return None
    parts = members[0].split("/")
    inst = None
    for k in range(len(parts) - 1, 0, -1):
        prefix = "/".join(parts[:k])
        if all(m.startswith(prefix + "/") for m in members):
            inst = prefix
            break
    if inst is None:
        return None
    member_set = set(members)
    anchors = [c for c in comps
               if c.name in member_set and inst in c.frame_anchor_of]
    if not anchors:
        return None
    return min(anchors, key=lambda c: (bool(c.is_fastener), c.name))


def _edge_has_axis(rec):
    """Whether a mate edge carries a motion axis a movable joint can use.

    The same sources ``_config_parent_map`` reads a configured joint's axis
    from: a limit / declared joint, a CAD reference axis, the concentric mate
    axis, or the axis the mate geometry leaves free.
    """
    if rec.get("limit_joint") or rec.get("reference_axis"):
        return True
    if rec.get("axis") is not None:
        return True
    if not rec.get("mates"):
        return False
    try:
        geo = classify_edge_geo(rec["mates"])
    except Exception:
        return False
    return bool(geo) and geo[1] is not None


def _bind_expanded(members, others, adjacency, movable, ref, other_ref, *, prefer_axis=False):
    """Pick the member of an expanded sub-assembly a joint row means.

    The row's joint is the mate that carries the sub-assembly to the row's
    other end, so the member mated to that end is the one the joint binds to
    (a servo horn, not the first-listed screw).  For a movable row the mate
    must carry an axis.

    Parameters
    ----------
    members : list of str
        Name2 of the expanded sub-assembly's components.
    others : list of str
        Name2 candidates for the row's other end.
    adjacency : dict
        ``frozenset((a, b)) -> mate edge record``.
    movable : bool
        Whether the row's type is revolute / continuous / prismatic.
    prefer_axis : bool
        For an inferred type, prefer an axial mate when one is available.
    ref, other_ref : str
        The row's references, for the warnings.

    Returns
    -------
    str or None
        The chosen member, or None when no member mates with the other end.
    """
    other_set = set(others)
    hits = []
    for m in members:
        for o in others:
            rec = adjacency.get(frozenset((m, o)))
            if rec is None or m in other_set:
                continue
            if movable and not _edge_has_axis(rec):
                continue
            hits.append(m)
            break
    if prefer_axis:
        axial = [m for m in hits if any(
            _edge_has_axis(adjacency.get(frozenset((m, o)), {})) for o in others
        )]
        hits = axial or hits
    if not hits:
        need = "a mate with an axis" if movable else "a mate"
        print(f"      WARN: joint config '{ref}' names an expanded "
              f"sub-assembly, and none of its {len(members)} parts has "
              f"{need} to '{other_ref}'")
        return None
    if len(hits) > 1:
        print(f"      WARN: joint config '{ref}' names an expanded "
              f"sub-assembly with {len(hits)} parts mated to '{other_ref}' "
              f"({', '.join(hits)}); using '{hits[0]}' -- name the part "
              "in joints.yaml to choose another")
    return hits[0]


def _resolve_row_end(comps, ref, aliases):
    """``(Name2 candidates, expanded)`` for one end of a joint row."""
    members = _expanded_members(comps, ref)
    if members:
        return members, True
    name = _match_component(comps, ref, aliases) or _collapsed_anchor_for(comps, ref)
    return ([name] if name else []), False


def _num(v):
    """Coerce a YAML scalar to float, or None if absent / unparseable."""
    if v is None:
        return None
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def _subdict(src, keys):
    """Pull ``keys`` out of mapping ``src`` as floats; None if none are present."""
    if not isinstance(src, dict):
        return None
    d = {k: _num(src.get(k)) for k in keys if _num(src.get(k)) is not None}
    return d or None


# URDF joint-physics sub-elements and their attribute names, in write order.
_DYNAMICS_KEYS = ("damping", "friction")
_SAFETY_KEYS = ("soft_lower_limit", "soft_upper_limit", "k_position", "k_velocity")
_CALIBRATION_KEYS = ("rising", "falling")


def physics_from_cfg(j):
    """Extract optional joint-physics from a joints.yaml ``joints`` entry.

    Returns ``{effort, velocity, dynamics, safety, calibration}`` with any
    unset field left as None, so a plain config entry adds nothing.  Accepts
    ``safety_controller`` (the URDF spelling) or ``safety`` as an alias."""
    return {
        "effort": _num(j.get("effort")),
        "velocity": _num(j.get("velocity")),
        "dynamics": _subdict(j.get("dynamics"), _DYNAMICS_KEYS),
        "safety": _subdict(j.get("safety_controller") or j.get("safety"),
                           _SAFETY_KEYS),
        "calibration": _subdict(j.get("calibration"), _CALIBRATION_KEYS),
    }


def resolve_directed(comps, joints_cfg, adjacency=None, row_index=None):
    """Config 'joints' -> ordered list of directed edges.

    Each entry uses ``parent``/``child`` (preferred, defines the kinematic
    chain) or legacy ``between: [parent, child]``.  Returns dicts with resolved
    component Name2 plus type/limits/axis overrides.

    An end naming a sub-assembly this build expanded (a row written by a build
    that kept it whole) binds to the part whose mate carries the joint to the
    row's other end -- see ``_bind_expanded``.  ``adjacency`` supplies those
    mates; without it such an end resolves by substring, as any other name.

    ``row_index`` (``{id(row): position in the config's joints: list}``)
    tags each edge with the row it came from (``"row"``), so a built joint
    can be traced back to the row that made it."""
    out = []
    aliases = legacy_link_aliases(comps) if joints_cfg else {}
    for j in joints_cfg or []:
        if "parent" in j and "child" in j:
            pa, ca = j["parent"], j["child"]
        elif j.get("between") and len(j["between"]) == 2:
            pa, ca = j["between"][0], j["between"][1]
        else:
            continue
        np_ = _match_component(comps, pa, aliases) or _collapsed_anchor_for(comps, pa)
        nc = _match_component(comps, ca, aliases) or _collapsed_anchor_for(comps, ca)
        if adjacency is not None:
            # a row that states its own axis needs only a mate, not one
            # with an axis
            movable = (j.get("type") in _MOVABLE_TYPES
                       and j.get("axis_dir") is None)
            prefer_axis = j.get("type") == "from_cad" and j.get("axis_dir") is None
            p_cands, p_exp = _resolve_row_end(comps, pa, aliases)
            c_cands, c_exp = _resolve_row_end(comps, ca, aliases)
            if p_exp:
                np_ = _bind_expanded(p_cands, c_cands, adjacency, movable,
                                     pa, ca, prefer_axis=prefer_axis) or np_
                p_cands = [np_] if np_ else p_cands
            if c_exp:
                nc = _bind_expanded(c_cands, p_cands, adjacency, movable,
                                    ca, pa, prefer_axis=prefer_axis) or nc
        if np_ and nc and np_ == nc:
            continue
        if not (np_ and nc):
            print(f"      WARN: joint config '{pa}->{ca}' did not match links")
            continue
        out.append({"name": j.get("name"),
                    "row": (row_index or {}).get(id(j)),
                    "parent": np_, "child": nc,
                    "type": j.get("type") or "fixed",
                    "lower": j.get("lower"), "upper": j.get("upper"),
                    "axis_point": j.get("axis_point"),
                    "axis_dir": j.get("axis_dir"),
                    "flip_axis": bool(j.get("flip_axis")),
                    "mimic": j.get("mimic"),
                    **physics_from_cfg(j)})
    return out


def _substring_links(comps, ref):
    """The link names of ``comps`` whose link name or SolidWorks name
    contains ``ref`` (the old port-parent rule).

    Parameters
    ----------
    comps : list of Component
    ref : str

    Returns
    -------
    list of str
    """
    return [c.link_name for c in comps
            if ref in c.link_name or ref in str(c.name)]


def resolve_ports(comps, ports_cfg, index=None):
    """Config ``ports`` -> ``list[Port]`` (robot-compiler output connectors).

    Each entry: ``parent`` = the tip link the port hangs off, resolved
    through :class:`~.linkref.LinkIndex` like a per-link key (the link's
    key, SolidWorks name, old key, URDF name or the mesh only it uses);
    ``xyz``/``rpy`` = the dummy_link origin in that link's frame (+Z =
    outgoing connector axis); ``name`` (optional, defaults to
    ``dummy_link``, ``dummy_link2`` ...).

    A ``parent`` naming no link at all, but contained in a link's name, is
    still accepted for now -- the old rule -- with a warning naming the link
    to write instead.  One naming several links is skipped.

    Parameters
    ----------
    comps : list of Component
    ports_cfg : list of dict or None
    index : LinkIndex, optional
        Default: an index of ``comps`` (no URDF names).

    Returns
    -------
    list of Port
    """
    from .linkref import component_index

    if not ports_cfg:
        return []
    if index is None:
        index = component_index(comps)
    keys = {c.link_name for c in comps}
    out = []
    for i, p in enumerate(ports_cfg):
        ref = p.get("parent") or p.get("link")
        parent_link = None
        if ref:
            match = index.match(ref)
            if match.key in keys:
                parent_link = match.key
                if match.note:
                    print(f"note: ports: {match.note}")
            elif match.how == "none":
                hits = _substring_links(comps, str(ref))
                if hits:
                    parent_link = hits[0]
                    others = (f" (also in {', '.join(hits[1:])})"
                              if len(hits) > 1 else "")
                    print(f"      WARN: port parent '{ref}' names no link; "
                          f"it is part of the name of link '{parent_link}'"
                          f"{others}, used for now -- write "
                          f"'{parent_link}' (a partial name will stop "
                          "matching in a later release)")
            else:
                print(f"      WARN: ports: {match.note}")
        if parent_link is None:
            print(f"      WARN: port parent '{ref}' did not match a link; "
                  f"skipping port")
            continue
        name = p.get("name") or ("dummy_link" if i == 0 else f"dummy_link{i + 1}")
        out.append(Port(name=name, parent_link=parent_link,
                        xyz=list(p.get("xyz", [0.0, 0.0, 0.0])),
                        rpy=list(p.get("rpy", [0.0, 0.0, 0.0])),
                        joint_name=p.get("joint_name") or ""))
    return out


def _top_level(full_name):
    return full_name.split("/")[0] if full_name else full_name


# ------------------------------------------------------------------ CAD frames
# A named SolidWorks coordinate system is the designer's own statement of "this
# spot, in this orientation, matters" -- a sensor mount, a tool point, a mating
# face.  Emit each one as a frame-only link (no visual/collision/inertial): the
# same empty ``dummy_link`` on a fixed joint the editor's end-coords tool and
# the SW2URDF component-less links already produce.

def _subassembly_instances(graph):
    """``{sub-assembly path: [(instance name, world 4x4), ...]}`` at EVERY depth.

    A frame authored in a sub-assembly document belongs to every instance of
    that sub-assembly, so each instance gets its own copy of the frame.  Uses
    the as-posed ``deep_worlds`` transform when the extract captured one (a
    flexible instance poses its internals its own way), else composes the
    instance chain."""
    return _instances(graph)[0]


def _instances(graph, tree=None):
    """``(sub-assemblies, nested parts)``: both ``{path: [(name, world)]}``,
    the second the parts INSIDE sub-assemblies at every depth
    (``a-1/b-1/c-1``), posed the same way.  Hidden components are listed
    too: a frame authored in one still has a place.  A frame authored in a
    sub-assembly document belongs to every instance of that sub-assembly, so
    each instance gets its own copy of the frame.  Poses use the as-posed
    ``deep_worlds`` transform when the extract captured one (a flexible
    instance poses its internals its own way), else compose the instance
    chain.  ``tree`` is the graph's :class:`InstanceTree` when the caller
    already walked it."""
    out, parts = {}, {}
    for node in (tree if tree is not None else InstanceTree(graph)):
        if not node.instanced_file:
            if node.parent is not None and node.part_path:
                parts.setdefault(node.part_path, []).append(
                    (node.path, node.world))
            continue
        out.setdefault(node.part_path, []).append((node.path, node.world))
    return out, parts


def _document_world_posed_by(tree, inst_path, inst_world, owner):
    """The root pose of a sub-assembly document as its owner part sits.

    A frame drawn in a sub-assembly document on one of its parts belongs to
    that part.  A flexible instance can pose the part away from where the
    sub-assembly's own file has it, so the frame follows the part's posed
    world, not the instance's: the document is placed where the part's
    posed world puts it, given the part's pose in the file.

    Parameters
    ----------
    tree : InstanceTree
        The graph's instance tree.
    inst_path : str
        The sub-assembly instance's full nested path.
    inst_world : numpy.ndarray
        4x4 root pose of the instance.
    owner : str or None
        The frame's ``owner_component``, a path within the sub-assembly
        document; None when the frame was built on the document's own
        origin or planes.

    Returns
    -------
    numpy.ndarray
        4x4 root pose of the document frame: ``inst_world`` when the frame
        has no owner, or no node of the tree is that owner, else the owner's
        posed world composed with the inverse of its pose in the file (equal
        to ``inst_world`` when the part sits at its file pose).
    """
    if not owner:
        return inst_world
    inst = tree.find(inst_path)
    node = tree.find(f"{inst_path}/{owner}")
    if inst is None or node is None:
        return inst_world
    in_file = np.eye(4)
    cur = node
    while cur is not inst:
        in_file = cur.local @ in_file
        cur = cur.parent
    return node.world @ np.linalg.inv(in_file)


_SCOPED_FRAME_REF = re.compile(r"^(.*\S) <([^<>]+)>$")


def cad_frame_groups(graph):
    """Author-drawn coordinate systems grouped by their CAD instance path."""
    groups = {}

    def add(instance, frames):
        for frame in frames or ():
            ref = f"{frame.name} <{instance}>" if instance else frame.name
            groups.setdefault(instance, {})[ref] = frame.name

    add(None, graph.coordinate_systems)
    sub_instances, nested_parts = _instances(graph)
    subassemblies = graph.subassemblies or {}
    parts = graph.part_coordinate_systems or {}
    for path, instances in sub_instances.items():
        for instance, _ in instances:
            add(instance, getattr(subassemblies.get(path), "coordinate_systems", None))
    for component in graph.components:
        add(component.name, parts.get(component.part_path))
    for path, instances in nested_parts.items():
        for instance, _ in instances:
            add(instance, parts.get(path))
    return [
        {"instance": instance, "frames": [
            {"name": name, "ref": ref} for ref, name in sorted(frames.items())
        ]}
        for instance, frames in sorted(groups.items(), key=lambda item: item[0] or "")
    ]


def resolve_cad_frame(graph, ref):
    """Assembly-frame 4x4 of the coordinate system ``ref`` names, or None.

    ``ref`` is a coordinate system of the top-level assembly (``"rack_frame"``)
    or, the way the SW2URDF add-in scopes one, a coordinate system inside a
    component instance at any depth (``"mount <rack-1/upright-2>"``): one
    drawn in that sub-assembly's document or in that part's document.
    """
    return _resolve_cad_datum(
        graph, ref, "coordinate_systems", "part_coordinate_systems",
        lambda frame, world: world @ frame.document_from_frame_matrix())


def _resolve_cad_datum(graph, ref, field, part_field, to_world):
    ref = str(ref or "").strip()
    match = _SCOPED_FRAME_REF.match(ref)
    if match is None:
        for cs in getattr(graph, field, None) or []:
            if cs.name == ref:
                return to_world(cs, np.eye(4))
        return None
    name, owner = match.group(1), match.group(2).strip()

    def find(frames, world, instance=None):
        for cs in frames or []:
            if cs.name == name:
                if instance and field == "coordinate_systems":
                    world = _document_world_posed_by(
                        tree, instance, world, cs.owner_component)
                return to_world(cs, np.asarray(world, float))
        return None

    tree = InstanceTree(graph)
    sub_instances, nested_parts = _instances(graph, tree)
    subs = getattr(graph, "subassemblies", None) or {}
    part_frames = getattr(graph, part_field, None) or {}
    for path, instances in sub_instances.items():
        for inst_name, world in instances:
            if inst_name == owner:
                hit = find(getattr(subs.get(path), field, None), world, inst_name)
                if hit is not None:
                    return hit
    for cs in getattr(graph, "components", None) or []:
        if cs.name == owner and cs.part_path:
            hit = find(part_frames.get(cs.part_path), cs.world_matrix())
            if hit is not None:
                return hit
    for path, instances in nested_parts.items():
        for inst_name, world in instances:
            if inst_name == owner:
                hit = find(part_frames.get(path), world)
                if hit is not None:
                    return hit
    return None


def _resolve_cad_axis(graph, ref):
    from .sw2urdf_import._common import _axis_line

    def to_world(axis, world):
        line = _axis_line(axis)
        if line is None:
            return None
        point, direction = line
        rotation = world[:3, :3]
        return rotation @ point + world[:3, 3], rotation @ direction

    return _resolve_cad_datum(
        graph, ref, "reference_axes", "part_reference_axes", to_world)


def config_frame_links(graph, comps, frames_cfg):
    """Config ``frames:`` -> frame-only links of the tree.

    Each entry: ``name`` (the link), ``frame`` (the coordinate system it sits
    at, see :func:`resolve_cad_frame`), optional ``parent`` (a link or
    component; without one the frame is the root), ``type`` (default
    ``fixed``) and ``joint_name``.  ``joints:`` rows can name a frame link as
    their ``parent``.

    Returns
    -------
    (list of Component, list of dict, str | None)
        The frame components, the joint rows joining each frame to its
        parent (in ``joints:`` form), and the component name of the root
        frame (None when every frame has a parent).

    Raises
    ------
    ValueError
        An entry without ``name``/``frame``, a coordinate system the graph
        does not have, a name another link already uses, or more than one
        frame without a parent.
    """
    taken = {c.link_name for c in comps}
    out, rows, roots = [], [], []
    for i, entry in enumerate(frames_cfg or []):
        if not isinstance(entry, dict) or not entry.get("name") \
                or not entry.get("frame"):
            raise ValueError(f"frames[{i}]: needs 'name' and 'frame'")
        name = str(entry["name"])
        link_name = safe_name(name)
        if link_name in taken:
            raise ValueError(f"frames[{i}]: link name {link_name!r} is "
                             "already used by another link")
        world = resolve_cad_frame(graph, entry["frame"])
        if world is None:
            raise ValueError(f"frames[{i}] {name!r}: coordinate system "
                             f"{entry['frame']!r} is not in the graph")
        taken.add(link_name)
        key = frame_link_key(name)
        out.append(frame_link_component(key, link_name, world, str(entry["frame"])))
        if entry.get("parent"):
            rows.append({"name": entry.get("joint_name"),
                         "parent": entry["parent"], "child": key,
                         "type": entry.get("type", "fixed")})
        else:
            roots.append(key)
    if len(roots) > 1:
        raise ValueError("frames: more than one frame has no parent: "
                         + ", ".join(repr(r) for r in roots))
    if out:
        print(f"      frames: {len(out)} frame-only link(s) -- "
              + ", ".join(c.link_name for c in out))
    return out, rows, (roots[0] if roots else None)


def _frame_link_name(cad_name):
    """A URDF link name for a coordinate system named in CAD.

    Preserve the coordinate-system convention for labels without ASCII
    letters. A label with ASCII letters, such as '座標系A', is
    transliterated to 'ZuoBiaoXiA'."""
    raw = str(cad_name or "")
    if not re.search(r"[A-Za-z]", raw):
        digits = re.sub(r"[^0-9]", "", raw)
        return f"coord{digits}" if digits else "coord"
    return safe_name(raw)


def _link_depths(joints, base_link):
    """``{link name: hops from the base}`` over the built joint tree."""
    parent_of = {j.child: j.parent for j in joints}
    depth = {base_link: 0}

    def depth_of(link):
        chain = []
        cur = link
        guard = 0
        while cur not in depth and cur in parent_of and guard < 10000:
            chain.append(cur)
            cur = parent_of[cur]
            guard += 1
        d = depth.get(cur, 0)
        for name in reversed(chain):
            d += 1
            depth[name] = d
        return depth.get(link, d)

    for j in joints:
        depth_of(j.child)
    return depth


def coordinate_system_ports(graph, comps, joints, anchors, base,
                            mode="auto", consumed=()):
    """Named CAD coordinate systems -> ``Port`` (frame-only ``dummy_link``).

    Three sources, each with an unambiguous owner:

    * a frame in a PART document travels with that part -- every instance of
      the part gets one, on that instance's link (a part inside a sub-assembly
      kept as one rigid link puts it on that sub-assembly's link);
    * a frame in a SUB-ASSEMBLY document travels with that sub-assembly -- one
      per instance;
    * a frame in the TOP-LEVEL assembly hangs off the component its origin
      selection was built on (``owner_component``), falling back to the base
      link when it was built on the assembly's own origin/planes.

    When the owning component was expanded into its children (so its own link
    no longer exists), the frame lands on the child link closest to the base.

    ``mode``: ``'auto'`` (default, every frame except those an SW2URDF config
    already consumed as a link anchor), ``'all'``, ``'off'``, or an explicit
    list of coordinate-system names.  ``consumed`` is that SW2URDF anchor-name
    set.  ``anchors`` maps component name -> the 4x4 frame its URDF origins are
    expressed in (see :func:`_finalize_tree`)."""
    wanted = None
    if isinstance(mode, (list, tuple, set)):
        wanted = {str(m) for m in mode}
        mode = "select"
    else:
        mode = str(mode).strip().lower()
        # YAML reads a bare `off:` as False and `on:`/`yes:` as True
        mode = {"false": "off", "true": "auto", "": "auto"}.get(mode, mode)
        if mode not in ("auto", "all", "off", "select"):
            print(f"      WARN: coordinate_system_links={mode!r} is unknown; "
                  f"using 'auto'")
            mode = "auto"
    if mode == "off":
        return []
    consumed = {str(c) for c in (consumed or ())}

    def selected(name):
        if mode == "select":
            return name in wanted
        if mode == "auto":
            return name not in consumed
        return True

    by_name = {c.name: c for c in comps}
    depth = _link_depths(joints, base.link_name)

    def owner_link(owner):
        """The surviving link an owning component maps to (name, or None):
        the owner itself, else the child closest to the base when it was
        expanded, else the same for its parent, and so on up the path."""
        steps = owner.split("/")
        for k in range(len(steps), 0, -1):
            name = "/".join(steps[:k])
            if name in by_name:
                return name
            kids = [c.name for c in comps if c.name.startswith(name + "/")]
            if kids:
                return min(kids, key=lambda n: (
                    depth.get(by_name[n].link_name, 10 ** 6), n))
        return None

    # (owner component name, frame, world 4x4 of the owning DOCUMENT)
    todo = []
    for cs in getattr(graph, "coordinate_systems", None) or []:
        todo.append((cs.owner_component or base.name, cs, np.eye(4)))
    tree = InstanceTree(graph)
    sub_instances, nested_parts = _instances(graph, tree)
    for path, frames in sorted(
            (getattr(graph, "part_coordinate_systems", None) or {}).items()):
        for c in comps:
            if c.part_path == path:
                for cs in frames:
                    todo.append((c.name, cs, c.world))
        # a part inside a sub-assembly that was NOT expanded is no component of
        # its own: its frames ride on the link of its nearest enclosing
        # sub-assembly that is one, posed through the instance chain
        for inst_name, inst_world in nested_parts.get(path, []):
            if inst_name in by_name:
                continue
            for cs in frames:
                todo.append((inst_name, cs, inst_world))
    for path, sub in sorted(
            (getattr(graph, "subassemblies", None) or {}).items()):
        frames = getattr(sub, "coordinate_systems", None) or []
        for inst_name, inst_world in sub_instances.get(path, []):
            for cs in frames:
                owner = (f"{inst_name}/{cs.owner_component}"
                         if cs.owner_component else inst_name)
                doc_world = _document_world_posed_by(
                    tree, inst_name, inst_world, cs.owner_component)
                todo.append((owner, cs, doc_world))

    out = []
    skipped = []
    for owner, cs, doc_world in todo:
        if not selected(cs.name):
            continue
        link_owner = owner_link(owner)
        if link_owner is None or link_owner not in anchors:
            skipped.append(cs.name)
            continue
        world = np.asarray(doc_world, float) @ cs.document_from_frame_matrix()
        xyz, rpy = matrix_to_xyz_rpy(matrix_relative(anchors[link_owner],
                                                     world))
        out.append((by_name[link_owner].link_name, _frame_link_name(cs.name),
                    list(xyz), list(rpy), cs.name, owner))
    if skipped:
        print(f"      WARN: {len(skipped)} coordinate system(s) hang off a "
              f"component that is not in the model; skipped: "
              + ", ".join(sorted(set(skipped))))

    # a frame name repeated across instances (or documents) is disambiguated by
    # its link, so every dummy_link keeps a name that says where it sits
    out.sort(key=lambda r: (r[0], r[1]))
    counts = {}
    for _link, name, _xyz, _rpy, _label, _owner in out:
        counts[name] = counts.get(name, 0) + 1
    ports, used = [], set()
    for link, name, xyz, rpy, label, owner in out:
        final = name if counts[name] == 1 else safe_name(f"{link}_{name}")
        stem, i = final, 1
        while final in used:
            i += 1
            final = f"{stem}_{i}"
        used.add(final)
        ports.append(Port(name=final, parent_link=link, xyz=xyz, rpy=rpy,
                          cad_frame=label, cad_owner=owner))
    return ports


def model_reference_axes(graph, comps, joints, anchors, base):
    """Place captured RefAxis features on the links that carry their documents."""
    part_axes = graph.part_reference_axes
    subgraphs = graph.subassemblies
    if not (graph.reference_axes or part_axes or
            any(sub.reference_axes for sub in subgraphs.values())):
        return []
    sub_instances, nested_parts = _instances(graph)
    docs = [("", np.eye(4), graph.reference_axes)]
    for path, axes in part_axes.items():
        instances = [(c.name, c.world) for c in comps if c.part_path == path]
        named = {name for name, _world in instances}
        instances.extend((name, world) for name, world in nested_parts.get(path, [])
                         if name not in named)
        docs.extend((name, world, axes) for name, world in instances)
    for path, sub in subgraphs.items():
        if sub.reference_axes:
            docs.extend((name, world, sub.reference_axes)
                        for name, world in sub_instances.get(path, []))
    by_name = {c.name: c for c in comps}
    depth = _link_depths(joints, base.link_name)
    ordered = sorted(comps, key=lambda c: (depth.get(c.link_name, len(comps)), c.name))
    result = []
    for instance, world, axes in docs:
        owner = base if not instance else None
        name = instance
        while name and owner is None:
            owner = by_name.get(name) or next(
                (c for c in ordered if c.name.startswith(name + "/")), None)
            name = name.rpartition("/")[0]
        if owner is None:
            continue
        local = matrix_relative(anchors[owner.name], world)
        for axis in axes:
            line = _axis_line(axis)
            if line is None or not all(np.isfinite(vector).all() for vector in line):
                continue
            point, direction = line
            label = f"{axis.name} <{instance}>" if instance else axis.name
            result.append((owner.link_name, label,
                           (local[:3, :3] @ point + local[:3, 3]).tolist(),
                           (local[:3, :3] @ direction).tolist()))
    return result


def _record_cad_source(sources, doc, configuration, referenced_path=None):
    if sources is not None:
        path = safe_call(doc, "GetPathName") or referenced_path
        if path:
            sources.add((path, configuration))


def extract_components(doc, exclude=None, progress=None,
                       part_coordinate_systems_out=None,
                       part_frames_scanned=None,
                       part_reference_axes_out=None, part_sw2urdf_out=None,
                       cad_sources=None):
    """``progress(link_name)`` -- if given -- is called as each component is
    about to be read (its material/mass-property lookup is the per-part cost),
    so a UI can show WHICH part the (multi-minute) load is on, not just a stage.

    ``part_coordinate_systems_out`` -- if given -- is filled with
    ``{part_path: [CoordinateSystemState, ...]}`` for the parts that define a
    coordinate system.  It rides along with the mass-property read, which
    already opens each unique part document once, so it costs one extra feature
    walk per part file and no extra document loads.

    ``part_frames_scanned`` -- if given -- maps ``lower-cased part path -> the
    path as SolidWorks reported it`` for every part whose feature tree has
    already been walked, SHARED across every document of one extraction (the
    caller may also pre-seed it from a disk cache).  Pass it whenever
    ``part_coordinate_systems_out`` is passed: without it the already-done test
    falls back to ``path in part_coordinate_systems_out``, which only records
    parts that HAVE a coordinate system, so every part without one -- almost all
    of them -- is re-walked in each document and each referenced configuration
    it appears in.

    ``part_reference_axes_out`` -- if given, alongside
    ``part_coordinate_systems_out`` -- is filled with ``{part_path:
    [ReferenceAxisState, ...]}`` for the parts that define a reference axis,
    read in the same feature walk."""
    exclude = [e.lower() for e in (exclude or [])]
    raw = list(safe_call(doc, "GetComponents", True) or [])
    comps = []
    used = set()
    n_skipped = 0
    n_excluded = 0
    # (part_path, configuration) -> (material name, density kg/m^3, mass props).
    # The CONFIGURATION belongs in the key: mass, centre of mass and inertia are
    # per-configuration (a part saved on 'variant_b' weighs 18.7 g where the
    # 'Default' the assembly references weighs 10.2 g), and the shared document
    # opens on the file's saved-active config, not this instance's.
    matcache = {}

    def _material_of(ct, path, config, is_asm=False):
        from .mesh import _show_config  # lazy: mesh imports model back

        key = (path.lower(), config or None)
        if key in matcache:
            return matcache[key]
        props = (None, None, None, None)
        md = None
        try:
            md = safe_call(ct, "GetModelDoc2")
            _record_cad_source(cad_sources, md, config, path)
            if md is not None:
                # read on the config this INSTANCE references, not on whatever
                # the shared doc happens to show
                _show_config(md, config)
                props = _read_part_props(md, is_assembly=is_asm)
        except Exception as e:
            raise_if_dead(e, "reading mass properties", path)
        # Walking a part's feature tree is by far the most expensive thing in an
        # extraction: measured 121 s of a 410 s run on a 62-part assembly (4514
        # features, ~1.25 s per FeatureManager.GetFeatures plus ~10 ms per
        # GetTypeName2), and it found zero coordinate systems.  So do it at most
        # once per part FILE -- see part_frames_scanned on why the results dict
        # is not a sufficient already-done marker.
        if (md is not None and not is_asm
                and part_coordinate_systems_out is not None):
            scan_key = (path or "").lower()
            done = (scan_key in part_frames_scanned
                    if part_frames_scanned is not None
                    else path in part_coordinate_systems_out)
            if not done:
                try:
                    frames, axes = extract_part_reference_geometry(
                        md, sw2urdf_out=part_sw2urdf_out, part_path=path)
                except Exception as e:
                    raise_if_dead(e, "reading coordinate systems", path)
                    print(f"      WARN: coordinate systems of "
                          f"{os.path.basename(path)} could not be read: {e!r}")
                    frames, axes = [], []
                else:
                    if part_frames_scanned is not None:
                        part_frames_scanned[scan_key] = path
                if frames:
                    part_coordinate_systems_out[path] = frames
                if axes and part_reference_axes_out is not None:
                    part_reference_axes_out[path] = axes
        matcache[key] = props
        return props
    for c in raw:
        ct = as_iface(c, "IComponent2")
        name = safe_prop(ct, "Name2")
        state = safe_call(ct, "GetSuppression")
        if not name or state == 0:
            n_skipped += 1
            # name a dropped part so a missing link (e.g. a suppressed finger)
            # is diagnosable instead of silently vanishing from the tree
            print(f"      skip component: name={name!r} "
                  f"suppression={state} (0=suppressed)")
            continue
        if any(e in name.lower() for e in exclude):
            n_excluded += 1
            continue
        path = safe_prop(ct, "GetPathName")
        is_asm = bool(path and path.lower().endswith(".sldasm"))
        tdata = safe_prop(ct, "Transform2")
        try:
            world = transform_to_matrix(tdata.ArrayData)
        except Exception:
            world = np.eye(4)
        fixed = bool(safe_call(ct, "IsFixed"))
        try:
            dof = ct.GetRemainingDOFs()[0]
        except Exception:
            dof = None
        ln = unique_name(safe_name(name), used, case_sensitive=False)
        if progress:
            progress(ln)
        cfg = safe_prop(ct, "ReferencedConfiguration") or None
        material = density = appearance = None
        sw = None
        # A LINK IS OFTEN A SUB-ASSEMBLY, so read its mass too -- see
        # _sw_props_of.  Only the material/density lookup stays part-only.
        if path:
            material, density, sw, appearance = _material_of(ct, path, cfg, is_asm)
        sw = sw or {}
        comps.append(Component(name=name, link_name=ln, part_path=path,
                               is_subassembly=is_asm, world=world,
                               fixed=fixed, dof=dof,
                               material=material, density=density,
                               appearance=appearance,
                               sw_mass=sw.get("mass"), sw_com=sw.get("com"),
                               sw_inertia=sw.get("inertia"),
                               sw_mass_overridden=sw.get("overridden", False),
                               configuration=cfg,
                               solving=_component_solving(ct) if is_asm else None,
                               color=component_appearance_color(ct)))
    if n_skipped or n_excluded:
        print(f"      (skipped {n_skipped} suppressed/unnamed, "
              f"excluded {n_excluded} components)")
    # Deterministic order so the spanning tree / base choice are reproducible
    # regardless of the order SolidWorks happens to return components in.
    comps.sort(key=lambda c: c.name)
    return comps


def _entity_axis_world(me):
    """World (point, unit-dir) of a concentric mate entity's axis, or None.

    ``IMateEntity2.EntityParams`` returns ``[px,py,pz, dx,dy,dz, radius, ...]``
    ALREADY IN ASSEMBLY (world) COORDINATES -- do NOT apply the component's
    Transform2 (that double-transforms it; verified by the fact that the two
    entities of a concentric mate are only co-axial in world when used raw)."""
    ep = safe_prop(me, "EntityParams")
    if not ep or not hasattr(ep, "__iter__"):
        return None
    vals = list(ep)
    if len(vals) < 6:
        return None
    p = np.asarray(vals[0:3], float)
    d = np.asarray(vals[3:6], float)
    n = np.linalg.norm(d)
    if n < 1e-9:
        return None
    return (p, d / n)


def _component_solving(component):
    """Return the occurrence's swComponentSolvingOption_e, if available."""
    return {0: "rigid", 1: "flexible"}.get(_com_int(safe_prop(component, "Solving")))


def _com_int(v):
    """Coerce a SolidWorks enum property to ``int`` (or None).

    A typed interface returns these as plain ints, but when ``as_iface`` could
    not wrap the object (some entities marshal late-bound) the same property
    comes back as a win32com ``VARIANT`` -- ``int(VARIANT)`` then raises and
    aborts the whole extract.  Pull the value out of the VARIANT instead."""
    if v is None:
        return None
    try:
        return int(v)
    except (TypeError, ValueError):
        inner = getattr(v, "value", None)
        try:
            return int(inner) if inner is not None else None
        except (TypeError, ValueError):
            return None


def _entity_geo(me):
    """(etype, point, dir, radius) of one mate entity in WORLD coords.

    Same EntityParams layout as :func:`_entity_axis_world` but keeps the
    entity even when the direction is degenerate (e.g. point entities), so
    the geometric classifier sees every constraint.  Returns None only when
    EntityParams itself is unavailable."""
    etype = safe_prop(me, "ReferenceType")     # swMateEntityType_e
    ep = safe_prop(me, "EntityParams")
    if not ep or not hasattr(ep, "__iter__"):
        return None
    vals = list(ep)
    if len(vals) < 3:
        return None
    p = [float(x) for x in vals[0:3]]
    d = [0.0, 0.0, 0.0]
    if len(vals) >= 6:
        dv = np.asarray(vals[3:6], float)
        n = np.linalg.norm(dv)
        if n > 1e-9:
            d = [float(x) for x in dv / n]
    radius = float(vals[6]) if len(vals) >= 7 else None
    return (_com_int(etype), p, d, radius)


# --- DOF-folder mode ---------------------------------------------------------
# When the assembly organizes its mates into a FeatureManager folder named
# DOF_FOLDER_NAME (default "dof"), ONLY the mates inside that folder are treated
# as actuated joints; every other mate is welded fixed.  This lets the CAD author
# mark the real degrees of freedom explicitly instead of the exporter guessing
# (which over-detects bearings / covers / linkage internals and, worse, picks a
# spanning tree that breaks how parts move).  Folder name is configurable so the
# convention can change later without code edits.
DOF_FOLDER_NAME = os.environ.get("SW2URDF_DOF_FOLDER", "dof")
_DOF_ACTIVE = False        # set by extract_graph when the top assembly has one


def _mate_edge(sfi, name_set):
    """``(edge, mate_type_name)`` a mate FEATURE connects, or ``(None, None)``."""
    m2 = as_iface(safe_call(sfi, "GetSpecificFeature2"), "IMate2")
    if m2 is None:
        return None, None
    mtype = _com_int(safe_prop(m2, "Type"))
    mname = MATE_TYPES.get(mtype, str(mtype))
    ne = safe_call(m2, "GetMateEntityCount") or 0
    tops = []
    for i in range(ne):
        me = as_iface(safe_call(m2, "MateEntity", i), "IMateEntity2")
        if me is None:
            continue
        rc = as_iface(safe_prop(me, "ReferenceComponent"), "IComponent2")
        rn = safe_prop(rc, "Name2") if rc else None
        top = _top_level(rn) if rn else None
        if top in name_set:
            tops.append(top)
    real = list(dict.fromkeys(tops))
    return (frozenset((real[0], real[1])), mname) if len(real) >= 2 else (None, None)


def read_dof_edges(doc, name_set, folder_name=None):
    """``(found, edges)``: whether a mate folder named ``folder_name`` exists in
    this doc's MateGroup, and the set of top-level component-pair edges the mates
    inside it connect.  Folders are flat markers in the feature list -- a folder
    START feature (its Name equals the folder name) and a separate '...EndTag___'
    FtrFolder that closes the most-recently-opened folder -- so we track a stack."""
    folder_name = folder_name or DOF_FOLDER_NAME
    found = False
    edges = {}                                    # frozenset(edge) -> set(mate types)
    feat = safe_call(doc, "FirstFeature")
    guard = 0
    while feat is not None and guard < 100000:
        guard += 1
        fi = as_iface(feat, "IFeature")
        if safe_call(fi, "GetTypeName2") == "MateGroup":
            stack = []
            sub = safe_call(fi, "GetFirstSubFeature")
            while sub is not None:
                sfi = as_iface(sub, "IFeature")
                tn = safe_call(sfi, "GetTypeName2")
                nm = safe_prop(sfi, "Name") or ""
                if tn == "FtrFolder":
                    if "EndTag" in nm:            # closes the innermost open folder
                        if stack:
                            stack.pop()
                    else:                         # a folder START
                        stack.append(nm)
                        if nm == folder_name:
                            found = True
                elif folder_name in stack:        # a mate inside the dof folder
                    e, mt = _mate_edge(sfi, name_set)
                    if e is not None:
                        edges.setdefault(e, set()).add(mt)
                sub = safe_call(sfi, "GetNextSubFeature")
        feat = safe_call(fi, "GetNextFeature")
    return found, edges


def _apply_dof_filter(doc, comps, adjacency):
    """DOF-folder mode (armed when the TOP assembly has a 'dof' mate folder): weld
    every edge that is NOT a dof-folder joint.  A sub-assembly with no dof folder
    of its own becomes fully rigid (all edges fixed) -- its internals are not robot
    DOFs -- while one that HAS a dof folder keeps only those mates as joints."""
    if not _DOF_ACTIVE:
        return
    name_set = {c.name for c in comps}
    _found, dof_e = read_dof_edges(doc, name_set)
    n = 0
    for key, rec in adjacency.items():
        if key in dof_e:
            # This edge IS a marked DOF.  The dof-folder mate is the LOCK that
            # pins the joint at its assembled angle (suppress it in SolidWorks and
            # the joint swings free).  Keep ONLY the CONCENTRIC mate (which gives
            # the free-rotation axis); dropping the parallel/coincident/symmetric
            # mates is essential -- when this edge is expanded they would otherwise
            # become FIXED cross-links that bridge the two rigid halves and let the
            # tree pull the distal parts back onto the proximal side.
            rec["mates"] = [g for g in rec.get("mates", []) if g.get("type") == "CONCENTRIC"]
            rec["types"] = [t for t in rec.get("types", []) if t == "CONCENTRIC"]
            rec.pop("force_fixed", None)
        else:
            rec["force_fixed"] = True
            n += 1
    if adjacency:
        print(f"      DOF-folder '{DOF_FOLDER_NAME}': {len(dof_e)} joint edge(s) kept, "
              f"{n} other edge(s) welded fixed")


class MateAdjacency(dict):
    """Part-pair edges and constraints on assembly frames used by the solver."""

    def __init__(self):
        super().__init__()
        self.assembly_mates = {}  # (component, owning frame or None for root) -> geometry
        self.frames = set()       # frame nodes of expanded instances
        self.fixed_to_frame = {}  # component/frame -> owning frame or None


def _assembly_mates_for_state(adjacency):
    return {part: [AssemblyMate(**m) for m in mates]
            for (part, _frame), mates in getattr(adjacency, "assembly_mates", {}).items()}


def build_mate_graph(doc, comps):
    """Adjacency over top-level component names.

    Returns ``(adjacency, ground)`` where ``adjacency[frozenset({a,b})]`` is a
    dict ``{types: [...], axis: (point,dir) | None}`` and ``ground`` is the set
    of components mated to the assembly itself."""
    name_set = {c.name for c in comps}
    adjacency = MateAdjacency()
    ground = set()
    assembly_path = safe_call(doc, "GetPathName")
    raw = list(safe_call(doc, "GetComponents", True) or [])
    mate_count = {}        # own_name -> number of mates GetMates returned
    unresolved = {}        # own_name -> {entity refs that are not known comps}
    recovered_features = set()
    pending_datums = []
    # No mate de-duplication: each mate is returned by GetMates of BOTH its
    # components, so it is processed ~twice -- harmless for presence-based
    # classification, and far safer than de-duping by COM pointer address
    # (which is not a stable identity and was dropping concentric mates,
    # flipping hinges to fixed between runs).
    for c in raw:
        ct = as_iface(c, "IComponent2")
        own_name = safe_prop(ct, "Name2")
        _mates = list(safe_call(ct, "GetMates") or [])
        mate_count[own_name] = mate_count.get(own_name, 0) + len(_mates)
        for m in _mates:
            mate = as_iface(m, "IMate2")
            mtype = _com_int(safe_prop(mate, "Type"))
            mname = MATE_TYPES.get(mtype, str(mtype))
            ne = safe_call(mate, "GetMateEntityCount") or 0
            tops = []
            datum_indices = []
            entities = []
            axis = None
            geo = {"type": mname, "etypes": [], "points": [], "dirs": [],
                   "radii": [], "owners": []}
            if mtype == CONCENTRIC:
                feature = as_iface(m, "IFeature", query=True)
                definition = as_iface(safe_call(feature, "GetDefinition"),
                                      "IConcentricMateFeatureData")
                locked = _com_int(safe_prop(definition, "LockRotation"))
                if locked is not None:
                    geo["lock_rotation"] = bool(locked)
            for i in range(ne):
                me = as_iface(safe_call(mate, "MateEntity", i), "IMateEntity2")
                entities.append(me)
                rc = as_iface(safe_prop(me, "ReferenceComponent"), "IComponent2")
                rn = safe_prop(rc, "Name2") if rc else None
                top = _top_level(rn) if rn else None
                if top in name_set:
                    tops.append(top)
                else:
                    tops.append("__ground__")
                    if _com_int(safe_prop(me, "ReferenceType2")) in (None, 4, 5, 6):
                        if rc is None:
                            datum_indices.append((i, False))
                        elif assembly_path and safe_call(rc, "GetPathName") == assembly_path:
                            datum_indices.append((i, True))
                    if rn:        # record what this entity resolved to
                        unresolved.setdefault(own_name, set()).add(rn)
                if mtype == CONCENTRIC and axis is None:
                    axis = _entity_axis_world(me)
                eg = _entity_geo(me)
                if eg is not None:
                    et, p, d, r = eg
                    geo["etypes"].append(et)
                    geo["points"].append(p)
                    geo["dirs"].append(d)
                    geo["radii"].append(r)
                    geo["owners"].append(rn or "")
            real = list(dict.fromkeys(t for t in tops if t != "__ground__"))
            # An entity's ReferenceComponent can resolve to the ASSEMBLY
            # itself even though the geometry belongs to the component whose
            # GetMates returned this mate (seen on screw_body: connectors
            # mated onto servo outputs reported 'screw_body_module' as the
            # owner and the whole mate was silently dropped).  GetMates
            # guarantees own_name participates -- substitute it.
            if "__ground__" in tops and own_name in name_set \
                    and own_name not in real:
                real.append(own_name)
                k = tops.index("__ground__")
                tops[k] = own_name
                if len(geo["owners"]) > k:
                    geo["owners"][k] = own_name
                if len(real) == 2 and datum_indices:
                    feature = as_iface(m, "IFeature", query=True)
                    identity = safe_prop(feature, "Name")
                    if identity:
                        recovered_features.add(identity)
            if "__ground__" in tops:
                ground.update(real)
            if (ne == 2 and len(real) == 1 and len(datum_indices) == 1
                    and not _DOF_ACTIVE
                    and len(geo["points"]) == 2
                    and _top_level(geo["owners"][1 - datum_indices[0][0]]) == real[0]
                    and mname in {"COINCIDENT", "DISTANCE", "PARALLEL", "CONCENTRIC",
                                  "PERPENDICULAR", "ANGLE"}):
                datum_index, named_owner = datum_indices[0]
                # Canonical order: moving entity first, assembly datum second.
                # ReferenceType2 reports the selection type of explicit datums.
                for i, entity in enumerate(entities):
                    selection = _com_int(safe_prop(entity, "ReferenceType2"))
                    geo["etypes"][i] = {
                        3: _ET_POINT, 4: _ET_PLANE, 5: _ET_LINE, 6: _ET_POINT,
                    }.get(selection, geo["etypes"][i])
                if datum_index == 0:
                    for field_name in ("etypes", "points", "dirs", "radii", "owners"):
                        geo[field_name].reverse()
                geo["owners"][1] = ""
                identity = None
                if named_owner or mname in {"DISTANCE", "ANGLE"}:
                    feature = as_iface(m, "IFeature", query=True)
                    identity = safe_prop(feature, "Name")
                    if mname in {"DISTANCE", "ANGLE"}:
                        values = _limit_mate_values(feature, mtype)
                        if values is not None:
                            if mname == "DISTANCE":
                                geo["travel"] = _limit_distance_travel(*values)
                            else:
                                lo, hi, cur = values
                                measured = _angle_between_directions(geo["dirs"])
                                if abs(measured - (np.pi - cur)) + 1e-9 < abs(measured - cur):
                                    lo, hi, cur = np.pi - hi, np.pi - lo, np.pi - cur
                                geo["travel"] = (lo - cur, hi - cur)
                if not named_owner or identity:
                    pending_datums.append((real[0], identity, geo))
            for i in range(len(real)):
                for j in range(i + 1, len(real)):
                    key = frozenset((real[i], real[j]))
                    rec = adjacency.setdefault(key, {"types": [], "axis": None,
                                                     "mates": []})
                    rec["types"].append(mname)
                    rec.setdefault("mates", []).append(geo)
                    if mtype == CONCENTRIC and axis is not None \
                            and rec["axis"] is None:
                        rec["axis"] = axis
    for part, identity, geo in pending_datums:
        # GetMates may report the assembly as a part's owner on one traversal
        # and recover the actual instance on the other. The mate feature name
        # lets us reject that duplicate without conflating identical planes.
        if identity not in recovered_features:
            adjacency.assembly_mates.setdefault((part, None), []).append(geo)
    # Diagnostics: a top-level component with no mate edge attaches as FIXED and
    # cannot become a joint.  The usual cause is a MIRRORED sub-assembly instance
    # whose mate entities resolve to the mirror SOURCE (or internal parts) rather
    # than the instance, so every mate drops to ground.  Surface it so a
    # re-extraction shows whether GetMates returned nothing (mirror feature
    # carries no mates -> mirror the sibling) or returned mates that resolved to
    # unknown components (an extraction name-resolution gap we can fix).
    incident = set()
    for key in adjacency:
        incident.update(key)
    for c in comps:
        if c.name in incident or c.name in ground:
            continue
        seen = mate_count.get(c.name, 0)
        refs = sorted(unresolved.get(c.name, ()))[:4]
        print(f"      WARN: '{c.name}' has NO mate edge "
              f"({seen} mates from GetMates"
              + (f"; entities resolved to {refs}" if refs else "")
              + ") -> attaches FIXED")
    _apply_dof_filter(doc, comps, adjacency)
    return adjacency, ground


def _limit_mate_values(sfi, mtype):
    """Return minimum, maximum and current value for a bounded mate."""
    defn = safe_call(sfi, "GetDefinition")
    if defn is None:
        return None
    if mtype == 5:
        d = as_iface(defn, "IDistanceMateFeatureData")
        lo = safe_prop(d, "MinimumDistance")
        hi = safe_prop(d, "MaximumDistance")
        cur = safe_prop(d, "Distance")
    else:
        d = as_iface(defn, "IAngleMateFeatureData")
        lo = safe_prop(d, "MinimumAngle")
        hi = safe_prop(d, "MaximumAngle")
        cur = safe_prop(d, "Angle")
    try:
        lo, hi, cur = float(lo), float(hi), float(cur)
    except (TypeError, ValueError):
        return None
    if not (hi - lo) > 1e-9:                       # min==max -> a fixed mate
        return None
    return lo, hi, cur


def _limit_joint_from_feature(sfi, name_set):
    """A LimitDistance/LimitAngle mate feature -> a joint spec, or None."""
    mate2 = as_iface(safe_call(sfi, "GetSpecificFeature2"), "IMate2")
    mtype = _com_int(safe_prop(mate2, "Type"))
    if mtype not in (5, 6):
        return None
    values = _limit_mate_values(sfi, mtype)
    if values is None:
        return None
    lo, hi, cur = values
    jtype = "prismatic" if mtype == 5 else "revolute"

    ne = safe_call(mate2, "GetMateEntityCount") or 0
    ents = []                              # [(top_name, full_name, geo)]
    for i in range(ne):
        me = as_iface(safe_call(mate2, "MateEntity", i), "IMateEntity2")
        rc = as_iface(safe_prop(me, "ReferenceComponent"), "IComponent2")
        rn = safe_prop(rc, "Name2") if rc else None
        ents.append((_top_level(rn) if rn else None, rn, _entity_geo(me)))
    pair = list(dict.fromkeys(t for t, _, _ in ents if t in name_set))
    if len(pair) != 2:
        return None
    geo_of, owner_of = {}, {}              # top component -> its entity geo / part
    for top, rn, geo in ents:
        if top in pair and geo is not None:
            geo_of.setdefault(top, geo)
            owner_of.setdefault(top, rn)
    ga, gb = geo_of.get(pair[0]), geo_of.get(pair[1])
    if ga is None or gb is None:
        return None
    pa, pb = np.asarray(ga[1], float), np.asarray(gb[1], float)
    na, nb = np.asarray(ga[2], float), np.asarray(gb[2], float)
    pt = pa
    if jtype == "prismatic":
        # face normal = slide axis, ORIENTED so component `a` (=pair[0]) moving
        # +axis grows the mate distance -- the build flips it when `a` is the
        # tree CHILD's parent.  Without this the travel reads the wrong way.
        axis = na.copy()
        if float((pa - pb) @ na) < 0:
            axis = -axis
    else:
        # a hinge rotates about the intersection line of the two faces
        axis = np.cross(na, nb)
        if np.linalg.norm(axis) < 1e-9:
            axis = na.copy()
    n = float(np.linalg.norm(axis))
    if n < 1e-9:
        return None
    axis = axis / n
    # URDF joint position 0 == the assembled pose (current distance/angle)
    if jtype == "prismatic":
        lower, upper = _limit_distance_travel(lo, hi, cur)
    else:
        lower, upper = lo - cur, hi - cur
    return {"a": pair[0], "b": pair[1], "type": jtype,
            "axis_point": [float(x) for x in pt],
            "axis_dir": [float(x) for x in axis],
            "lower": lower, "upper": upper,
            "a_owner": owner_of.get(pair[0]), "b_owner": owner_of.get(pair[1])}


def _limit_distance_travel(lo, hi, cur):
    """``(lower, upper)`` joint travel of a limit DISTANCE mate, from the
    assembled pose.

    The mate bounds the UNSIGNED distance: ``min <= |d| <= max``, ``d`` the
    signed offset along the extracted axis, which points the way ``d`` grows
    from its assembled value ``cur`` (>= 0).  With ``min > 0`` the part cannot
    pass through ``d = 0``, so it stays on its side: ``d`` in ``[min, max]``.
    With ``min == 0`` nothing stops it crossing, and ``d`` spans ``[-max, max]``
    -- reading that as ``[0, max]`` would forbid half the travel."""
    d_lo = -hi if lo <= 1e-9 else lo
    return d_lo - cur, hi - cur


SW_MATE_WIDTH = 11            # swMateType_e.swMateWIDTH
SW_MATE_WIDTH_FREE = 1        # swMateWidthOptions_e.swMateWidth_Free


def _width_joint_from_feature(sfi, name_set):
    """A free WIDTH mate FEATURE -> a prismatic joint spec, or None.

    A free width mate keeps a tab (two parallel faces on one component)
    between two parallel faces on another, and leaves it free to slide
    between them: those faces are the joint's end stops.  Along the face
    normal, with the outer faces at ``a0 < a1`` and the tab faces at
    ``b0 < b1``, the tab can move ``[a0 - b0, a1 - b1]`` from the assembled
    pose.  The outer pair is the one with the wider span, so the reading does
    not depend on the order the API lists the width/tab selections in.
    ``a`` is the tab's component (its +axis motion is the joint value), ``b``
    the outer one.  Centred / dimensioned / percent width mates hold the tab
    in place and give no joint."""
    mate2 = as_iface(safe_call(sfi, "GetSpecificFeature2"), "IMate2")
    if mate2 is None:
        return None
    if _com_int(safe_prop(mate2, "Type")) != SW_MATE_WIDTH:
        return None
    data = as_iface(safe_call(sfi, "GetDefinition"), "IWidthMateFeatureData")
    if _com_int(safe_prop(data, "ConstraintType")) != SW_MATE_WIDTH_FREE:
        return None
    ne = safe_call(mate2, "GetMateEntityCount") or 0
    if ne != 4:
        return None
    sides = {}                             # top component -> [(full name, geo)]
    for i in range(ne):
        me = as_iface(safe_call(mate2, "MateEntity", i), "IMateEntity2")
        rc = as_iface(safe_prop(me, "ReferenceComponent"), "IComponent2")
        rn = safe_prop(rc, "Name2") if rc else None
        top = _top_level(rn) if rn else None
        geo = _entity_geo(me)
        if top not in name_set or geo is None:
            return None
        sides.setdefault(top, []).append((rn, geo))
    if len(sides) != 2 or any(len(v) != 2 for v in sides.values()):
        return None
    axis = np.asarray(next(iter(sides.values()))[0][1][2], float)
    n = float(np.linalg.norm(axis))
    if n < 1e-9:
        return None
    axis = axis / n
    for ents in sides.values():
        for _rn, geo in ents:
            if abs(float(np.asarray(geo[2], float) @ axis)) < 1.0 - 1e-6:
                return None                # faces not parallel: not a slide

    def span(top):
        return sorted(float(np.asarray(g[1], float) @ axis)
                      for _rn, g in sides[top])
    outer, tab = sorted(sides, key=lambda t: span(t)[1] - span(t)[0],
                        reverse=True)
    (a0, a1), (b0, b1) = span(outer), span(tab)
    lower, upper = a0 - b0, a1 - b1
    if not (upper - lower) > 1e-9:
        return None
    return {"a": tab, "b": outer, "type": "prismatic",
            "axis_point": [float(x) for x in sides[tab][0][1][1]],
            "axis_dir": [float(x) for x in axis],
            "lower": lower, "upper": upper,
            "a_owner": sides[tab][0][0], "b_owner": sides[outer][0][0]}


def _merge_width_travel(specs, widths):
    """Fold free width mate joints into the limit joints on the same pair.

    A limit DISTANCE mate on the same pair and axis bounds the same motion,
    so the joint travel is the intersection of the two ranges (a 0..100 m
    position helper then no longer hides the width mate's real end stops).
    Each width joint replaces the prismatic specs it merged with."""
    out = list(specs)
    for w in widths:
        wd = np.asarray(w["axis_dir"], float)
        lo, hi = w["lower"], w["upper"]
        keep = []
        for s in out:
            if s["type"] == "prismatic" and {s["a"], s["b"]} == {w["a"], w["b"]}:
                c = float(np.asarray(s["axis_dir"], float) @ wd)
                if abs(c) > 1.0 - 1e-6:
                    sign = (1.0 if c > 0 else -1.0) * (1.0 if s["a"] == w["a"]
                                                       else -1.0)
                    s_lo, s_hi = sorted((sign * s["lower"], sign * s["upper"]))
                    n_lo, n_hi = max(lo, s_lo), min(hi, s_hi)
                    if n_hi - n_lo > 1e-9:
                        lo, hi = n_lo, n_hi
                    else:
                        print(f"      WARN: limit mate {s['a']!r} <-> "
                              f"{s['b']!r} [{s_lo:.3f}, {s_hi:.3f}] does not "
                              f"overlap the width mate travel [{lo:.3f}, "
                              f"{hi:.3f}]; using the width mate")
                    continue
            keep.append(s)
        out = [*keep, dict(w, lower=lo, upper=hi)]
    return out


# A limit bound closer to zero than this (metres or radians) is floating-point
# noise from subtracting face positions, not a real travel (#86).
_LIMIT_ZERO_TOL = 1e-12


def _snap_limit_noise(spec):
    """Set a limit spec's ``lower``/``upper`` within ``_LIMIT_ZERO_TOL`` of zero
    to exactly 0, so identical slides store identical limits."""
    for key in ("lower", "upper"):
        v = spec.get(key)
        if v is not None and abs(v) < _LIMIT_ZERO_TOL:
            spec[key] = 0.0
    return spec


def extract_limit_joints(doc, comps):
    """Walk the assembly's mate features -> explicit limit-mate joints.

    These ARE the assembly's real DOFs (SolidWorks LimitDistance/LimitAngle
    mates, and free width mates whose faces are a slide's end stops).
    Returned as ``[{a,b,type,axis_point,axis_dir,lower,upper}]`` with
    ``a``/``b`` top-level component Name2; the build uses them to override the
    over-constrained geometric classification on those edges."""
    name_set = {c.name for c in comps}
    out, widths = [], []
    feat = safe_call(doc, "FirstFeature")
    guard = 0
    while feat is not None and guard < 100000:
        guard += 1
        fi = as_iface(feat, "IFeature")
        if safe_call(fi, "GetTypeName2") == "MateGroup":
            sub = safe_call(fi, "GetFirstSubFeature")
            while sub is not None:
                sfi = as_iface(sub, "IFeature")
                try:
                    spec = _limit_joint_from_feature(sfi, name_set)
                    width = (None if spec else
                             _width_joint_from_feature(sfi, name_set))
                except Exception as e:
                    spec = width = None
                    print(f"      WARN: limit-mate read failed: {e!r}")
                if spec:
                    out.append(spec)
                if width:
                    widths.append(width)
                sub = safe_call(sfi, "GetNextSubFeature")
        feat = safe_call(fi, "GetNextFeature")
    out = _merge_width_travel(out, widths)
    for spec in out:
        _snap_limit_noise(spec)
        print("      limit joint: {} {} <-> {} [{:.3f}, {:.3f}]"
              .format(spec["type"], ascii(spec["a"]),
                      ascii(spec["b"]), spec["lower"], spec["upper"]))
    return out


def choose_base(comps, ground, base_hint=None, adjacency=None):
    """Pick the base/root component.

    If ``base_hint`` (a case-insensitive substring) matches a component name or
    link name, that wins -- the auto heuristic below is unreliable when the only
    assembly-grounded component is a manipulated object (e.g. a workpiece mated
    to the origin) rather than the structural frame.

    Auto pick: the mate-graph HUB -- the part the most components bolt to.  The
    CAD ground set is unreliable (the designer often fixes a convenient arm part
    near the origin, NOT the frame), and the part nearest the arbitrary CAD
    origin is just as arbitrary; the frame everything attaches to is the
    highest-degree node.  Ties break toward a grounded/fixed part, then the part
    nearest the assembly centroid.  (Falls back to grounded/centroid when no
    adjacency is supplied.)  Standard hardware is never picked while any other
    part is left: a screw mated into many parts is a hub of the mate graph,
    but the robot is not built from it."""
    if base_hint:
        for c in comps:
            if base_hint in (c.name, c.link_name):
                return c
        aliases = legacy_link_aliases(comps)
        if base_hint in aliases:
            _note_legacy_link(aliases[base_hint], base_hint)
            return aliases[base_hint]
        h = base_hint.lower()
        for c in comps:        # exact match wins (UI sends full link names)
            if h == c.name.lower() or h == c.link_name.lower():
                return c
        # an old ASCII-only key of a non-ASCII part, before any substring match
        aliases = legacy_link_aliases(comps)
        if base_hint in aliases:
            _note_legacy_link(aliases[base_hint], base_hint)
            return aliases[base_hint]
        # a sub-assembly the normal build keeps whole, expanded here (a build
        # variant's source model): root at the part it is fixed by, so the
        # root frame is the normal build's -- not its first part by name
        anchor = _expanded_anchor(comps, base_hint)
        if anchor is not None:
            return anchor
        for c in comps:
            if h in c.name.lower() or h in c.link_name.lower():
                return c
        collapsed = _collapsed_anchor_for(comps, base_hint)
        if collapsed:
            for c in comps:
                if c.name == collapsed:
                    return c
        print(f"      WARN: base hint '{base_hint}' matched nothing; "
              f"falling back to auto")

    deg = {c.name: 0 for c in comps}
    for key in (adjacency or ()):
        if adjacency[key].get("assembly_datum"):
            continue
        for n in key:
            if n in deg:
                deg[n] += 1
    pts = np.array([np.asarray(c.world, float)[:3, 3] for c in comps], float)
    centroid = pts.mean(axis=0) if len(pts) else np.zeros(3)

    def score(c):
        p = np.asarray(c.world, float)[:3, 3]
        return (deg[c.name], bool(c.fixed) or c.name in ground,
                -float(np.sum((p - centroid) ** 2)))
    pool = [c for c in comps if not c.is_fastener] or comps
    return max(pool, key=score)


def classify_edge(types, axis):
    """Default (auto) joint type from a mate set -- a starting suggestion only.

    Mates are counted ~twice (once per component), so one real CONCENTRIC mate
    shows up as 1-2 occurrences (a single shared shaft => revolute hinge) while
    a bolt circle / pressed bearing has 2+ real concentric mates (3+
    occurrences => rigid).  A **LOCK** mate genuinely blocks rotation => fixed.

    A **PARALLEL** mate does NOT: on a hinge it usually just keeps the two shaft
    axes parallel (redundant with the CONCENTRIC alignment) and leaves rotation
    free.  Treating PARALLEL as anti-rotation wrongly froze one joint per finger
    on the feetech_hand (the short-distal / metacarpal mates use PARALLEL where
    the others use COINCIDENT), so PARALLEL no longer forces ``fixed``.  Genuine
    rigid joints are still pinned down with a joint config (export --config)."""
    if axis is None:
        return "fixed", None
    nconc = types.count("CONCENTRIC")
    if 1 <= nconc <= 2 and "LOCK" not in types:
        return "revolute", axis
    return "fixed", None


# --------------------------------------------------------------------
# Geometric (twist-nullspace) classification.
#
# Mate-type counting cannot tell a hinge from a bolt pair: both are
# "CONCENTRIC x2".  With the full entity geometry we can: each mate
# contributes linear constraints on the relative twist xi = (omega, v)
# (world frame; velocity of a material point x is  v + omega x x), and the
# nullspace of the stacked constraint matrix is the set of motions the
# mates actually leave free.  A bolt pair (two parallel, offset axes)
# kills all rotation; a hinge (everything concentric to ONE line) leaves
# exactly the rotation about it.
# --------------------------------------------------------------------

# mates that COUPLE two otherwise-free DOFs (gear trains etc.) -- they do
# not remove DOF between the pair in a tree sense, so they contribute no
# constraint rows; their presence is surfaced in the note (mimic candidate).
_COUPLING_MATES = {"GEAR", "RACKPINION", "SCREW", "CAMFOLLOWER",
                   "LINEARCOUPLER", "PATH", "UNIVERSALJOINT"}
# swMateEntityType_e values
_ET_POINT, _ET_LINE, _ET_CIRCLE, _ET_PLANE, _ET_CYL = 0, 1, 2, 3, 4


def _perp_basis(d):
    d = np.asarray(d, float)
    a = np.array([1.0, 0.0, 0.0])
    if abs(d @ a) > 0.9:
        a = np.array([0.0, 1.0, 0.0])
    u1 = np.cross(d, a); u1 /= np.linalg.norm(u1)
    u2 = np.cross(d, u1)
    return u1, u2


def _row_trans(u, p):
    """Row for  u . (v + omega x p) = 0  (translation along u blocked at p)."""
    return np.concatenate([np.cross(p, u), u])


def _row_rot(u):
    """Row for  u . omega = 0  (rotation component along u blocked)."""
    return np.concatenate([u, np.zeros(3)])


def _dedup_geo(mates):
    """Drop the duplicate mate records from per-component GetMates iteration."""
    seen = {}
    for m in mates:
        key = (m["type"], bool(m.get("lock_rotation")), tuple(sorted(
            tuple(round(float(v), 9) for v in (list(p) + list(d)))
            for p, d in zip(m["points"], m["dirs"]))))
        seen.setdefault(key, m)
    return list(seen.values())


def _mate_entities(m):
    """[(etype, point, dir|None), ...] with unit dirs, None when degenerate."""
    out = []
    for i, p in enumerate(m["points"]):
        et = m["etypes"][i] if i < len(m["etypes"]) else None
        d = np.asarray(m["dirs"][i], float) if i < len(m["dirs"]) else None
        if d is not None and np.linalg.norm(d) < 1e-9:
            d = None
        out.append((et, np.asarray(p, float), d))
    return out


def _axis_entity(ents):
    """First entity with a usable direction (axis or normal)."""
    for et, p, d in ents:
        if d is not None:
            return et, p, d
    return None


def _mate_rows(m, axes_out, flags):
    """Constraint rows (list of 6-vectors) for one deduped mate record."""
    if m.get("assembly_datum"):
        return _assembly_mate_rows(m, axes_out, flags)
    t = m["type"]
    ents = _mate_entities(m)
    if t in _COUPLING_MATES:
        flags.add("coupling")
        return []
    if t == "LOCK" or (t == "CONCENTRIC" and m.get("lock_rotation")):
        return [_row_rot(e) for e in np.eye(3)] + \
               [_row_trans(e, np.zeros(3)) for e in np.eye(3)]

    ax = _axis_entity(ents)
    if ax is None:
        flags.add("partial")
        return []
    _, p, d = ax

    if t in ("CONCENTRIC", "HINGE"):
        axes_out.append((p, d))
        u1, u2 = _perp_basis(d)
        rows = [_row_trans(u1, p), _row_trans(u2, p),
                _row_rot(u1), _row_rot(u2)]
        if t == "HINGE":                      # hinge also blocks axial slide
            rows.append(_row_trans(d, p))
        return rows

    if t == "PARALLEL":
        u1, u2 = _perp_basis(d)
        return [_row_rot(u1), _row_rot(u2)]

    if t in ("PERPENDICULAR", "ANGLE"):
        return _angle_mate_rows(ents, flags)

    if t in ("COINCIDENT", "DISTANCE", "WIDTH", "SYMMETRIC", "TANGENT"):
        etypes = [et for et, _, _ in ents]
        planes = [(pp, dd) for et, pp, dd in ents
                  if et == _ET_PLANE and dd is not None]
        lines = [(pp, dd) for et, pp, dd in ents
                 if et in (_ET_LINE, _ET_CYL, _ET_CIRCLE) and dd is not None]
        points = [pp for et, pp, _ in ents if et in (_ET_POINT, None)]
        if len(planes) >= 1 and not lines and (_ET_POINT not in etypes):
            n, pp = planes[0][1], planes[0][0]
            if t == "TANGENT":
                return [_row_trans(n, pp)]
            u1, u2 = _perp_basis(n)
            return [_row_trans(n, pp), _row_rot(u1), _row_rot(u2)]
        if planes and lines:                  # line constrained into a plane
            n = planes[0][1]
            lp, ld = lines[0]
            w = np.cross(ld, n)
            rows = [_row_trans(n, lp)]
            if np.linalg.norm(w) > 1e-9:
                rows.append(_row_rot(w / np.linalg.norm(w)))
            return rows
        if planes and _ET_POINT in etypes:    # point held on a plane
            return [_row_trans(planes[0][1], planes[0][0])]
        if len(lines) >= 2 and t == "COINCIDENT":   # edge-on-edge = axis
            lp, ld = lines[0]
            axes_out.append((lp, ld))
            u1, u2 = _perp_basis(ld)
            return [_row_trans(u1, lp), _row_trans(u2, lp),
                    _row_rot(u1), _row_rot(u2)]
        if len(points) >= 2 and t == "COINCIDENT":  # point-on-point
            return [_row_trans(e, points[0]) for e in np.eye(3)]
        # unknown entity combination: fall back to plane-like if any dir
        if t != "TANGENT":
            u1, u2 = _perp_basis(d)
            return [_row_trans(d, p), _row_rot(u1), _row_rot(u2)]
        flags.add("partial")
        return []

    flags.add("partial")                      # unmodelled mate type
    return []


def _angle_mate_rows(entities, flags, *, constrain_aligned=False):
    directions = [direction for _, _, direction in entities if direction is not None]
    if len(directions) >= 2:
        axis = np.cross(directions[0], directions[1])
        norm = np.linalg.norm(axis)
        if norm > 1e-9:
            return [_row_rot(axis / norm)]
        if constrain_aligned:
            # At 0 or pi, preserving alignment constrains both tilts.
            return [_row_rot(direction) for direction in _perp_basis(directions[0])]
    flags.add("partial")
    return []


def _angle_between_directions(directions):
    a, b = np.asarray(directions, float)
    return np.arctan2(np.linalg.norm(np.cross(a, b)), float(a @ b))


def _assembly_mate_rows(m, axes, flags):
    """Rows on the part twist relative to the owning assembly frame."""
    if m.get("travel") is not None:
        return []  # the bound leaves motion along its coordinate
    ents = _mate_entities(m)
    if len(ents) != 2:
        return []
    t = m["type"]
    if t in {"PERPENDICULAR", "ANGLE"}:
        types = {entity_type for entity_type, _, _ in ents}
        line_to_plane = _ET_PLANE in types and bool(types & {_ET_LINE, _ET_CYL, _ET_CIRCLE})
        return _angle_mate_rows(ents, flags, constrain_aligned=t == "ANGLE" or line_to_plane)
    moving, datum = ents
    planes = [(p, d) for et, p, d in ents if et == _ET_PLANE and d is not None]
    lines = [(p, d) for et, p, d in ents
             if et in (_ET_LINE, _ET_CYL, _ET_CIRCLE) and d is not None]
    points = [p for et, p, _ in ents if et == _ET_POINT]
    if t == "PARALLEL" and planes and lines:
        return [_row_rot(np.cross(lines[0][1], planes[0][1]))]
    if t == "PARALLEL" and moving[2] is not None and datum[2] is not None:
        return [_row_rot(u) for u in _perp_basis(datum[2])]
    if len(lines) == 2 and t in {"CONCENTRIC", "COINCIDENT"}:
        p, d = lines[1]
        axes.append((p, d))
        u1, u2 = _perp_basis(d)
        rows = [_row_trans(u1, p), _row_trans(u2, p), _row_rot(u1), _row_rot(u2)]
        if m.get("lock_rotation"):
            rows.append(_row_rot(d))
        return rows
    if t in {"COINCIDENT", "DISTANCE"}:
        if planes:
            p, n = planes[-1]
            if points:
                return [_row_trans(n, points[0])]
            if lines:
                lp, ld = lines[0]
                w = np.cross(ld, n)
                return [_row_trans(n, lp), _row_rot(w)]
            if len(planes) == 2:
                return [_row_trans(n, p), *(_row_rot(u) for u in _perp_basis(n))]
        if len(points) == 2:
            p, q = points
            if t == "COINCIDENT":
                return [_row_trans(u, p) for u in np.eye(3)]
            separation = p - q
            norm = np.linalg.norm(separation)
            if norm > 1e-9:
                return [_row_trans(separation / norm, p)]
        if points and lines and t == "COINCIDENT":
            _, d = lines[0]
            return [_row_trans(u, points[0]) for u in _perp_basis(d)]
    flags.add("partial")
    return []


def _datum_is_rigid(mates):
    rows = []
    axes, flags = [], set()
    for mate in mates:
        rows.extend(_assembly_mate_rows(mate, axes, flags))
    return bool(rows) and _twist_nullspace(rows).shape[1] == 0


def _cluster_axes(axes):
    """Merge collinear (point, dir) axis candidates; keep first of each line."""
    out = []
    for p, d in axes:
        dup = False
        for q, e in out:
            if abs(float(d @ e)) > 1.0 - 1e-8 \
                    and np.linalg.norm(np.cross(p - q, e)) < 1e-6:
                dup = True
                break
        if not dup:
            out.append((p, d))
    return out


# Below this radius a free rotation axis inside a sub-assembly is read as a
# screw or a pin rather than a bearing.  3 mm suits machined hardware, but a
# robot built from hobby servos has real joints under it: an STS3215's horn
# mates on a 2.4 mm boss, so every servo in that quadruped welded shut and the
# robot came out with 0 revolute joints.  `strict_min_radius:` in joints.yaml
# lets such a machine lower it without weakening the default for everyone else.
# A non-fastener pair whose mates leave a single turn, or that the CAD shows
# turned, is exempt without it (see _small_boss_bearing).
_STRICT_MIN_RADIUS = 0.003


def strict_min_radius(value):
    """The fastener/bearing radius cut-off (metres), or the default for None."""
    return _STRICT_MIN_RADIUS if value is None else float(value)


def _max_concentric_radius(recs):
    radii = [r for m in recs if m["type"] == "CONCENTRIC"
             for r in (m.get("radii") or []) if r]
    return max(radii) if radii else None


def _twist_nullspace(rows):
    """Orthonormal 6 x k basis of the relative twists constraint ``rows`` allow."""
    A = np.asarray(rows, float)
    _, s, vt = np.linalg.svd(A)
    tol = max(s[0] * 1e-8, 1e-12) if len(s) else 1e-12
    rank = int((s > tol).sum())
    return vt[rank:].T


def mate_motion_basis(mates):
    """The relative motions a pair's mates leave free, or None.

    Parameters
    ----------
    mates : list of MateGeo or dict
        One edge's mate geometry (world frame).

    Returns
    -------
    numpy.ndarray | None
        Orthonormal 6 x k basis of the free relative twists (rows wx, wy, wz,
        vx, vy, vz; ``k`` = free DOF), or None when no mate has geometry the
        classifier models.
    """
    recs = _dedup_geo([m if isinstance(m, dict) else m.model_dump()
                       for m in mates])
    rows, axes, flags = [], [], set()
    for m in recs:
        rows.extend(_mate_rows(m, axes, flags))
    return _twist_nullspace(rows) if rows else None


def classify_edge_geo(mates, strict=False, min_radius=None):
    """(jtype, axis, note) from full mate geometry; None -> caller falls back.

    Builds the twist constraint matrix from the deduped mates and inspects
    its nullspace: 0 DOF -> fixed; free rotation about a concentric axis ->
    revolute about it; a single pure translation -> prismatic; anything
    else stays fixed with an explanatory note.

    ``strict`` (used for SUB-ASSEMBLY internals): a free rotation whose
    concentric radius is below ~3 mm is a screw or pin hole, not a bearing
    -- inside sub-assemblies these are almost always fasteners, so they
    classify fixed instead of revolute."""
    recs = _dedup_geo(mates)
    rows, axes, flags = [], [], set()
    for m in recs:
        rows.extend(_mate_rows(m, axes, flags))
    if not rows:
        return None                            # nothing usable -- legacy path
    N = _twist_nullspace(rows)                 # 6 x k nullspace basis
    k = N.shape[1]
    extra = "; has coupling mate (mimic candidate)" if "coupling" in flags \
        else ""
    extra += "; some mates unmodelled" if "partial" in flags else ""

    if k == 0:
        return "fixed", None, "geo: fully constrained" + extra

    # is rotation about one of the CAD axes still free?
    for p, d in _cluster_axes(axes):
        xi = np.concatenate([d, -np.cross(d, p)])
        r = xi - N @ (N.T @ xi)
        if np.linalg.norm(r) < 1e-6 * np.linalg.norm(xi):
            if strict:
                rmax = _max_concentric_radius(recs)
                if rmax is not None and rmax < strict_min_radius(min_radius):
                    return "fixed", None, \
                        (f"geo: free axis but r={rmax*1000:.1f}mm "
                         f"= fastener, not bearing -> fixed" + extra)
            note = f"geo: free rotation about mate axis ({k} DOF)" + extra
            return "revolute", (p, d), note
    if k == 1:
        w, v = N[:3, 0], N[3:, 0]
        if np.linalg.norm(w) < 1e-9:
            vn = v / np.linalg.norm(v)
            # axial slide along a bolt/boss (concentric) axis is just an
            # unmodelled face contact, not an intended prismatic joint
            if any(abs(float(vn @ d)) > 0.999 for _, d in axes):
                return "fixed", None, \
                    "geo: only axial slide along a fastener axis" + extra
            p0 = recs[0]["points"][0] if recs[0]["points"] else [0, 0, 0]
            return "prismatic", (np.asarray(p0, float), vn), \
                "geo: 1 DOF pure translation" + extra
        pitch = float(w @ v) / float(w @ w)
        if abs(pitch) < 1e-6:
            p0 = np.cross(w, v) / float(w @ w)
            return "revolute", (p0, w / np.linalg.norm(w)), \
                "geo: 1 DOF rotation (derived axis)" + extra
        return "fixed", None, "geo: screw-like 1 DOF -> fixed" + extra
    if len(axes) and k >= 2:
        return "fixed", None, \
            f"geo: rotation blocked, under-constrained ({k} DOF)" + extra
    return "fixed", None, \
        f"geo: under-constrained ({k} DOF) -> fixed; verify" + extra


def classify_edge_auto(rec):
    """(jtype, axis, note): geometric when the graph has it, else legacy."""
    if rec.get("force_fixed"):
        return "fixed", None, rec.get("declared_note") or "config: force_fixed"
    lj = rec.get("limit_joint")
    if lj:                  # declared joint, or SolidWorks LimitDistance/Angle
        return lj["type"], lj["axis"], \
            lj.get("note") or "limit mate (SolidWorks slider/hinge)"
    ra = rec.get("reference_axis")
    if ra:
        # a reference axis the DESIGNER drew across this pair: the mates are
        # whatever they are, but the author has said where the joint is.  Wins
        # over the fastener heuristic -- an axis drawn through a shoulder bolt
        # means it turns.
        return "revolute", ra["axis"], \
            f"reference axis {ra['name']!r} drawn in CAD"
    if rec.get("fastener"):
        return "fixed", None, "fastener welded fixed"
    mates = rec.get("mates")
    if mates:
        try:
            out = classify_edge_geo(mates, strict=rec.get("strict", False),
                                    min_radius=rec.get("strict_min_radius"))
            if out is not None and out[0] == "fixed" \
                    and "fastener, not bearing" in (out[2] or ""):
                why = _small_boss_bearing(rec, mates)
                if why:
                    jt, ax, note = classify_edge_geo(mates, strict=False)
                    if jt != "fixed":
                        return jt, ax, f"{note}; small boss, but {why}"
            if out is not None:
                return out
        except Exception as e:
            print(f"      WARN: geometric classify failed ({e!r}); "
                  f"using mate-type heuristic")
    jt, ax = classify_edge(rec.get("types", []), rec.get("axis"))
    return jt, ax, None


def _small_boss_bearing(rec, mates):
    """Why a free axis under the fastener radius cut-off is a bearing, or None.

    The cut-off reads a small boss inside a sub-assembly as a screw.  A hobby
    servo's horn turns on one (an STS3215's is 2.4 mm), so it is overruled
    when either

    - a placed instance shows the pair turned about the axis
      (``rec["turns_in_cad"]``), or
    - neither part is a fastener (``rec["hardware_free"]``) and the pair's own
      mates leave exactly one free motion -- the turn about the axis.  A screw
      is concentric + coincident too, which is why fasteners are excluded.

    Parameters
    ----------
    rec : dict
        Sub-assembly edge record.
    mates : list of dict
        Its mate geometry.

    Returns
    -------
    str or None
        A short reason for the joint note, or None to keep the weld.
    """
    if rec.get("turns_in_cad"):
        return "turned in CAD"
    if rec.get("hardware_free"):
        basis = mate_motion_basis(mates)
        if basis is not None and basis.shape[1] == 1:
            return "no fastener and its mates leave one free turn"
    return None


def _edge_is_weak(jt_ax_note, types):
    """True for edges that should be a LAST RESORT as tree parents.

    Inter-part alignment leftovers (under-constrained DISTANCE pairs, the
    axial slide of an unmodelled face contact) and pure coupling mates
    (RACKPINION/GEAR) describe a relationship, not an attachment -- routing
    the spanning tree through one of them parents a link to the wrong side
    (e.g. vial_pick's right fingertip ended up under the LEFT fingertip via
    their alignment mate instead of under its own bolted finger)."""
    note = jt_ax_note[2]
    if note and ("under-constrained" in note or "only axial slide" in note
                 or "screw-like" in note):
        return True
    if types and all(t in _COUPLING_MATES for t in types):
        return True
    return False


def _concentric_axis_of(rec, *, locked=False):
    """Find an unlocked concentric or hinge axis, or a locked concentric axis."""
    try:
        recs = _dedup_geo(rec.get("mates") or [])
    except Exception:
        return None
    for m in recs:
        mate_type = m.get("type")
        mate_locked = mate_type == "CONCENTRIC" and bool(m.get("lock_rotation"))
        if mate_type in ("CONCENTRIC", "HINGE") and mate_locked == locked:
            pts, dirs = m.get("points") or [], m.get("dirs") or []
            if pts and dirs:
                d = np.asarray(dirs[0], float)
                n = float(np.linalg.norm(d))
                if n > 1e-9:
                    return np.asarray(pts[0], float), d / n
    return None


def _contact_point_on_axis(rec, pt, d):
    """``pt`` slid along the axis ``d`` onto the edge's contact plane.

    SolidWorks reports a concentric mate's point wherever the cylinder
    SURFACE has its origin -- for two hip axles extruded from one sketch, the
    same end of the line for the left and the right leg -- so used verbatim
    it can put a joint frame on the far side of the robot.  A COINCIDENT mate
    between two planes perpendicular to the axis marks where the parts
    actually meet; the point is moved there (the nearest such plane, if
    several).  Kinematics are unchanged: the point only moves along the axis.
    Without such a plane ``pt`` is returned as is.
    """
    d = np.asarray(d, float)
    n = float(np.linalg.norm(d))
    if n < 1e-9:
        return pt
    d = d / n
    pt = np.asarray(pt, float)
    best = None
    for m in _dedup_geo(rec.get("mates") or []):
        if m.get("type") != "COINCIDENT":
            continue
        ents = _mate_entities(m)
        if len(ents) != 2 or any(et != _ET_PLANE or nd is None
                                 for et, _p, nd in ents):
            continue
        if any(abs(float(nd @ d)) < 1.0 - 1e-6 for _et, _p, nd in ents):
            continue
        t = float((ents[0][1] - pt) @ d)
        if best is None or abs(t) < abs(best):
            best = t
    return pt if best is None else pt + best * d


def _attach_limit_joint(adjacency, a, b, jtype, ax_pt, ax_dir, lower, upper):
    """Mark the ``a``--``b`` edge as a limit-mate joint (see
    :func:`extract_limit_joints`); ``a`` is the mate's reference component,
    the one whose motion along +axis grows the mate distance/angle."""
    rec = adjacency.setdefault(frozenset((a, b)),
                               {"types": [], "axis": None, "mates": []})
    if jtype == "revolute":
        # a LimitAngle mate fixes the travel but its plane point is NOT on the
        # rotation axis -- the hinge is the concentric/cylinder mate on the
        # same pair.  Pivoting about the angle-plane point swings the part
        # around an offset centre (the screen hinge was ~5 cm off); use the
        # concentric axis line so it rotates in place.  Keep the limit's
        # direction SIGN (lower/upper + ref are relative to it).
        # Prefer an unlocked axis. A locked cylinder still locates the pivot
        # when the LimitAngle already defines the revolute joint.
        cax = _concentric_axis_of(rec) or _concentric_axis_of(rec, locked=True)
        if cax is not None:
            cp, cd = cax
            n = np.linalg.norm(ax_dir) or 1.0
            if abs(float(cd @ (ax_dir / n))) > 0.99:
                ax_pt = cp
                ax_dir = cd if float(cd @ ax_dir) >= 0 else -cd
    rec["limit_joint"] = {
        "type": jtype, "ref": a,
        "axis": (ax_pt, ax_dir),
        "lower": float(lower), "upper": float(upper)}
    return rec


def _limit_side(names, top, owner):
    """The component a limit mate's side lands on once sub-assemblies are
    expanded: ``top`` while it still exists, else the deepest expanded
    component the side's ``owner`` (full Name2) lies in.  None when ``top``
    was expanded and no owner was recorded (an older extract)."""
    if top in names:
        return top
    if not owner:
        return None
    hits = [n for n in names if owner == n or owner.startswith(n + "/")]
    return max(hits, key=len) if hits else None


def _rigid_host(name, avoid, names, dropped, adjacency, skip=()):
    """The kept component an excluded part ``name`` is rigidly held by.

    Walks rigid mate edges (``dropped`` holds the edges removed with the
    excluded parts) from ``name`` through other excluded parts until a kept
    component is reached.  ``avoid`` -- the limit mate's other side -- is
    never a host: that edge is the joint itself.  Edges in ``skip`` (every
    limit mate's pair) are never walked: before its limit is attached such
    an edge can read as fixed.  None when nothing holds it.
    """
    seen = {name}
    frontier = [name]
    edges = list(dropped.items()) + list(adjacency.items())
    while frontier:
        nxt = []
        for cur in frontier:
            hosts = []
            for key, rec in edges:
                if cur not in key or len(key) != 2 or key in skip:
                    continue
                (other,) = key - {cur}
                if other in seen or other == avoid:
                    continue
                try:
                    rigid = classify_edge_auto(rec)[0] == "fixed"
                except Exception:
                    rigid = False
                if not rigid:
                    continue
                seen.add(other)
                if other in names:
                    hosts.append(other)
                else:
                    nxt.append(other)
            if hosts:
                return sorted(hosts)[0]
        frontier = nxt
    return None


def _held_by_nothing(name, names, dropped, adjacency, skip=()):
    """True when no mate at all links excluded part ``name`` -- through other
    excluded parts -- to a kept component (a mate-less pattern copy, say).
    Such a part stays where it was placed, so it is held with the base."""
    seen = {name}
    frontier = [name]
    edges = list(dropped.items()) + list(adjacency.items())
    while frontier:
        nxt = []
        for cur in frontier:
            for key, _rec in edges:
                if cur not in key or len(key) != 2 or key in skip:
                    continue
                (other,) = key - {cur}
                if other in names:
                    return False
                if other not in seen:
                    seen.add(other)
                    nxt.append(other)
        frontier = nxt
    return True


def attach_base_held_limits(adjacency, base, pending):
    """Attach the limit mates whose excluded side nothing holds (see
    :func:`_attach_limit_joints`) to the pair of their kept side and the
    ``base``, once the base is known.  Marked ``carried``, so the configured
    tree checks type and axis before using them (#72)."""
    n = 0
    for s, kept, gone in pending:
        if kept == base.name:
            continue
        if adjacency.get(frozenset((kept, base.name)), {}).get("limit_joint"):
            print(f"      WARN: limit mate {s['a']!r} <-> {s['b']!r} not "
                  f"carried to {kept!r} <-> {base.name!r}: that pair has "
                  "its own limit")
            continue
        # the mate's reference side keeps its role: the base stands in for
        # the excluded side
        rec = _attach_limit_joint(adjacency, kept, base.name, s["type"],
                                  np.asarray(s["axis_point"], float),
                                  np.asarray(s["axis_dir"], float),
                                  s["lower"], s["upper"])
        lj = rec["limit_joint"]
        if s["a"] == gone:
            lj["ref"] = base.name
        lj["mate"] = f"{s['a']} <-> {s['b']}"
        lj["carried"] = f"{gone} is excluded and held by no mate, so by the base"
        n += 1
    return n


def _attach_limit_joints(comps, adjacency, specs, dropped=None,
                         base_held_out=None):
    """Attach limit-mate ``specs`` (see :func:`from_graph`) to the edges
    between the components they land on, AFTER every expansion: a side whose
    instance was expanded moves to the child that owns its mated face.

    A side that was excluded moves to the kept component it is rigidly held
    by (``dropped`` holds the mate edges removed with the excluded parts), and
    the limit is marked ``carried`` so the configured tree checks its type and
    axis before using it (#72).  One that no mate links to a kept part at all
    goes to ``base_held_out`` as ``(spec, kept side, excluded side)``, for
    :func:`attach_base_held_limits` once the base is chosen.

    Returns how many were attached; a mate that cannot be placed is reported,
    never dropped silently."""
    names = {c.name for c in comps}
    dropped = dropped or {}
    limit_pairs = {frozenset((s["a"], s["b"])) for s in specs}
    n = 0
    for s in specs:
        a = _limit_side(names, s["a"], s.get("a_owner"))
        b = _limit_side(names, s["b"], s.get("b_owner"))
        carried = None
        if (a is None) != (b is None):
            gone, kept = (s["a"], b) if a is None else (s["b"], a)
            if not any(gone == m or m.startswith(gone + "/") for m in names):
                host = _rigid_host(gone, kept, names, dropped, adjacency,
                                   skip=limit_pairs)
                if host is None and base_held_out is not None \
                        and _held_by_nothing(gone, names, dropped, adjacency,
                                             skip=limit_pairs):
                    base_held_out.append((s, kept, gone))
                    continue
                if host is None or host == kept:
                    print(f"      WARN: limit mate {s['a']!r} <-> {s['b']!r} "
                          f"not applied: {gone!r} is excluded and no kept "
                          f"part holds it rigidly")
                    continue
                carried = f"{gone} is excluded, held by {host}"
                a, b = (host, b) if a is None else (a, host)
        if a is None or b is None or a == b:
            gone = [x for x, got in ((s["a"], a), (s["b"], b)) if got is None]
            if gone and all(any(x == m or m.startswith(x + "/")
                                for m in names) for x in gone):
                print(f"      WARN: limit mate {s['a']!r} <-> {s['b']!r} not "
                      f"applied: {', '.join(map(repr, gone))} was expanded "
                      f"and this graph.json does not record which part the "
                      f"mate holds -- re-extract to apply it")
            continue
        if carried and adjacency.get(frozenset((a, b)), {}).get("limit_joint"):
            print(f"      WARN: limit mate {s['a']!r} <-> {s['b']!r} not "
                  f"carried to {a!r} <-> {b!r} ({carried}): that pair has "
                  f"its own limit")
            continue
        rec = _attach_limit_joint(adjacency, a, b, s["type"],
                                  np.asarray(s["axis_point"], float),
                                  np.asarray(s["axis_dir"], float),
                                  s["lower"], s["upper"])
        rec["limit_joint"]["mate"] = f"{s['a']} <-> {s['b']}"
        if carried:
            rec["limit_joint"]["carried"] = carried
        n += 1
    return n


def _limit_spec(lj, prefix="", T=None):
    """A LimitJoint as a :func:`_attach_limit_joints` spec, its names under
    ``prefix`` (an expanded instance) and its geometry mapped through ``T``."""
    pt = np.asarray(lj.axis_point, float)
    d = np.asarray(lj.axis_dir, float)
    if T is not None:
        pt = T[:3, :3] @ pt + T[:3, 3]
        d = T[:3, :3] @ d
    a_owner = getattr(lj, "a_owner", None)
    b_owner = getattr(lj, "b_owner", None)
    return {"a": prefix + lj.a, "b": prefix + lj.b, "type": lj.type,
            "axis_point": pt, "axis_dir": d,
            "lower": lj.lower, "upper": lj.upper,
            "a_owner": prefix + a_owner if a_owner else None,
            "b_owner": prefix + b_owner if b_owner else None}


def _axis_translation_is_free(rel, d, tol=1e-4):
    """True if the relative-twist nullspace ``rel`` (6 x k: rows wx,wy,wz,
    vx,vy,vz) can realise a PURE translation along unit ``d`` (zero rotation).

    Used to second-guess the single-edge axial-slide weld with the assembly-
    wide solve: if the two bodies can still slide freely along the concentric
    axis once EVERY mate in the assembly is accounted for, that slide is a real
    linear guide (the printer's Z gantry on its rails), not a bolt's unmodelled
    face contact -- exactly what SolidWorks lets you drag."""
    if rel.shape[1] == 0:
        return False
    d = np.asarray(d, float)
    nd = float(np.linalg.norm(d))
    if nd < 1e-9:
        return False
    target = np.concatenate([np.zeros(3), d / nd])
    Q, _ = np.linalg.qr(rel)                  # orthonormal basis of col-space
    resid = target - Q @ (Q.T @ target)
    return float(np.linalg.norm(resid)) < tol


def _restrict_joint_motion(joint, relative, previous):
    """Restrict an inferred joint to the motion left by assembly datum mates."""
    kind, axis, note = joint
    movable = kind in _MOVABLE_TYPES and axis is not None
    if not movable and "under-constrained" not in (note or ""):
        return joint
    U, s, _ = np.linalg.svd(relative, full_matrices=False)
    basis = U[:, s > 1e-6]
    if basis.shape[1] == np.linalg.matrix_rank(previous, tol=1e-6):
        return joint
    if movable:
        p, d = axis
        twist = np.r_[np.zeros(3), d] if kind == "prismatic" else np.r_[d, np.cross(p, d)]
        if np.linalg.norm(twist - basis @ (basis.T @ twist)) < 1e-6 * np.linalg.norm(twist):
            return joint
    else:
        p = np.zeros(3)
    if basis.shape[1] == 1:
        w, v = basis[:3, 0], basis[3:, 0]
        if np.linalg.norm(w) < 1e-6:
            return "prismatic", (p, v / np.linalg.norm(v)), "geo: assembly datum leaves one slide"
        if abs(float(w @ v)) < 1e-6 * float(w @ w):
            return ("revolute", (np.cross(w, v) / float(w @ w), w / np.linalg.norm(w)),
                    "geo: assembly datum leaves one rotation")
    if movable:
        return "fixed", None, (note or "geo:") + "; assembly datum blocks inferred axis"
    return joint


def _demote_globally_locked(comps, adjacency, edge):
    """Replicate SolidWorks' GLOBAL drag solve.

    Pairwise mates can leave a rotation free while other paths through the
    assembly lock it (a cover hinge-mated to its twin but ALSO pinned to the
    frame on a different axis can rotate about neither).  Build the whole-
    assembly constraint system -- 6-DOF twist per component, every mate of
    every edge contributing rows on the RELATIVE twist of its pair -- and
    keep a movable edge only if the system's nullspace contains a motion in
    which that pair actually moves relative to each other."""
    names = {n for key in edge for n in key}
    assembly_mates = getattr(adjacency, "assembly_mates", {})
    datum_rows = []
    for (part, frame), mates in assembly_mates.items():
        flags, axes = set(), []
        for m in mates:
            datum_rows.extend((frame, part, row) for row in _assembly_mate_rows(m, axes, flags))
    if datum_rows:
        names.update(n for pair in assembly_mates for n in pair if n is not None)
        names.update(adjacency.frames)
        names.update(adjacency.fixed_to_frame)
    names = sorted(names)
    if not names or len(names) > 400:        # keep builds bounded
        return
    idx = {n: i for i, n in enumerate(names)}
    path_of = {c.name: c.part_path for c in comps}
    rows = []

    def row_for(a, b, r6):
        row = np.zeros(6 * len(names))
        if a is not None:
            row[6 * idx[a]:6 * idx[a] + 6] = -r6
        row[6 * idx[b]:6 * idx[b] + 6] = r6
        return row
    for key, rec in adjacency.items():
        a, b = tuple(key)
        if a not in idx or b not in idx:
            continue
        # a SolidWorks limit mate IS a slider/hinge -- its DISTANCE/ANGLE mate
        # rows would (over-)constrain the global system and falsely lock the
        # mechanism, so keep them out (and never demote it, below).  An edge
        # the designer drew a reference axis across is the same kind of
        # statement, made by hand: the mates there are known to be incomplete.
        if rec.get("limit_joint") or rec.get("reference_axis") or rec.get("assembly_datum"):
            continue
        # CLOCKING mates encode a display pose, not structure, yet they
        # really do freeze the mechanism in SolidWorks.  Two shapes:
        #  - pure-alignment between two instances of the SAME part (wheel
        #    faces kept parallel) without any concentric;
        #  - orientation-only edges (PARALLEL/ANGLE and nothing else) --
        #    they carry no position at all, only a chosen pose (a hinge
        #    arm held parallel to the cover).
        # Keep both out of the global system so they cannot lock joints.
        types = set(rec.get("types") or [])
        if path_of.get(a) and path_of.get(a) == path_of.get(b) \
                and "CONCENTRIC" not in types:
            continue
        if types and types <= {"PARALLEL", "ANGLE"}:
            continue
        # pure plane-on-plane edges (COINCIDENT and nothing else) BETWEEN
        # different sub-assembly instances are resting contacts, not
        # structure; through a loop they freeze real hinges (vial gripper:
        # the stopper ring resting on linkB welded the A<->B hinge).
        # WITHIN one instance a plane stack is deliberate construction
        # (mechanum's battery box spacers) and must keep its rows.
        if types and types <= {"COINCIDENT"}:
            inst_a = a.rsplit("/", 1)[0] if "/" in a else None
            inst_b = b.rsplit("/", 1)[0] if "/" in b else None
            if inst_a != inst_b:
                continue
        try:
            recs = _dedup_geo(rec.get("mates") or [])
        except Exception:
            continue
        axes, flags = [], set()
        for m in recs:
            for r6 in _mate_rows(m, axes, flags):
                rows.append(row_for(a, b, r6))
    if not rows and not datum_rows:
        return
    ordinary = _twist_nullspace(rows) if rows else np.eye(6 * len(names))
    N = ordinary
    if datum_rows:
        extra = [row_for(a, b, row) for a, b, row in datum_rows]
        extra.extend(row_for(frame, part, row)
                     for part, frame in adjacency.fixed_to_frame.items() for row in np.eye(6))
        N = ordinary @ _twist_nullspace(np.asarray(extra) @ ordinary)
    demoted = 0
    rigid = set()
    for key in list(edge.keys()):
        a, b = tuple(key)
        arec = adjacency.get(key, {})
        if arec.get("limit_joint") or arec.get("reference_axis"):
            continue                # authoritative: a limit mate or an
                                    # author-drawn reference axis
        rel = N[6 * idx[b]:6 * idx[b] + 6, :] - N[6 * idx[a]:6 * idx[a] + 6, :]
        if np.linalg.norm(rel) < 1e-6:
            rigid.add(key)
            jt, ax, note = edge[key]
            if jt in _MOVABLE_TYPES:
                edge[key] = ("fixed", None,
                             (note or "geo:") + "; globally locked (pairwise "
                             "free, but no assembly-wide motion moves this "
                             "pair -- matches the SolidWorks drag solve)")
                demoted += 1
        elif datum_rows:
            before = ordinary[6 * idx[b]:6 * idx[b] + 6] - ordinary[6 * idx[a]:6 * idx[a] + 6]
            edge[key] = _restrict_joint_motion(edge[key], rel, before)
    if demoted:
        print(f"      global solve: {demoted} pairwise-movable edge(s) "
              f"are locked by the rest of the assembly")
    # The reverse of demotion: classify_edge_geo welds a lone concentric-axis
    # slide to fixed because, edge-on-its-own, it cannot tell a linear guide
    # from a bolt's unmodelled face contact.  The assembly-wide solve CAN -- if
    # the pair still slides freely along that axis with EVERY mate accounted
    # for, it is a real prismatic (the Z gantry rides its rails), so promote it
    # back.  Tagged fasteners never reach here (their edge is already "fastener
    # welded fixed", a different note), so this won't resurrect the bolt forest.
    promoted = 0
    for key in list(edge.keys()):
        jt, _ax, note = edge[key]
        if jt != "fixed" or not note or "only axial slide" not in note:
            continue
        if key in rigid:
            continue                          # global solve says it's locked
        a, b = tuple(key)
        if a not in idx or b not in idx:
            continue
        cax = _concentric_axis_of(adjacency.get(key, {}))
        if cax is None:
            continue
        rel = N[6 * idx[b]:6 * idx[b] + 6, :] - N[6 * idx[a]:6 * idx[a] + 6, :]
        if not _axis_translation_is_free(rel, cax[1]):
            continue
        edge[key] = ("prismatic", cax,
                     "geo: concentric slide the global solve proves FREE "
                     "(linear guide, not a fastener) -> prismatic")
        promoted += 1
    if promoted:
        print(f"      global solve: {promoted} concentric slide(s) are FREE in "
              f"the assembly -> prismatic (linear guide, not a fastener)")
        # Two PARALLEL promoted slides off a common frame part, whose moving
        # ends are directly tied, are one carriage on twin rails (the gantry's
        # two rail holders): only ONE is the real DOF.  Weld the tie between
        # them rigid so the spanning tree keeps the carriage in one group and
        # drops the second rail as a loop closure -- otherwise the second
        # holder is a phantom slider that floats off when the gantry moves.
        prom = [k for k in edge if "linear guide" in (edge[k][2] or "")]
        welded = 0
        for i in range(len(prom)):
            for j in range(i + 1, len(prom)):
                k1, k2 = prom[i], prom[j]
                common = k1 & k2
                if len(common) != 1:
                    continue
                frame = next(iter(common))
                c1 = next(iter(k1 - {frame}))
                c2 = next(iter(k2 - {frame}))
                d1 = np.asarray(edge[k1][1][1], float)
                d2 = np.asarray(edge[k2][1][1], float)
                if abs(float(d1 @ d2)) < 0.999:
                    continue                  # not the same rail direction
                tie = frozenset((c1, c2))
                if tie in edge and edge[tie][0] == "fixed" and tie not in rigid:
                    rigid.add(tie)
                    welded += 1
        if welded:
            print(f"      global solve: {welded} twin-rail tie(s) welded "
                  f"rigid (one carriage, one slide DOF)")
    return rigid


def _demote_coaxial_duplicates(edge, adjacency):
    """Within ONE expanded sub-assembly instance, several mate pairs can ride
    the same physical axis (output bearing + far-side flange of a servo).
    Only one of them is the joint; the rest are support bearings -- left
    movable they add phantom DOF and half the unit (servo body included)
    spins.  Keep the largest-radius edge per axis line, fix the others."""
    def prefix(name):
        return name.rsplit("/", 1)[0] if "/" in name else None

    def radius_of(key):
        radii = [r for m in adjacency.get(key, {}).get("mates", [])
                 if m.get("type") == "CONCENTRIC"
                 for r in (m.get("radii") or []) if r]
        return max(radii) if radii else 0.0

    groups = {}
    for key, (jt, ax, _note) in edge.items():
        if jt not in _MOVABLE_TYPES or ax is None:
            continue
        prefs = {prefix(n) for n in key}
        if len(prefs) != 1 or None in prefs:
            continue                      # only inside one expanded instance
        groups.setdefault(next(iter(prefs)), []).append(key)

    for _pref, keys in groups.items():
        keys.sort(key=lambda k: (-radius_of(k), sorted(k)))
        kept = []
        for key in keys:
            jt, ax, note = edge[key]
            p = np.asarray(ax[0], float)
            d = np.asarray(ax[1], float)
            dup = any(abs(float(d @ kd)) > 1.0 - 1e-6
                      and np.linalg.norm(np.cross(p - kp, kd)) < 1e-4
                      for kp, kd in kept)
            if dup:
                edge[key] = ("fixed", None,
                             (note or "geo:") + "; coaxial support bearing "
                             "of an existing joint -> fixed")
            else:
                kept.append((p, d))


def _mirror_axis_fallback(comps, edge_info, inherit_type=False):
    """Give a mate-less child the joint of its mated twin.

    A SolidWorks mirror-feature copy or pattern copy carries no mates, so its
    edge reaches here with no axis (and, in the auto tree, no joint type).  But
    the SAME part is a real joint on the original side: the axis is a feature of
    that part, identical in the part's own frame, so reflect each twin's axis
    into this child's pose -- ``ax = W_child . W_twin^-1 . ax_twin`` -- and
    accept it when every same-part twin AGREES up to sign (four identical wheels
    share one spin axis; a part used in unrelated roles stays ambiguous and is
    left untouched).  With ``inherit_type`` the twin's joint TYPE is copied too
    (the auto tree has no mate to type the copy, so a mirrored revolute would
    otherwise weld as a fixed link)."""
    by_name = {c.name: c for c in comps}
    axis_by_child = {ch: info["axis"] for (ch, _pa), info in edge_info.items()
                     if info.get("axis") is not None}
    type_by_child = {ch: info.get("type") for (ch, _pa), info in
                     edge_info.items() if info.get("axis") is not None}
    for (child, parent), info in edge_info.items():
        if info.get("axis") is not None or info.get("declared"):
            continue
        cR = by_name.get(child)
        if cR is None or not cR.part_path:
            continue
        if cR.is_fastener:
            continue          # hardware welds fixed -- no twin spin axis to copy
        # a part RIGIDLY fixed onto its OWN same-part twin rides that twin's
        # joint (the gantry's two rail holders are one carriage on one slide);
        # inheriting a second copy of the joint here would double the DOF and
        # the part would float off when the real joint moves -- leave it fixed.
        pR = by_name.get(parent)
        if info.get("type") == "fixed" and pR is not None \
                and pR.part_path == cR.part_path:
            continue
        sibs = [ch for ch in axis_by_child
                if ch != child and by_name.get(ch)
                and by_name[ch].part_path == cR.part_path]
        cands = []
        WR = np.asarray(cR.world, float)
        for s in sibs:
            try:
                T = WR @ np.linalg.inv(np.asarray(by_name[s].world, float))
            except np.linalg.LinAlgError:
                continue
            axS = axis_by_child[s]
            pt = (T @ np.append(np.asarray(axS[0], float), 1.0))[:3]
            d = T[:3, :3] @ np.asarray(axS[1], float)
            nrm = float(np.linalg.norm(d))
            if nrm > 1e-9:
                cands.append((pt, d / nrm))
        if not cands:
            continue
        d0 = cands[0][1]
        if not all(abs(float(d0 @ d)) > 0.99 for _, d in cands):
            continue                      # siblings disagree -> truly ambiguous
        info["axis"] = cands[0]
        info["mirrored_axis"] = True
        if inherit_type and info.get("type") not in _MOVABLE_TYPES:
            ttypes = {type_by_child[s] for s in sibs
                      if type_by_child.get(s) in _MOVABLE_TYPES}
            if len(ttypes) == 1:
                info["type"] = next(iter(ttypes))
                info["lower"], info["upper"] = (
                    (-0.05, 0.05) if info["type"] == "prismatic"
                    else (-3.141592, 3.141592))
    return edge_info


def apply_reference_axis_overrides(comps, adjacency, reference_axes,
                                   assignments):
    """Let a CAD reference axis define ONE joint.

    Designers draw a reference axis exactly where the mates say least -- a
    joint whose constraints were never modelled.  The SW2URDF import routes
    already read these axes, but only as part of an all-or-nothing
    reconstruction of the WHOLE tree, which needs the add-in's naming or its
    payload; when any part of that fails, the axes are extracted and then
    ignored.  This is the partial form: one axis overrides one pair's verdict
    and every other edge keeps its inferred one.

    Which pair an axis belongs to has to be SAID, via ``axis_joints`` in the
    joint config::

        axis_joints:
          - {axis: knee_axis, parent: thigh-1, child: calf-1}

    The pair may have no mate at all -- the case where the constraint was
    forgotten outright, which is what a hand-drawn axis is usually for.
    Deriving the pair from the axis geometry is deliberately not attempted:
    an axis through a clevis passes through fork, pin and fork alike, so the
    geometry does not identify the joint.  That is also why the official
    add-in has the user assign each axis to a joint in a dialog.

    Returns the number of edges overridden.
    """
    axes = list(reference_axes or [])
    if not axes:
        return 0
    alias = {}
    for c in comps:
        alias[c.name] = c.name
        alias[c.link_name] = c.name

    applied, notes = 0, []
    for entry in (assignments or []):
        entry = entry or {}
        name = str(entry.get("axis") or "").strip()
        pa = alias.get(str(entry.get("parent") or "").strip())
        ch = alias.get(str(entry.get("child") or "").strip())
        if not name or pa is None or ch is None:
            notes.append(f"axis_joints entry {entry!r} names an unknown "
                         "axis/parent/child")
            continue
        if pa == ch:
            # a 1-element frozenset is not an edge key: every consumer does
            # `a, b = tuple(key)` and would raise
            notes.append(f"axis_joints entry for {name!r} has the same parent "
                         "and child")
            continue
        line = next((_axis_line(ax) for ax in axes
                     if str(getattr(ax, "name", "")) == name), None)
        if line is None:
            notes.append(f"axis {name!r} is not a reference axis in this "
                         "extract (or its direction is degenerate)")
            continue
        key = frozenset((pa, ch))
        rec = adjacency.setdefault(key, {"types": [], "axis": None,
                                         "mates": []})
        rec["reference_axis"] = {"name": name, "axis": line}
        # a part locked to its sub-assembly only for having no mate now has
        # the joint its author drew: the lock must not compete with it
        for other in [k for k, r in adjacency.items()
                      if r.get("mate_less_lock") and k != key and k & key]:
            del adjacency[other]
        applied += 1
    if applied:
        print(f"      reference axes: {applied} joint(s) taken from "
              "author-drawn CAD reference axes")
    for msg in notes:
        print(f"      WARN: {msg}")
    # an axis nobody claimed is a hint the author left in the CAD: say it is
    # there rather than dropping it silently
    used = {str((e or {}).get("axis") or "").strip()
            for e in (assignments or [])}
    idle = sorted(str(getattr(ax, "name", "?")) for ax in axes
                  if str(getattr(ax, "name", "")) not in used)
    if idle:
        print(f"      note: {len(idle)} CAD reference axis/axes define no "
              "joint; assign one with axis_joints "
              "[{axis: <name>, parent: <part>, child: <part>}]: "
              + ", ".join(repr(x) for x in idle[:6])
              + (" ..." if len(idle) > 6 else ""))
    return applied


def _auto_parent_map(comps, adjacency, base):
    """Spanning forest rooted at base -> (parent_of, edge_info).

    Three-tier BFS.  Tier 0: edges the GLOBAL solve proves rigid (zero
    relative motion in every assembly-wide mode) -- these define the rigid
    groups, so a frame bolted to the base never gets parented through a
    support bearing.  Tier 1: movable edges (the real joints between rigid
    groups); a redundant coaxial bearing of the same physical hinge then
    falls out naturally as a loop closure.  Tier 2: weak edges (alignment
    leftovers, couplings) as a last resort.  On graphs without mate
    geometry every edge is tier 0 and the traversal is the plain sorted
    BFS it always was.

    edge_info[(child,parent)] = {type, axis:(pt,dir)|None, lower, upper}."""
    neighbors = {c.name: [] for c in comps}
    edge = {}
    for key, rec in adjacency.items():
        a, b = tuple(key)
        if a not in neighbors or b not in neighbors:
            continue
        edge[key] = classify_edge_auto(rec)
        neighbors[a].append(b)
        neighbors[b].append(a)
    rigid = _demote_globally_locked(comps, adjacency, edge) or set()
    for key, (kind, axis, _) in edge.items():
        rec = adjacency[key]
        pending = rec.get("assembly_limit")
        if pending and not rec.get("limit_joint") and kind in {"prismatic", "revolute"} and axis is not None:
            _attach_assembly_limit(adjacency, *pending, joint_axis=axis, joint_type=kind)
    # A fixed edge the classifier is CONFIDENT about (a bolted/fastener mount, an
    # explicit weld, a fully-constrained pair) is rigid STRUCTURE even when the
    # global twist solve left it a spurious slide (an unmodelled face contact
    # behind a bolt's concentric).  Treat it as backbone so a bolted sub-frame
    # (e.g. the rail holder on the body) stays grouped with its parent instead of
    # being entered through a joint from the far side.  "under-constrained" stays
    # weak -- that one really is a low-confidence guess.
    for key, (jt, _ax, note) in edge.items():
        if jt == "fixed" and key not in rigid and any(
                s in (note or "") for s in
                ("fastener", "axial slide", "fully constrained",
                 "force_fixed", "welded")):
            rigid.add(key)
    _demote_coaxial_duplicates(edge, adjacency)
    weak = set()
    for key, rec in adjacency.items():
        if key in edge and _edge_is_weak(edge[key], rec.get("types")):
            weak.add(key)
    forced = {key for key, rec in adjacency.items()
              if rec.get("force_fixed") and key in edge}
    # A FIXED edge whose BOTH ends are independently driven (each carries its
    # own movable joint) is a loop closure / alignment tie -- e.g. two motorised
    # mecanum wheels barrel-mated to each other -- never a structural parent.
    # Defer it below everything so each part attaches through its OWN joint and
    # the redundant tie is dropped as a loop closure, instead of one wheel being
    # parented to the other and stealing its motor into its subtree.
    driven = set()
    for key, (jt, ax, _note) in edge.items():
        if jt in _MOVABLE_TYPES and ax is not None:
            driven.update(key)
    # ... but a GLOBALLY-RIGID fixed edge is structure, not a loop closure, even
    # when both ends also carry a movable joint: the bed plate is fixed to the
    # bed carriage while each separately slides, so this edge keeps the two in
    # ONE rigid group instead of being split across the tree.
    loop_closure = {key for key, (jt, _ax, _n) in edge.items()
                    if jt == "fixed" and key not in rigid
                    and all(n in driven for n in key)}
    # Synthetic LOCK edges tie a sub-assembly's grounded children (fixed to its
    # frame) rigidly together.  They carry no mate geometry, so the global twist
    # solve cannot see them as rigid and they fall to the weak tier -- then a
    # grounded part reachable ALSO through a revolute joint (a wheel unit fixed
    # to the movebase frame but spun by its motor) gets attached through the
    # joint, inverting the hierarchy.  Treat a LOCK as the rigid tie it is.
    locked = {key for key, rec in adjacency.items()
              if key in edge and "LOCK" in (rec.get("types") or [])}

    # An author-drawn reference axis is an explicit statement that these two
    # bodies MOVE relative to each other.  Without this the BFS often reaches
    # both ends first through a chain of rigid edges and the authored joint
    # degenerates into a loop closure instead of becoming a tree edge.
    authored = {key for key, rec in adjacency.items()
                if rec.get("reference_axis") and key in edge}

    def tier(key):
        if key in authored:
            return 0
        if key in forced or key in locked:
            return 0
        if key in loop_closure:
            return 3
        if rigid:
            if key in rigid:
                return 0
            return 1 if edge[key][0] in _MOVABLE_TYPES else 2
        return 1 if key in weak else 0

    by_name = {c.name: c for c in comps}

    def dist2(name):
        t = by_name[name].world[:3, 3]
        return float(t @ t)

    visited = {base.name}
    parent_of = {}
    mate_less = set()        # names attached by the no-mate fallback (untrusted)

    def bfs_within(max_tier, roots):
        queue = list(roots)
        while queue:
            cur = queue.pop(0)
            for nb in _pref_sorted(cur, neighbors[cur]):
                if nb not in visited \
                        and tier(frozenset((cur, nb))) <= max_tier:
                    visited.add(nb)
                    parent_of[nb] = cur
                    queue.append(nb)

    def _inst(name):
        return name.rsplit("/", 1)[0] if "/" in name else None

    def _edge_pref(cur, nb):
        """Higher = more natural parent: prefer the SAME expanded
        sub-assembly instance (a bearing inside linkB stays in linkB's
        branch instead of jumping to whatever cross-instance alignment
        happens to sort first), then the mate-richer edge."""
        rec = adjacency.get(frozenset((cur, nb)), {})
        types = rec.get("types") or []
        same = _inst(cur) is not None and _inst(cur) == _inst(nb)
        return (1 if same else 0,
                sum(1 for t in types if t == "CONCENTRIC"),
                len(types))

    def _pref_sorted(cur, nbs):
        # best preference first; alphabetical for ties (deterministic, and
        # matches the old plain-sorted behaviour when no preference applies)
        return sorted(nbs, key=lambda nb: (
            tuple(-x for x in _edge_pref(cur, nb)), nb))

    def _twin_parent_parts(root):
        """Parent PARTS of ``root``'s mated twins (other instances of the same
        part placed through REAL mates) -- the connection(s) the mirror copy can
        reuse."""
        rp = by_name[root].part_path
        if not rp:
            return set()
        out = set()
        for c in comps:
            if (c.name != root and c.part_path == rp
                    and c.name in visited and c.name not in mate_less
                    and c.name in parent_of):
                par = by_name.get(parent_of[c.name])
                if par is not None and par.part_path:
                    out.add(par.part_path)
        return out

    def host_key(name, rpos):
        offset = by_name[name].world[:3, 3] - rpos
        # A fixed edge can still ride a movable ancestor. Prefer a host
        # known to be fixed to the base when the geometry is tied.
        current = name
        # A mate-less link may inherit a movable joint during finalization.
        while current in parent_of and current not in mate_less:
            parent = parent_of[current]
            if tree_edge(current, parent)[0] in _MOVABLE_TYPES:
                break
            current = parent
        return float(np.sum(offset ** 2)), name not in visited, current != base.name, name

    def _twin_host(root, rpos):
        """Mirror/copy rule for a mate-less part: SolidWorks 'Mirror Components'
        and pattern copies carry NO mates, so a mirrored part (e.g. the right
        gripper finger) reaches here with nothing to connect to and the plain
        nearest-component fallback wrongly bolts it to whatever sits closest --
        often a SIBLING copy, not its real mount.  The SAME part is mated on the
        original side, so reuse that: attach ``root`` to the nearest instance of
        a twin's parent PART -- i.e. connect the copy exactly like its mirror
        original.  When the part is used under several different parents (3 arm
        instances on different mounts), disambiguate by geometry: take the
        parent-part whose nearest instance is closest to ``root``.  Commit only
        if that instance is already placed; otherwise (the same-side parent is
        not reached yet) defer, so the rule never crosses sides."""
        parent_parts = _twin_parent_parts(root)
        host = min((c.name for c in comps if c.part_path in parent_parts),
                   key=lambda name: host_key(name, rpos), default=None)
        return host if host in visited else None

    def _depth(name):
        d = 0
        while name in parent_of and d <= len(comps):
            name = parent_of[name]
            d += 1
        return d

    def _twin_depth(root):
        """Depth in the mated (original) tree of ``root``'s shallowest twin --
        how far the limb's anchor is from the base.  Big when ``root`` has no
        mated twin (a true island), so those order by distance instead.  The
        base itself counts (a part whose twin IS the root is the limb anchor)."""
        rp = by_name[root].part_path
        if not rp:
            return 1 << 30
        ds = [_depth(c.name) for c in comps
              if c.name != root and c.part_path == rp
              and c.name in visited and c.name not in mate_less
              and (c.name in parent_of or c.name == base.name)]
        return min(ds) if ds else (1 << 30)

    def tree_edge(child, parent):
        key = frozenset((child, parent))
        jt, ax, note = edge.get(key, ("fixed", None, None))
        limit = adjacency.get(key, {}).get("limit_joint")
        if (by_name[child].is_fastener or by_name[parent].is_fastener) \
                and not (limit and limit.get("declared")):
            return "fixed", None, "fastener welded fixed"
        return jt, ax, note

    while True:
        bfs_within(0, [base.name, *sorted(parent_of)])
        # attach ONE component over the lowest-tier edge available --
        # picking the BEST such edge (instance affinity, mate richness),
        # then resume rigid expansion from it
        attached = False
        for want in (1, 2, 3):
            cands = [(cur, nb) for cur in visited
                     for nb in neighbors[cur]
                     if nb not in visited
                     and tier(frozenset((cur, nb))) <= want]
            if cands:
                cands.sort(key=lambda e: (
                    tuple(-x for x in _edge_pref(*e)), e[0], e[1]))
                cur, nb = cands[0]
                visited.add(nb)
                parent_of[nb] = cur
                attached = True
                break
        if attached:
            continue
        rem = [c.name for c in comps if c.name not in visited]
        if not rem:
            break
        # mate-less / disconnected island.  PREFER the mirror/copy rule: among
        # the unplaced parts attach any whose mated twin's connection can be
        # mirrored NOW (its same-side parent is already placed).  Doing these
        # first lets a whole mirrored limb cascade in tree order -- shoulder
        # before elbow before wrist -- instead of a child being reached before
        # its parent and welding to whatever sits closest.
        mirrorable = [(r, _twin_host(r, by_name[r].world[:3, 3])) for r in rem]
        mirrorable = [(r, h) for r, h in mirrorable if h is not None]
        if mirrorable:
            root, host = min(mirrorable, key=lambda rh: (dist2(rh[0]), rh[0]))
            print(f"      note: '{root}' has no mates; mirroring its mated "
                  f"twin's connection -> '{host}'")
        else:
            # Nothing can mirror yet -> a whole mirrored limb is waiting on its
            # own anchor (the part whose twin sits highest in the original tree,
            # e.g. the one whose twin is the root).  Break the deadlock THERE:
            # attach the leftover with the SHALLOWEST twin nearest-component, so
            # once it lands everything below it mirrors in tree order.  Distance
            # to base breaks ties and orders true islands with no twin.
            # Within an expanded sub-assembly that has no outside mates, start
            # from the child fixed to its frame: hanging the unit from a MOVING
            # child (the arm of a hinge) inverts the joint in the world.
            root = min(rem, key=lambda r: (_twin_depth(r),
                                           not by_name[r].sub_anchor,
                                           dist2(r), r))
            if _twin_depth(root) < (1 << 30):
                rpos = by_name[root].world[:3, 3]
                host = min(visited, key=lambda name: host_key(name, rpos))
                print(f"      note: '{root}' has no usable mates; anchoring "
                      f"its mirrored limb on the nearest component '{host}'")
            else:
                # A true island: no mates and no mated twin, so nothing says it
                # moves with anything.  Weld it to the BASE -- never to whatever
                # sits closest, which may be a moving link (a slider, an arm)
                # the part would then ride along with.
                host = base.name
                print(f"      note: '{root}' has no usable mates; attaching it "
                      f"FIXED to the base '{host}'")
        parent_of[root] = host
        visited.add(root)
        mate_less.add(root)

    edge_info = {}
    for child, parent in parent_of.items():
        # a fastener welds rigidly to its host -- never a hinge, even when it was
        # attached mate-less (nearest/twin) and would otherwise default-then-
        # inherit a movable axis from the mirror fallback below
        jt, ax, note = tree_edge(child, parent)
        rec = adjacency.get(frozenset((child, parent)), {})
        lj = rec.get("limit_joint")
        declared = bool(lj and lj.get("declared"))
        lo, hi = (-0.05, 0.05) if jt == "prismatic" else (-3.141592, 3.141592)
        # a SolidWorks limit mate carries the real axis + travel range; orient it
        # parent -> child so the slider moves the way it does in SolidWorks
        if lj and jt == lj["type"]:
            ax, llo, lhi = _oriented_limit(lj, by_name[child], by_name[parent])
            # a declared joint may leave its range open: keep the default then
            lo = lo if llo is None else llo
            hi = hi if lhi is None else lhi
        edge_info[(child, parent)] = {"type": jt, "axis": ax, "note": note,
                                      "lower": lo, "upper": hi,
                                      "axis_follows_child": bool(
                                          lj and jt == lj["type"]
                                          and lj.get("ref"))}
        reference = rec.get("reference_axis")
        if reference and ax is reference["axis"]:
            edge_info[(child, parent)]["reference_axis"] = reference["name"]
        if declared and lj.get("name"):
            edge_info[(child, parent)]["name"] = safe_name(lj["name"])
        # a declared joint (movable, or welded by declaration) is the source's
        # word: the mirror fallback below must not retype or re-axis it
        if declared or rec.get("declared_note"):
            edge_info[(child, parent)]["declared"] = True
    # mate-less mirror/pattern copies inherit the joint (type + reflected axis)
    # of their mated twin, so the right gripper finger is a revolute like the
    # left one instead of a dead fixed link
    _mirror_axis_fallback(comps, edge_info, inherit_type=True)
    return parent_of, edge_info


_MOVABLE_TYPES = ("revolute", "continuous", "prismatic")


def _oriented_limit(lj, child_comp, parent_comp):
    """(axis, lower, upper) for a limit-mate joint, oriented for the tree CHILD.

    The extracted axis is oriented so the reference component ``lj['ref']``
    (=mate side ``a``) moving +axis GROWS the mate distance, and lower/upper are
    that growing travel.  In the URDF the joint moves the CHILD: if the child IS
    the reference, +axis already grows the distance; if it's the other side, its
    + motion shrinks it, so flip the axis -- then ``joint > 0`` always travels
    toward the maximum, matching the SolidWorks slider."""
    pt, d = lj["axis"]
    d = np.asarray(d, float)
    if lj.get("ref") and child_comp.name != lj["ref"]:
        d = -d
    return (np.asarray(pt, float), d), lj["lower"], lj["upper"]


def apply_declared_joints(comps, adjacency, declared):
    """Write ``GraphState.joints`` into the adjacency so the tree uses them.

    A single-DOF joint becomes the edge's ``limit_joint`` record (the same slot
    a SolidWorks limit mate fills, with ``ref`` = the declared child, so the
    axis flips if the tree roots the pair the other way).  A fixed joint welds
    the edge.  A multi-DOF joint cannot be a URDF joint: it is welded too, and
    the build says so rather than dropping it quietly.

    Returns the number of joints applied."""
    names = {c.name for c in comps}
    n = 0
    for dj in declared:
        label = dj.name or f"{dj.parent}--{dj.child}"
        missing = [x for x in (dj.parent, dj.child) if x not in names]
        if missing:
            print(f"      WARN: declared joint {label!r} names "
                  f"{', '.join(map(repr, missing))}, not in the model; skipped")
            continue
        rec = adjacency.setdefault(frozenset((dj.parent, dj.child)),
                                   {"types": [], "axis": None, "mates": []})
        note = f"declared by {dj.source}" + (
            f" ({dj.source_type})" if dj.source_type else "")
        if dj.type in _MOVABLE_TYPES:
            d = np.asarray(dj.axis_dir, float)
            d = d / np.linalg.norm(d)
            pt = (np.asarray(dj.axis_point, float) if dj.axis_point is not None
                  else next(c for c in comps
                            if c.name == dj.child).world[:3, 3].copy())
            rec.pop("force_fixed", None)
            rec["limit_joint"] = {
                "type": dj.type, "ref": dj.child, "axis": (pt, d),
                "lower": dj.lower, "upper": dj.upper,
                "declared": True, "name": dj.name, "note": note}
        else:
            rec.pop("limit_joint", None)
            rec["force_fixed"] = True
            if dj.type != "fixed":
                print(f"      WARN: declared joint {label!r} is {dj.type}; "
                      "URDF has no such joint, so it is exported FIXED")
            rec["declared_note"] = f"{note}: {dj.type}"
        n += 1
    if n:
        print(f"      declared joints: {n}")
    return n


def _negated_mimic(mimic, follower):
    """``mimic`` for a joint value turned to ``-q``, as
    JointsDoc.reverse_sense rewrites it.

    Parameters
    ----------
    mimic : dict or None
        A row's ``mimic:`` (``multiplier`` / ``offset`` / ``poly``, highest
        power first).
    follower : bool
        Whether the master's value turned (``q_f = f(-q_m)``: the
        multiplier and the odd powers change sign) rather than the joint's
        own (``-q_f = f(q_m)``: every term does).

    Returns
    -------
    dict or None
        A new dict; anything else is returned as given.
    """
    if not isinstance(mimic, dict):
        return mimic
    out = dict(mimic)
    for k in ("multiplier", "offset"):
        if out.get(k) is not None and (k == "multiplier" or not follower):
            out[k] = -out[k]
    poly = out.get("poly")
    if isinstance(poly, list):
        n = len(poly)
        out["poly"] = [-c if not follower or (n - 1 - i) % 2 else c
                       for i, c in enumerate(poly)]
    return out


def _auto_mimic(comps, adjacency, parent_of, edge_info):
    """Couple joints that a RACKPINION/GEAR mate ties to a common component.

    A dual-rack gripper mates BOTH racks to the same pinion; each rack's
    nearest movable tree ancestor is one prismatic jaw joint.  Their absolute
    motions are equal and opposite, so the follower mimics the master with
    multiplier -1 (independent jaws) or -2 (jaw2 is a tree CHILD of jaw1, so
    its joint value is relative to jaw1).  Only prismatic pairs are coupled;
    gear ratios for revolute pairs need tooth/radius data we don't trust yet."""
    link_of = {c.name: c.link_name for c in comps}

    def movable_anchor(name):
        cur = name
        for par in _parent_chain(parent_of, name):
            info = edge_info.get((cur, par))
            if info and info["type"] in _MOVABLE_TYPES:
                return (cur, par)
            cur = par
        return None

    def ancestors(name):
        return _parent_chain(parent_of, name)

    partners = {}
    for key, rec in adjacency.items():
        if not (set(rec.get("types") or []) & _COUPLING_MATES):
            continue
        a, b = tuple(key)
        partners.setdefault(a, set()).add(b)
        partners.setdefault(b, set()).add(a)

    for common, parts in sorted((k, v) for k, v in partners.items()):
        if len(parts) != 2:
            continue
        q1, q2 = sorted(parts)
        j1, j2 = movable_anchor(q1), movable_anchor(q2)
        if not j1 or not j2 or j1 == j2:
            continue
        i1, i2 = edge_info[j1], edge_info[j2]
        if i1["type"] != "prismatic" or i2["type"] != "prismatic":
            continue
        if i1.get("axis") is None or i2.get("axis") is None:
            continue
        a1 = np.asarray(i1["axis"][1], float)
        a2 = np.asarray(i2["axis"][1], float)
        dot = float(a1 @ a2)
        if abs(dot) < 0.999:                  # racks must share the slide axis
            continue
        if j1[0] in ancestors(j2[0]):
            master, follower, mult = j1, j2, -2.0 * dot
        elif j2[0] in ancestors(j1[0]):
            master, follower, mult = j2, j1, -2.0 * dot
        else:
            master, follower, mult = j1, j2, -1.0 * dot
        fi = edge_info[follower]
        if fi.get("mimic"):
            continue
        mname = f"{link_of[master[1]]}__{link_of[master[0]]}"
        fi["mimic"] = {"joint": mname, "multiplier": round(mult, 6),
                       "offset": 0.0}
        # the follower must be able to reach multiplier x the master's whole
        # range, otherwise it clamps mid-stroke and the coupling freezes
        mi = edge_info[master]
        fi["lower"], fi["upper"] = sorted((mult * mi["lower"],
                                           mult * mi["upper"]))
        note = fi.get("note") or "geo:"
        fi["note"] = note + (f"; mimic {mname} x{round(mult, 3)} "
                             f"(dual rack on {link_of.get(common, common)})")


def _circle_isect(c0, r0, c1, r1, branch):
    """One intersection of circles (c0,r0)/(c1,r1) in the plane, or None.

    ``branch`` (+1/-1) picks which of the two; the caller fixes it once to the
    assembled pose so the four-bar tracks the same configuration as it sweeps."""
    d = np.linalg.norm(c1 - c0)
    if d < 1e-12 or d > r0 + r1 or d < abs(r0 - r1):
        return None
    a = (r0 * r0 - r1 * r1 + d * d) / (2 * d)
    h2 = r0 * r0 - a * a
    if h2 < 0:
        return None
    m = c0 + a * (c1 - c0) / d
    perp = np.array([-(c1 - c0)[1], (c1 - c0)[0]]) / d
    return m + branch * np.sqrt(h2) * perp


def _auto_loop_mimic(comps, adjacency, parent_of, edge_info, base):
    """Couple the passive joints of a closed-loop *planar four-bar* to its driver.

    A SolidWorks closed linkage (a needle-holder pantograph, a parallel-jaw
    gripper, ...) is fully constrained: four revolute hinges about parallel axes
    around one loop, so only ONE joint is really free.  The spanning tree keeps
    three of the four hinges as independent revolute joints and drops the fourth
    as a loop closure; with no coupling those three move independently and the
    linkage flies apart.  Detect the four-bar, keep the most crank-like grounded
    hinge as the driver, and ``<mimic>`` the other two tree hinges to it with the
    multiplier read off the linkage geometry.

    The ratio is exact only for a parallelogram, but a general four-bar's
    velocity ratio is near-constant over a wide travel, so a least-squares
    linear fit over a +-25 deg sweep tracks it closely -- far better than the
    frozen/free joints we would emit otherwise."""
    link_of = {c.name: c.link_name for c in comps}

    # rigid groups: union components joined by a FIXED tree edge, so a hinge
    # whose far link is bolted to the base reads as a hinge to GROUND.
    uf = {c.name: c.name for c in comps}

    def find(x):
        while uf[x] != x:
            uf[x] = uf[uf[x]]
            x = uf[x]
        return x

    movable_tree = {}
    for child, par in parent_of.items():
        info = edge_info.get((child, par), {})
        if info.get("type") in _MOVABLE_TYPES and info.get("axis") is not None:
            movable_tree[(child, par)] = info
        else:
            uf[find(child)] = find(par)

    tree_pairs = {frozenset((c, p)) for c, p in parent_of.items()}

    def root_path(n):
        return [n, *_parent_chain(parent_of, n)]

    for key, rec in adjacency.items():
        if key in tree_pairs:
            continue
        jt, ax, _note = classify_edge_auto(rec)
        if jt not in _MOVABLE_TYPES or ax is None:
            continue                          # only a movable loop closure
        a, b = tuple(key)
        if a not in parent_of or b not in parent_of:
            continue
        # fundamental cycle: tree paths to the root, cut at their LCA
        pa, pb = root_path(a), root_path(b)
        sb = set(pb)
        lca = next((x for x in pa if x in sb), None)
        if lca is None:
            continue
        # the loop's GROUND bar is the rigid group where its two branches rejoin
        # the tree toward the root (the LCA) -- NOT necessarily the URDF root, so
        # the four-bar is still found when the part is rooted elsewhere (e.g. at
        # a module-mount connector reached through an extra joint)
        ground = find(lca)
        ring = pa[:pa.index(lca) + 1] + list(reversed(pb[:pb.index(lca)]))
        # the four real hinges around the loop, in ring order
        hinges = []
        for u, v in zip(ring, ring[1:] + ring[:1]):
            if (u, v) in movable_tree:
                info, tedge = movable_tree[(u, v)], (u, v)
            elif (v, u) in movable_tree:
                info, tedge = movable_tree[(v, u)], (v, u)
            elif frozenset((u, v)) == key:
                info, tedge = {"axis": ax}, None      # the dropped closure
            else:
                continue                              # fixed edge -> collapses
            pt, d = info["axis"]
            hinges.append({"pt": np.asarray(pt, float),
                           "d": np.asarray(d, float),
                           "tedge": tedge, "gu": find(u), "gv": find(v)})
        groups = []
        for n in ring:
            g = find(n)
            if not groups or groups[-1] != g:
                groups.append(g)
        if groups and groups[0] == groups[-1]:
            groups.pop()
        # one 1-DOF loop = 4 distinct rigid groups, 4 hinges (3 tree + closure)
        if len(groups) != 4 or len(hinges) != 4:
            continue
        if sum(1 for h in hinges if h["tedge"] is None) != 1:
            continue
        if ground not in groups:
            continue                          # a free-floating loop -- skip
        # all hinge axes must be parallel (a planar single-DOF linkage)
        n_hat = hinges[0]["d"] / (np.linalg.norm(hinges[0]["d"]) or 1.0)
        if any(abs(abs(h["d"] @ n_hat /
                       (np.linalg.norm(h["d"]) or 1.0)) - 1.0) > 1e-3
               for h in hinges):
            continue
        # planar basis perpendicular to the common axis; project pivots to 2D
        e1, e2 = _perp_basis(n_hat)
        for h in hinges:
            h["p2"] = np.array([h["pt"] @ e1, h["pt"] @ e2])
        ground_h = [h for h in hinges if ground in (h["gu"], h["gv"])]
        if len(ground_h) != 2:
            continue                          # ground must be one contiguous bar
        drivers = [h for h in ground_h if h["tedge"] is not None]
        if not drivers:
            continue                          # both ground pivots dropped (rare)

        def depth(h):
            return len(root_path(h["tedge"][0]))

        def moving_group(h):
            return h["gu"] if h["gv"] == ground else h["gv"]

        def moving_bar(h):
            gm = moving_group(h)
            h2 = next((x for x in hinges
                       if x is not h and gm in (x["gu"], x["gv"])), None)
            return (np.linalg.norm(h["p2"] - h2["p2"])
                    if h2 is not None else float("inf"))
        # driver = the most crank-like grounded hinge: the shorter its moving
        # bar, the more it swings per unit linkage travel, so it is the natural
        # input (and the best-conditioned to drive).  Ties by depth then name.
        driver = min(drivers, key=lambda h: (round(moving_bar(h), 9), depth(h),
                                             f"{link_of[h['tedge'][1]]}__"
                                             f"{link_of[h['tedge'][0]]}"))
        other_ground = next(h for h in ground_h if h is not driver)
        g_in = moving_group(driver)
        g_out = moving_group(other_ground)
        g_cpl = next((g for g in groups
                      if g not in (ground, g_in, g_out)), None)
        if g_cpl is None or g_in == g_out:
            continue
        # the two non-ground hinges: one input<->coupler, one coupler<->output
        h_ic = next((h for h in hinges
                     if {h["gu"], h["gv"]} == {g_in, g_cpl}), None)
        h_oc = next((h for h in hinges
                     if {h["gu"], h["gv"]} == {g_out, g_cpl}), None)
        if h_ic is None or h_oc is None:
            continue

        Pd, Pe = driver["p2"], other_ground["p2"]
        Pi, Po = h_ic["p2"], h_oc["p2"]
        L_in = np.linalg.norm(Pi - Pd)
        L_cpl = np.linalg.norm(Po - Pi)
        L_out = np.linalg.norm(Po - Pe)
        if min(L_in, L_cpl, L_out) < 1e-6:
            continue
        phi0 = np.arctan2(*(Pi - Pd)[::-1])
        branch = None
        for br in (+1, -1):
            test = _circle_isect(Pi, L_cpl, Pe, L_out, br)
            if test is not None and np.linalg.norm(test - Po) < 1e-6:
                branch = br
                break
        if branch is None:
            continue

        in0 = np.arctan2((Pi - Pd)[1], (Pi - Pd)[0])
        cpl0 = np.arctan2((Po - Pi)[1], (Po - Pi)[0])
        out0 = np.arctan2((Po - Pe)[1], (Po - Pe)[0])

        def solve(dphi):
            """Group rotations {ground:0, in, coupler, out} at driver += dphi."""
            Pi_ = Pd + L_in * np.array([np.cos(phi0 + dphi),
                                        np.sin(phi0 + dphi)])
            Po_ = _circle_isect(Pi_, L_cpl, Pe, L_out, branch)
            if Po_ is None:
                return None
            d_in = np.arctan2((Pi_ - Pd)[1], (Pi_ - Pd)[0]) - in0
            d_cpl = np.arctan2((Po_ - Pi_)[1], (Po_ - Pi_)[0]) - cpl0
            d_out = np.arctan2((Po_ - Pe)[1], (Po_ - Pe)[0]) - out0
            return {ground: 0.0, g_in: d_in, g_cpl: d_cpl, g_out: d_out}

        def jval(h, dth):
            c, p = h["tedge"]
            s = 1.0 if (h["d"] @ n_hat) >= 0 else -1.0
            return s * (dth[find(c)] - dth[find(p)])

        # The loop itself bounds how far the driver can turn: a non-Grashof
        # four-bar binds at a TOGGLE (coupler & output go collinear) where
        # solve() has no solution.  Walk out from the home pose in each
        # direction until it binds -> the reachable driver arc.  This is the
        # real servo travel; the default +-pi is physically unreachable.
        sdrv = 1.0 if (driver["d"] @ n_hat) >= 0 else -1.0
        followers = [h for h in (h_ic, h_oc, other_ground)
                     if h is not driver and h["tedge"] is not None]
        step = np.radians(0.5)
        d0, d1 = solve(0.0), solve(step)
        if d0 is None or d1 is None or not followers:
            continue

        def frate(da, db):
            return max((abs(jval(f, da) - jval(f, db)) / step
                        for f in followers), default=0.0)
        # near a toggle the follower velocity ratio diverges; bound the usable
        # arc to where it stays well-conditioned (<= 4x the home gearing) so the
        # driver gets a real, drivable limit and the coupling fit stays accurate
        rate_cap = max(4.0 * frate(d1, d0), 3.0)

        def reach(direction):
            prev, d, last = d0, 0.0, 0.0
            while d < np.radians(178):
                d += step
                cur = solve(direction * d)
                if cur is None or frate(cur, prev) > rate_cap:
                    break
                last, prev = direction * d, cur
            return last
        hi_phi, lo_phi = reach(+1), reach(-1)
        # One toggle can be far (the input rocker can swing most of a turn the
        # "long way", which collisions we don't model would block anyway, and
        # over which the linear/cubic coupling is meaningless).  Take the NEAREST
        # toggle on either side and use it symmetrically: a safe arc that clears
        # both locks and keeps the coupling fit accurate.
        # also cap at 60 deg: a change-point linkage (parallelogram) keeps one
        # clean assembly branch only over a limited swing before the circle
        # solve flips to the other branch and the fit would be corrupted; 60 deg
        # is a safe, well-conditioned default (a CAD limit-mate can widen it)
        tight = min(hi_phi, -lo_phi, np.radians(60.0))
        tight -= min(np.radians(3.0), 0.08 * tight)    # margin off the toggle
        if tight < np.radians(1):
            continue                       # locked / degenerate -- not drivable

        mname = (f"{link_of[driver['tedge'][1]]}__"
                 f"{link_of[driver['tedge'][0]]}")
        di = edge_info[driver["tedge"]]
        # driver value q = sdrv * dphi.  Intersect the linkage arc with any
        # existing range (a SolidWorks limit-mate servo stop) so a real, tighter
        # CAD limit still wins.
        geo_lo, geo_hi = -tight, tight
        d_lo = geo_lo if di.get("lower") is None else max(geo_lo, di["lower"])
        d_hi = geo_hi if di.get("upper") is None else min(geo_hi, di["upper"])
        if d_hi - d_lo < np.radians(1):      # CAD limit disjoint -- keep linkage
            d_lo, d_hi = geo_lo, geo_hi
        di["lower"], di["upper"] = round(d_lo, 6), round(d_hi, 6)

        # sample the coupling over the REACHABLE range -> the poly fits the real
        # travel and each follower's limit is its actual swing (not mult*pi)
        qs = np.linspace(d_lo, d_hi, 25)
        dths = [(q, solve(q / sdrv)) for q in qs]
        dths = [(q, d) for q, d in dths if d is not None]
        if len(dths) < 4:
            continue
        qa = np.array([q for q, _ in dths])
        n_set = 0
        for follower in (h_ic, h_oc, other_ground):
            if follower is driver or follower["tedge"] is None:
                continue
            fi = edge_info[follower["tedge"]]
            if fi.get("mimic"):
                continue
            qf = np.array([jval(follower, d) for _, d in dths])
            den = float(qa @ qa)
            if den < 1e-12:
                continue
            mult = float(qa @ qf) / den
            # a cubic captures the four-bar's nonlinearity that the linear URDF
            # <mimic> cannot (a consumer can drive the follower by this poly for
            # an exact loop); highest-degree coeff first, numpy.polyval order
            deg = min(3, len(dths) - 1)
            poly = [round(float(c), 8) for c in np.polyfit(qa, qf, deg)]
            fi["mimic"] = {"joint": mname, "multiplier": round(mult, 6),
                           "offset": 0.0, "poly": poly}
            # the follower's real limit is the span it actually sweeps over the
            # driver's reachable arc
            fi["lower"], fi["upper"] = (round(float(qf.min()), 6),
                                        round(float(qf.max()), 6))
            note = fi.get("note") or "geo:"
            fi["note"] = note + (f"; mimic {mname} x{round(mult, 3)} "
                                 f"(four-bar loop closure)")
            n_set += 1
        if n_set:
            print(f"      four-bar loop: driver {link_of[driver['tedge'][1]]}"
                  f"->{link_of[driver['tedge'][0]]} "
                  f"range [{round(np.degrees(d_lo))},{round(np.degrees(d_hi))}] deg"
                  f", {n_set} mimic follower(s)")


# the name a loop closure gives the model's root link, whatever the URDF
# calls it (``root_link_name:``)
CLOSURE_ROOT_LINK = "base_link"


def loop_closure_link_name(link_name, base_link):
    """The name :attr:`RobotModel.loop_closures` gives a link.

    These are the model's own names, not the URDF's: ``link_names:`` and
    ``root_link_name:`` are applied when the closures are written out
    (:func:`~.export._loop_closures_cfg`).

    Parameters
    ----------
    link_name : str
        The link's name in the model.
    base_link : str
        The model's root link.

    Returns
    -------
    str
        :data:`CLOSURE_ROOT_LINK` for the root, else the sanitised name.
    """
    return (CLOSURE_ROOT_LINK if link_name == base_link
            else safe_name(link_name))


def loop_closure_link_keys(model):
    """``{closure link name: model link name}`` for the links of ``model``.

    The inverse of :func:`loop_closure_link_name` over the model's links.

    Parameters
    ----------
    model : RobotModel

    Returns
    -------
    dict
    """
    keys = {safe_name(c.link_name): c.link_name for c in model.components}
    keys[CLOSURE_ROOT_LINK] = model.base_link
    return keys


def _collect_loop_closures(comps, adjacency, parent_of, edge_info, base):
    """General closed-loop data for the runtime-IK relay.

    For every dropped (non-tree) movable edge -- a loop the spanning tree had to
    cut -- record the two links it rejoined plus the hinge point/axis in
    base_link frame, and split the loop's movable joints into DRIVEN
    (independent) vs SOLVED (dependent).  The relay closes each loop numerically
    with skrobot FK, so NO four-bar-specific geometry is needed here: this works
    for any single-DOF-per-loop linkage (planar or spatial, revolute or
    prismatic).  Returns ``None`` when the assembly has no closed loop.

    Dependents are the loop joints carrying a ``<mimic>`` (the four-bar pass
    already chose those); on a loop the four-bar pass skipped, the joint nearest
    the root drives and the rest are solved."""
    link_of = {c.name: c.link_name for c in comps}
    wb_inv = np.linalg.inv(base.world)        # SW world -> base_link frame

    uf = {c.name: c.name for c in comps}

    def find(x):
        while uf[x] != x:
            uf[x] = uf[uf[x]]
            x = uf[x]
        return x

    movable_tree = {}
    for child, par in parent_of.items():
        info = edge_info.get((child, par), {})
        if info.get("type") in _MOVABLE_TYPES and info.get("axis") is not None:
            movable_tree[(child, par)] = info
        else:
            uf[find(child)] = find(par)
    tree_pairs = {frozenset((c, p)) for c, p in parent_of.items()}

    def root_path(n):
        return [n, *_parent_chain(parent_of, n)]

    def jname(te):                            # model joint name = parent__child
        c, p = te
        return f"{link_of[p]}__{link_of[c]}"

    def lname(comp):
        return "base_link" if comp == base.name else safe_name(link_of[comp])

    closures, dependent = [], set()
    for key, rec in adjacency.items():
        if key in tree_pairs:
            continue
        jt, ax, _n = classify_edge_auto(rec)
        if jt not in _MOVABLE_TYPES or ax is None:
            continue
        a, b = tuple(key)
        if a not in parent_of or b not in parent_of:
            continue
        pa, pb = root_path(a), root_path(b)
        sb = set(pb)
        lca = next((x for x in pa if x in sb), None)
        if lca is None:
            continue
        ring = pa[:pa.index(lca) + 1] + list(reversed(pb[:pb.index(lca)]))
        cyc = []
        for u, v in zip(ring, ring[1:] + ring[:1]):
            if (u, v) in movable_tree:
                cyc.append((u, v))
            elif (v, u) in movable_tree:
                cyc.append((v, u))
        if not cyc:
            continue
        mimic_deps = [te for te in cyc if edge_info[te].get("mimic")]
        if mimic_deps:
            dependent.update(jname(te) for te in mimic_deps)
        else:                                 # general loop: nearest-root drives
            driver = min(cyc, key=lambda te: (len(root_path(te[0])), jname(te)))
            dependent.update(jname(te) for te in cyc if te != driver)
        pt, d = ax
        p_b = (wb_inv @ np.append(np.asarray(pt, float), 1.0))[:3]
        d_b = wb_inv[:3, :3] @ np.asarray(d, float)
        closures.append({"link_a": lname(a), "link_b": lname(b),
                         "point": [round(float(x), 8) for x in p_b],
                         "axis": [round(float(x), 8) for x in d_b]})
    if not closures:
        return None
    movable_all = {jname(te) for te in movable_tree}
    return {"closures": closures, "dependent": sorted(dependent),
            "independent": sorted(movable_all - dependent)}


def _parent_chain(parent_of, name):
    """Ancestors of ``name`` in ``parent_of``, nearest first.

    Raises
    ------
    ValueError
        If the parent pointers loop: walking them would never reach a root.
    """
    out, seen = [], {name}
    while name in parent_of:
        name = parent_of[name]
        if name in seen:
            raise ValueError(
                f"the joint tree has a cycle through {name!r}; check the "
                "parent/child directions in the joint config")
        seen.add(name)
        out.append(name)
    return out


def _planar_mate_axis(rec):
    # A coincident plane pair allows planar motion even when the classifier
    # cannot return a single screw axis for its three-dimensional nullspace.
    for mate in rec.get("mates") or ():
        if mate.get("type") not in ("COINCIDENT", "DISTANCE"):
            continue
        entities = _mate_entities(mate)
        if len(entities) == 2 and all(
            kind == _ET_PLANE and point is not None and normal is not None
            for kind, point, normal in entities
        ):
            _, point, normal = entities[0]
            if abs(float(normal @ entities[1][2])) >= 1.0 - 1e-6:
                return point, normal
    return None


def _row_axis(rec, jtype, child, parent):
    """The axis a joints.yaml row with no ``axis_dir`` gets from its edge.

    Parameters
    ----------
    rec : dict
        The pair's mate edge record.
    jtype : str
        The row's joint type.
    child, parent : Component
        The row's ends.

    Returns
    -------
    tuple or None
        ``(point, direction)`` in the document frame, or None when the
        edge gives no axis.
    """
    lj = rec.get("limit_joint")
    if lj and jtype == lj["type"]:
        # a SolidWorks LimitDistance/LimitAngle mate is authoritative -- use
        # its CAD axis (the joints.yaml the editor rebuilds from stores the
        # TYPE but not the axis, so without this the limit joint silently
        # falls back to the world +Z default), oriented parent -> child
        ax, _lo, _hi = _oriented_limit(lj, child, parent)
        return ax
    ax = rec.get("axis")
    if ax is None and rec.get("mates"):
        # No CONCENTRIC mate axis -- e.g. a MIRRORED part whose hinge is
        # constrained by an ANGLE + coincident-plane mate set rather than
        # a concentric cylinder.  Derive the rotation axis from the full
        # mate geometry (the twist nullspace), the same way the auto
        # classifier does, so the configured revolute keeps its axis
        # instead of silently degrading to fixed.
        try:
            geo = classify_edge_geo(rec["mates"])
        except Exception:
            geo = None
        if geo and geo[1] is not None:
            ax = geo[1]
        elif jtype in _MOVABLE_TYPES:
            # An explicit joint type can use CAD geometry even if the mate
            # itself is locked and the graph has no cached axis.
            locked_axis = _concentric_axis_of(rec, locked=True)
            if locked_axis is not None:
                ax = _concentric_axis_of(rec) or locked_axis
    return ax


def _same_axis(a, b, jtype):
    """Whether two ``(point, direction)`` axes make the same joint.

    The direction must agree in sign (it sets which way the joint value
    runs).  A turning joint's line must also pass through the same place; a
    slide's point is its child frame's origin, so it must be the same point.
    """
    if a is None or b is None:
        return False
    da = np.asarray(a[1], float)
    db = np.asarray(b[1], float)
    na, nb = np.linalg.norm(da), np.linalg.norm(db)
    if na < 1e-12 or nb < 1e-12:
        return False
    da, db = da / na, db / nb
    if float(da @ db) < 1.0 - 1e-6:
        return False
    if a[0] is None or b[0] is None:
        return a[0] is None and b[0] is None
    off = np.asarray(b[0], float) - np.asarray(a[0], float)
    if jtype == "prismatic":
        return float(np.linalg.norm(off)) < 1e-6
    return float(np.linalg.norm(np.cross(off, da))) < 1e-6


def _config_parent_map(comps, adjacency, base, directed):
    """Build parent_of + edge_info from an explicit directed joint list.

    The config defines the kinematic chain.  Axis geometry for a revolute edge
    comes from the config (axis_point/axis_dir) or, failing that, the concentric
    mate between the two components.  Components not mentioned are attached to
    the base with a fixed joint so the URDF stays a connected tree."""
    names = {c.name for c in comps}
    by_name = {c.name: c for c in comps}
    # Resolve bounds before building the configured tree, so a limit can also
    # follow its rigid group when the config uses a different joint endpoint.
    for rec in adjacency.values():
        if rec.get("assembly_limit") and not rec.get("limit_joint"):
            kind, axis, _ = classify_edge_auto(rec)
            if kind == "revolute" and axis is not None:
                _attach_assembly_limit(adjacency, *rec["assembly_limit"], joint_axis=axis,
                                       joint_type=kind)
            if not rec.get("limit_joint"):
                _attach_assembly_limit(adjacency, *rec["assembly_limit"], joint_axis=None)
    parent_of = {}
    edge_info = {}
    for d in directed:
        child, parent = d["child"], d["parent"]
        if child not in names or parent not in names or child == base.name:
            continue
        if child in _parent_chain(parent_of, parent):
            # two entries that resolve to opposite directions between the
            # same components -- e.g. both ends of a sub-assembly kept whole
            # -- would make the parent pointers loop; the first one stands
            print(f"      WARN: joint config '{parent}->{child}' closes a "
                  f"cycle ({child} is already an ancestor of {parent}); "
                  "skipped")
            continue
        rec = adjacency.get(frozenset((child, parent)), {})
        try:
            inferred, inferred_axis, note = classify_edge_auto(rec) if rec else (None, None, None)
        except Exception:
            inferred, inferred_axis, note = None, None, None
        from_cad = d.get("type") == "from_cad"
        jtype = (inferred or "fixed") if from_cad else (d.get("type") or "fixed")
        lj = rec.get("limit_joint")
        ax = None
        if d.get("axis_dir"):
            # explicit direction wins; a point is optional (default: child origin)
            pt = (np.asarray(d["axis_point"], float) if d.get("axis_point")
                  else by_name[child].world[:3, 3].copy())
            ax = (pt, np.asarray(d["axis_dir"], float))
        else:
            ax = _row_axis(rec, jtype, by_name[child], by_name[parent])
            if ax is None and from_cad:
                ax = inferred_axis
        if jtype == "planar":
            if ax is None:
                ax = _planar_mate_axis(rec)
            point, normal = ax if ax is not None else (
                by_name[child].world[:3, 3], np.array([0.0, 0.0, 1.0]))
            normal = np.asarray(normal, float)
            norm = float(np.linalg.norm(normal))
            if normal.shape != (3,) or not np.isfinite(norm) or norm <= 1e-12:
                raise ValueError(f"{parent}->{child}: planar axis_dir needs a finite non-zero 3-vector")
            if point is None:
                point = by_name[child].world[:3, 3]
            ax = (point, normal / norm)
        elif jtype == "floating":
            ax = None
        follows_child = bool(not d.get("axis_dir") and lj
                             and jtype == lj["type"] and lj.get("ref"))
        parent_of[child] = parent
        lo = d.get("lower"); up = d.get("upper")
        limit_source = ("joint config" if lo is not None or up is not None
                        else None)
        # a limit carried here from an excluded part is checked against this
        # joint's axis by _carry_limits, like one from a folded part
        if lj and jtype == lj["type"] and not (lj.get("carried") or lj.get("assembly_datum")):
            _, olo, ohi = _oriented_limit(lj, by_name[child], by_name[parent])
            if lo is None or up is None:
                limit_source = (("joint config + " if limit_source else "")
                                + f"limit mate {lj.get('mate') or ''}".strip())
            lo = olo if lo is None else lo
            up = ohi if up is None else up
        # Carry the classifier's reason through even though the CONFIG decided
        # the type: the editor uses it to flag the joints a human should still
        # look at, and without it a configured build (which is every build once
        # a package has a joints.yaml) reports nothing at all.  Say so when the
        # config disagrees -- that is the user's own decision, not a guess.
        if inferred and inferred != jtype:
            note = ((note + "; ") if note else "") + \
                f"config sets {jtype} (inference said {inferred})"
        edge_info[(child, parent)] = {
            "name": d.get("name"),
            "type": jtype, "axis": ax, "note": note,
            "reference_axis": d.get("reference_axis"),
            "axis_follows_child": follows_child,
            "row": d.get("row"),
            # a point the user wrote is where the frame goes, verbatim
            "axis_point_given": bool(d.get("axis_dir") and d.get("axis_point")),
            "flip_axis": bool(d.get("flip_axis")),
            "limits_given": (d.get("lower") is not None
                             or d.get("upper") is not None),
            "configured_bounds": (d.get("lower") is not None, d.get("upper") is not None),
            "limit_source": limit_source,
            "lower": -3.141592 if lo is None else lo,
            "upper": 3.141592 if up is None else up,
            "mimic": d.get("mimic"),
            "effort": d.get("effort"), "velocity": d.get("velocity"),
            "dynamics": d.get("dynamics"), "safety": d.get("safety"),
            "calibration": d.get("calibration")}
    # Mirror / sibling fallback: a joint whose child got no axis (a SolidWorks
    # mirror-feature copy, or a wheel mated only by coincident planes) inherits
    # its mated twin's axis.  The config already supplies the joint TYPE here, so
    # only the axis is filled (inherit_type left off).
    _mirror_axis_fallback(comps, edge_info)
    # A movable joint the user asked for that STILL has no axis -- no CAD mate
    # (or a fully-constrained DISTANCE-locked one) and no mirror twin -- defaults
    # to world +Z through the child origin, so flipping a joint to prismatic /
    # revolute actually MOVES instead of silently snapping back to fixed.  Point
    # it with axis_dir (e.g. [0,1,0]).  EXCEPT a part whose same-part twin DID
    # resolve an axis: that one was left axis-less on purpose (ambiguous mirror).
    axed_parts = {by_name[ch].part_path
                  for (ch, _pa), info in edge_info.items()
                  if info.get("axis") is not None and by_name.get(ch)
                  and by_name[ch].part_path}
    for (child, parent), info in edge_info.items():
        if info["type"] in _MOVABLE_TYPES and info.get("axis") is None:
            cp = by_name[child].part_path
            if cp and cp in axed_parts:
                continue                      # ambiguous mirror twin -- leave it
            info["axis"] = (by_name[child].world[:3, 3].copy(),
                            np.array([0.0, 0.0, 1.0]))
            info["axis_defaulted"] = True
            print(f"      note: {parent}->{child} {info['type']}: no CAD axis, "
                  f"defaulting to world +Z (set axis_dir to change)")
    # flip_axis: reverse the joint's + direction (the editor's `f`).  Applied
    # to the axis itself, last, so every consumer -- the URDF <axis>, the
    # loop-closure relay -- sees one direction.  Limits and mimic written in
    # the config are already in the flipped sense (the editor converts them
    # when it toggles the flag); travel the build derived itself (a limit
    # mate, the +/-pi default) is converted here.
    for info in edge_info.values():
        if info.get("flip_axis") and info.get("axis") is not None:
            pt, ax_dir = info["axis"]
            info["axis"] = (pt, -np.asarray(ax_dir, float))
            if not info.get("limits_given"):
                info["lower"], info["upper"] = -info["upper"], -info["lower"]
    # anything unlisted rides the configured joint its rigid mates hang it
    # on; the rest is fixed to base
    riders = _unlisted_riders(comps, adjacency, base, parent_of, edge_info)
    if riders:
        print(f"      config: {len(riders)} unlisted part(s) ride a configured "
              "joint through their mates (not fixed to the base)")
    for c in comps:
        if c.name != base.name and c.name not in parent_of:
            parent = riders.get(c.name, base.name)
            parent_of[c.name] = parent
            edge_info[(c.name, parent)] = {"type": "fixed", "axis": None,
                                           "lower": None, "upper": None}
    _carry_limits(adjacency, parent_of, edge_info)
    return parent_of, edge_info


# |cos| between a joint's axis and a limit mate's axis for them to count as
# parallel.  A hand-typed axis_dir has about 6 digits, so allow ~0.8 degrees.
_CARRY_PARALLEL_COS = 0.9999


def _carry_limits(adjacency, parent_of, edge_info):
    """Give configured movable joints the limit mates between their links.

    A limit mate between two components reaches the joint that now joins the
    links holding them: one side was excluded and moved to its rigid host
    (see :func:`_attach_limit_joints`), or was folded by fixed joints into the
    link of a configured joint's parent or child (#72).  The joint takes the
    travel when its type matches and its axis is parallel to the mate's; a
    reversed axis flips the sign.  A joint with limits in the config keeps
    them.  Each movable joint's limit source is logged.
    """
    def link_of(name):
        seen = set()
        while name in parent_of and name not in seen:
            seen.add(name)
            info = edge_info.get((name, parent_of[name]))
            if info is None or info["type"] != "fixed":
                break
            name = parent_of[name]
        return name

    limits = sorted(((tuple(sorted(key)), rec["limit_joint"])
                     for key, rec in adjacency.items()
                     if len(key) == 2 and rec.get("limit_joint")
                     and rec["limit_joint"].get("lower") is not None
                     and rec["limit_joint"].get("upper") is not None),
                    key=lambda kv: kv[0])
    for (child, parent), info in sorted(edge_info.items()):
        if info["type"] not in _MOVABLE_TYPES or info["type"] == "continuous":
            continue
        source = info.get("limit_source")
        given_lo, given_hi = info["configured_bounds"]
        if not source or (source == "joint config" and not (given_lo and given_hi)):
            pl = link_of(parent)
            for pair, lj in limits:
                if source and not lj.get("assembly_datum"):
                    continue
                links = [link_of(x) for x in pair]
                if set(links) != {child, pl} or child == pl:
                    continue
                mate = lj.get("mate") or " <-> ".join(pair)
                if lj["type"] != info["type"]:
                    print(f"      note: {parent}->{child}: limit mate {mate} "
                          f"is {lj['type']}, the joint is {info['type']}; "
                          "not carried")
                    continue
                side = pair[links.index(child)]
                pt, d = lj["axis"]
                d = np.asarray(d, float)
                if lj.get("ref") and side != lj["ref"]:
                    d = -d
                if info.get("axis") is None or info.get("axis_defaulted"):
                    info["axis"] = (np.asarray(pt, float),
                                    -d if info.get("flip_axis") else d)
                    info.pop("axis_defaulted", None)
                ax = np.asarray(info["axis"][1], float)
                na, nd = np.linalg.norm(ax), np.linalg.norm(d)
                cos = float(ax @ d) / (na * nd) if na and nd else 0.0
                if abs(cos) < _CARRY_PARALLEL_COS:
                    print(f"      note: {parent}->{child}: limit mate {mate} "
                          "axis is not parallel to the joint axis; "
                          "not carried")
                    continue
                lo, up = float(lj["lower"]), float(lj["upper"])
                if cos < 0:
                    lo, up = -up, -lo
                if not given_lo:
                    info["lower"] = lo
                if not given_hi:
                    info["upper"] = up
                via = f"; {lj['carried']}" if lj.get("carried") else ""
                info["limit_source"] = (
                    ("joint config + " if source else "") +
                    f"limit mate {mate} carried"
                    f"{' (axis reversed)' if cos < 0 else ''}{via}")
                break
        print(f"      limits {parent}->{child}: {info.get('lower')} .. "
              f"{info.get('upper')} from "
              f"{info.get('limit_source') or 'default range'}")


# Mates that align directions but pin no position, so they cannot carry a part
# (a PARALLEL between a servo case and the bracket on its horn is CAD
# authoring, not a bond).
_ORIENTATION_ONLY_MATES = {"PARALLEL", "PERPENDICULAR", "ANGLE"}

# How far (metres) a concentric mate may sit off a joint axis and still be that
# joint's bearing rather than a bolt circle around it.
_BEARING_RADIAL_TOL = 0.003

# How far (metres) along a hinge's axis, from the axis point it was given, an
# unmated part on that axis is still its pin: a hinge is a few centimetres
# wide, while the axis line runs on through the rest of the robot.
_PIN_REACH = 0.05


def _is_bearing_of(rec, axes, radial_tol=_BEARING_RADIAL_TOL):
    """Does this edge touch only through a configured joint's bearing?

    A bracket bolted to a servo horn often also sits on the boss of the servo
    case on the far side.  That on-axis concentric is the joint itself, not a
    bond, so the bracket must not be read as riding the case through it.

    Parameters
    ----------
    rec : dict
        Adjacency record (world-frame mates).
    axes : list of tuple
        ``(point, direction)`` of every configured revolute joint.
    radial_tol : float
        Maximum distance (metres) of a bearing's concentric from the axis.

    Returns
    -------
    bool
        True when the edge has concentric mates and every one of them is
        coaxial with one configured joint axis.
    """
    conc = []
    for m in rec.get("mates") or []:
        if m.get("type") != "CONCENTRIC":
            continue
        pts, dirs = m.get("points") or [], m.get("dirs") or []
        if not (pts and dirs) or np.linalg.norm(dirs[0]) < 1e-9:
            return False
        conc.append((np.asarray(pts[0], float),
                     np.asarray(dirs[0], float) / np.linalg.norm(dirs[0])))
    if not conc:
        return False
    for pt, d in axes:
        d = np.asarray(d, float) / np.linalg.norm(d)
        pt = np.asarray(pt, float)
        on_axis = True
        for q, e in conc:
            off = q - pt
            if abs(float(d @ e)) < 0.999 or \
                    np.linalg.norm(off - (off @ d) * d) > radial_tol:
                on_axis = False
                break
        if on_axis:
            return True
    return False


def _unlisted_riders(comps, adjacency, base, parent_of, edge_info):
    """Parents for unlisted parts that ride a configured movable joint.

    A config may list only the joints that move -- each servo's case -> horn
    -- and leave the bolted parts out.  Fixing those to the base gives a star:
    the horn turns alone and the leg it carries stays put.  Instead, walk from
    the base through the configured edges and the rigid mate bonds (any mate
    pair except orientation-only ones and the configured joints' own
    bearings); an unlisted part reached only after crossing a configured
    movable joint is fixed to the part it was reached from.  Parts reached
    without crossing one keep the base, as before.

    A part with no mate at all, only fixed in place in its sub-assembly (a
    single LOCK to that sub-assembly's ground, which names the ground, not
    what holds the part), is a hinge's pin when it sits on a configured
    hinge's axis next to the hinge, and rides the hinge's parent side.
    Bearings are never walked: a frame tube that a shaft runs through sits on
    the shaft's axis too and must not turn with it, and the parts of a servo
    modelled as a sub-assembly carry the chain through their own mates.

    Parameters
    ----------
    comps : list of Component
        All components.
    adjacency : dict
        ``frozenset((a, b))`` -> adjacency record.
    base : Component
        The root.
    parent_of : dict
        child -> parent of the configured joints.
    edge_info : dict
        ``(child, parent)`` -> joint info of the configured joints.

    Returns
    -------
    dict
        unlisted component name -> its new parent.
    """
    names = {c.name for c in comps}
    kids = {}
    for child, parent in parent_of.items():
        kids.setdefault(parent, []).append(child)
    axes = [info["axis"] for info in edge_info.values()
            if info["type"] in ("revolute", "continuous")
            and info.get("axis") is not None]
    listed = {frozenset(k) for k in edge_info}
    by_name = {c.name: c for c in comps}
    hinges = [(parent, info["axis"]) for (_child, parent), info
              in sorted(edge_info.items())
              if info["type"] in ("revolute", "continuous")
              and info.get("axis") is not None]

    def hinge_of(name):
        """The parent of the configured hinge whose axis ``name`` sits on."""
        if name in parent_of or name == base.name:
            return None
        p = by_name[name].world[:3, 3]
        for parent, (q, d) in hinges:
            d = np.asarray(d, float) / np.linalg.norm(d)
            v = p - np.asarray(q, float)
            along = float(v @ d)
            if (abs(along) <= _PIN_REACH
                    and np.linalg.norm(v - along * d) <= _BEARING_RADIAL_TOL):
                return parent
        return None

    # a part held by nothing but one LOCK to its sub-assembly's ground (the
    # ground is LOCKed to every other fixed part, so it never qualifies)
    holds = {}
    for key, rec in adjacency.items():
        if len(key) != 2 or not key <= names:
            continue
        lock = set(rec.get("types") or []) == {"LOCK"}
        for n in key:
            holds.setdefault(n, []).append(lock)
    pins = {}
    for n, kinds in holds.items():
        if kinds == [True]:
            parent = hinge_of(n)
            if parent is not None:
                pins[n] = parent
    bonds = {}
    for key, rec in adjacency.items():
        if len(key) != 2 or key in listed or not key <= names:
            continue
        if key & pins.keys():
            continue
        positional = [t for t in rec.get("types") or []
                      if t not in _ORIENTATION_ONLY_MATES
                      and t not in _COUPLING_MATES]
        if not rec.get("fastener"):
            if not positional or _is_bearing_of(rec, axes):
                continue
        a, b = sorted(key)
        bonds.setdefault(a, []).append(b)
        bonds.setdefault(b, []).append(a)

    seen = {base.name, *pins}
    rides = {base.name: False}
    found = {}

    def walk(queue):
        while queue:
            u = queue.pop(0)
            for c in sorted(kids.get(u, ())):
                if c in seen:
                    continue
                seen.add(c)
                info = edge_info.get((c, u)) or {}
                rides[c] = rides[u] or info.get("type") != "fixed"
                queue.append(c)
            for m in sorted(bonds.get(u, ())):
                if m in seen or m in parent_of or m == base.name:
                    continue
                seen.add(m)
                rides[m] = rides[u]
                if rides[m]:
                    found[m] = u
                queue.append(m)

    walk([base.name])
    # a configured joint whose parent the base does not reach still carries
    # what its child holds
    for root in sorted(n for n in names
                       if n != base.name and n not in parent_of):
        if root not in seen:
            seen.add(root)
            rides[root] = False
            walk([root])
    # a pin rides its hinge's parent side
    for n, parent in sorted(pins.items()):
        if rides.get(parent):
            found[n] = parent
    return found


_VALID_UP_AXES = ("y", "z")


def _up_axis_matrix(up_axis):
    return rpy2homogeneous(-np.pi / 2, 0, 0) if up_axis == "z" else np.eye(4)


def _root_axis_mapping(cad_from_root):
    """Describe the URDF axes in assembly coordinates."""
    def direction(column):
        index = int(np.argmax(np.abs(column)))
        if np.allclose(np.abs(column), np.eye(3)[index], atol=1e-10):
            return f"{'+' if column[index] > 0 else '-'}{'XYZ'[index]}"
        return "(" + ", ".join(f"{value:+.6g}" for value in column) + ")"

    return ", ".join(f"{axis} = CAD {direction(cad_from_root[:3, i])}"
                     for i, axis in enumerate("XYZ"))


def _root_anchor(base, up_axis, root_rpy, root_xyz, root_z_offset):
    """Place the root at the component origin with assembly-aligned axes."""
    anchor = _up_axis_matrix(up_axis)
    anchor[:3, 3] = base.world[:3, 3]
    if root_rpy:
        anchor = anchor @ rpy2homogeneous(*root_rpy)
    if root_xyz:
        shift = np.eye(4)
        shift[:3, 3] = np.asarray(root_xyz, float)
        anchor = anchor @ shift
    if root_z_offset:
        shift = np.eye(4)
        shift[2, 3] = root_z_offset
        anchor = anchor @ shift
    return anchor


def _finalize_tree(comps, adjacency, base, parent_of, edge_info, base_anchor,
                   anchor_frames, anchors_out):
    """Compute anchors, visual origins and Joint objects from a parent map.

    ``anchors_out`` -- if given -- is updated with the ``{component name: 4x4}``
    anchor frames, the frames every URDF origin on this tree is expressed in
    (callers that place extra frames, e.g. CAD coordinate systems, need them)."""
    by_name = {c.name: c for c in comps}

    # Revolute links anchor a world-aligned frame on the rotation axis.
    # Everything else anchors its own component frame by default.
    anchor = {base.name: base_anchor}
    for child, parent in parent_of.items():
        info = edge_info.get((child, parent), {"type": "fixed", "axis": None})
        if child in anchor_frames:
            anchor[child] = np.asarray(anchor_frames[child], float).copy()
            continue
        if info["type"] in (*_MOVABLE_TYPES, "planar") \
                and info.get("axis") is not None:
            pt, d = info["axis"]
            # The SolidWorks concentric-mate axis point (verified to match SW
            # exactly), only slid ALONG the axis onto the contact plane when
            # a perpendicular coincident mate gives one.  Not projected onto
            # the part origin -- that is misleading for parts whose origin is
            # off their geometry.  An axis_point from the joint config is
            # used as written.
            if (info["type"] in ("revolute", "continuous")
                    and not info.get("axis_point_given")):
                pt = _contact_point_on_axis(
                    adjacency.get(frozenset((child, parent)), {}), pt, d)
            anchor[child] = rotation_translation2matrix(
                np.eye(3), np.asarray(pt, float))
        else:
            anchor[child] = by_name[child].world.copy()

    if anchors_out is not None:
        anchors_out.update(anchor)

    for c in comps:
        rel = matrix_relative(anchor[c.name], c.world)
        c.visual_xyz, c.visual_rpy = matrix_to_xyz_rpy(rel)

    joints = []
    for child, parent in parent_of.items():
        ch = by_name[child]; pa = by_name[parent]
        rel = matrix_relative(anchor[parent], anchor[child])
        xyz, rpy = matrix_to_xyz_rpy(rel)
        info = edge_info.get((child, parent), {"type": "fixed", "axis": None})
        rec = adjacency.get(frozenset((child, parent)), {})
        jtype = info["type"]
        axis = lower = upper = sw_pt = sw_dir = None
        axis_for_config = False
        if jtype in (*_MOVABLE_TYPES, "planar"):
            if info.get("axis") is None:
                print(f"      WARN: {jtype} {pa.link_name}->{ch.link_name} "
                      f"has no axis; using fixed")
                jtype = "fixed"
            else:
                # an axis the pair's own edge would not give back (a
                # closed-loop slide, a sign the inference flipped): the
                # joints.yaml template must carry it, or reading it back
                # loses or turns the joint
                axis_for_config = not _same_axis(
                    _row_axis(rec, jtype, ch, pa), info["axis"], jtype)
                pt, d = info["axis"]
                d = np.asarray(d, float)
                sw_dir = [round(float(x), 8) for x in d]
                # URDF expresses <axis> in the CHILD (joint) frame.  With the
                # world-aligned anchors that is the document frame verbatim,
                # but an authored CoordSys anchor is rotated -- map into it.
                d_local = anchor[child][:3, :3].T @ d
                axis = [round(float(x), 8) for x in d_local]
                if jtype != "planar":
                    lower = info.get("lower"); upper = info.get("upper")
                sw_pt = [round(float(x), 8) for x in np.asarray(pt, float)]
        if jtype == "fixed":
            # write the WOULD-BE axis (best concentric/mate line) even for
            # fixed joints: URDF consumers ignore <axis> on fixed, but the
            # web editor uses it to show a ghost axis on hover, so "this
            # could rotate here if you un-fix it" stays visible
            cand = info.get("axis") or rec.get("axis")
            if cand is None:
                for g in rec.get("mates") or []:
                    if g.get("dirs"):
                        cand = (None, g["dirs"][0])
                        break
            if cand is not None and cand[1] is not None:
                d = np.asarray(cand[1], float)
                n = float(np.linalg.norm(d))
                if n > 1e-9:
                    # joint axes are expressed in the CHILD anchor frame
                    d_local = anchor[child][:3, :3].T @ (d / n)
                    axis = [round(float(x), 8) for x in d_local]
        # physics sub-elements are meaningful only on movable joints; a joint
        # the config pinned to fixed drops them (URDF ignores them there anyway)
        movable = jtype in ("revolute", "continuous", "prismatic")
        joint_name = info.get("name") or f"{pa.link_name}__{ch.link_name}"
        joints.append(Joint(
            name=joint_name,
            parent=pa.link_name, child=ch.link_name, jtype=jtype,
            xyz=xyz, rpy=rpy, axis=axis, lower=lower, upper=upper,
            effort=info.get("effort") if movable else None,
            velocity=info.get("velocity") if movable else None,
            dynamics=info.get("dynamics") if movable else None,
            safety=info.get("safety") if movable else None,
            calibration=info.get("calibration") if movable else None,
            mate_types=rec.get("types", []),
            mimic=info.get("mimic") if jtype not in ("planar", "floating") else None,
            sw_axis_point=sw_pt, sw_axis_dir=sw_dir,
            axis_follows_child=bool(info.get("axis_follows_child")),
            row=info.get("row"),
            axis_for_config=axis_for_config,
            config_axis_point=([round(float(x), 9)
                                for x in anchor[child][:3, 3]]
                               if axis_for_config else None),
            geo_note=info.get("note"),
            reference_axis=info.get("reference_axis") if movable else None))
    return joints


def build_tree(comps, adjacency, base, directed=None, root_rpy=None,
               root_z_offset=0.0, root_xyz=None, closures_out=None,
               anchor_frames=None, anchors_out=None, up_axis="y", rigid=False):
    anchor_frames = anchor_frames or {}
    base_anchor = anchor_frames.get(base.name)
    if base_anchor is None:
        base_anchor = _root_anchor(base, up_axis, root_rpy, root_xyz, root_z_offset)
    if directed:
        parent_of, edge_info = _config_parent_map(comps, adjacency, base,
                                                  directed)
    else:
        parent_of, edge_info = _auto_parent_map(comps, adjacency, base)
        if not rigid:
            _auto_mimic(comps, adjacency, parent_of, edge_info)
            _auto_loop_mimic(comps, adjacency, parent_of, edge_info, base)
    if rigid:
        # Keep the tree's links and authored topology, welded at the saved poses.
        for info in edge_info.values():
            info.update(type="fixed", mimic=None, note="top-level assembly solved as rigid")
    # The relay receives its closure geometry in the exported root frame.
    if closures_out is not None and not rigid:
        saved = base.world
        try:
            base.world = base_anchor
            lc = _collect_loop_closures(comps, adjacency, parent_of,
                                        edge_info, base)
        finally:
            base.world = saved
        if lc:
            closures_out.append(lc)
    return _finalize_tree(comps, adjacency, base, parent_of, edge_info,
                          base_anchor, anchor_frames, anchors_out)


# ====================================================================
# Extraction (SolidWorks, slow) <-> serializable GraphState
# ====================================================================

def extract_graph(doc, robot_name, source_assembly, progress=None,
                  part_coordinate_systems_out=None,
                  part_frames_scanned=None,
                  part_reference_axes_out=None, part_sw2urdf_out=None,
                  cad_sources=None):
    """SolidWorks -> internal (comps, adjacency, ground).

    Extracts ALL (non-suppressed) components and their mate graph.  Exclusion
    of parts is a BUILD-time decision, so nothing is excluded here.  Mesh files
    are filled in later (by mesh.export_meshes) before serializing.
    ``progress(link_name)`` is forwarded per component (see
    :func:`extract_components`), as are ``part_coordinate_systems_out``,
    ``part_frames_scanned`` and ``part_reference_axes_out``."""
    comps = extract_components(
        doc, progress=progress,
        part_coordinate_systems_out=part_coordinate_systems_out,
        part_frames_scanned=part_frames_scanned,
        part_reference_axes_out=part_reference_axes_out,
        part_sw2urdf_out=part_sw2urdf_out, cad_sources=cad_sources)
    # DOF-folder mode: if the top assembly marks its real joints in a 'dof' mate
    # folder, switch on the whitelist for this whole extraction (top + subgraphs).
    global _DOF_ACTIVE
    _DOF_ACTIVE, _ = read_dof_edges(doc, {c.name for c in comps})
    if _DOF_ACTIVE:
        print(f"      DOF-folder mode ON (mate folder '{DOF_FOLDER_NAME}'): only "
              f"its mates become joints; everything else is welded fixed")
    adjacency, ground = build_mate_graph(doc, comps)
    mated = set()
    for key in adjacency:
        mated.update(key)
    for c in comps:
        if c.name not in mated and c.name not in ground:
            print(f"      WARN: '{c.name}' has NO mates in the top-level "
                  f"assembly -- the build welds it FIXED to the base unless "
                  f"it is a mirror/pattern copy of a mated part "
                  f"(check for suppressed/lightweight mates)")
    _warn_unsolved_mates(comps, adjacency)
    return comps, adjacency, ground


def _document_features(doc):
    """Return every feature owned by ``doc``, with a legacy fallback.

    ``FeatureManager.GetFeatures(False)`` is also what the official
    SolidWorks URDF Exporter uses to populate its reference-geometry lists.  A
    few test doubles and older COM wrappers do not expose FeatureManager, so
    retain the top-level linked-list traversal as a fallback.
    """
    manager = as_iface(safe_prop(doc, "FeatureManager"), "IFeatureManager")
    features = safe_call(manager, "GetFeatures", False) if manager else None
    if features is not None:
        return [as_iface(feature, "IFeature") for feature in list(features)]

    out = []
    feat = safe_call(doc, "FirstFeature")
    guard = 0
    while feat is not None and guard < 100000:
        guard += 1
        fi = as_iface(feat, "IFeature")
        out.append(fi)
        feat = safe_call(fi, "GetNextFeature")
    return out


def _sw2urdf_attribute_string(attribute, parameter_name):
    """String value of one attribute parameter, or None."""
    parameter_obj = safe_call(attribute, "GetParameter", parameter_name)
    parameter = as_iface(parameter_obj, "IParameter")
    value = safe_call(parameter, "GetStringValue")
    if isinstance(value, (tuple, list)):
        value = next((x for x in value if x), None)
    if value is None:
        return None
    try:
        return str(value)
    except Exception:
        return None


def _sw2urdf_attribute_payload_xml(attribute):
    """Best-effort extraction of the SW2URDF attribute payload XML."""
    return _sw2urdf_attribute_string(attribute, "data")


def _version_key(text):
    """Sort key for a dotted version string; unreadable versions sort first."""
    try:
        return tuple(int(part) for part in str(text).strip().split("."))
    except ValueError:
        return ()


# The SW2URDF attribute names, in the order the add-in looks them up
# (ConfigurationSerialization.cs).
_SW2URDF_ATTRIBUTE_NAMES = (
    "URDF Export Configuration (v1.4)",
    "URDF Export Configuration (v1.3)",
    "URDF Export Configuration",
)


def _active_configuration_name(doc):
    manager = safe_prop(doc, "ConfigurationManager")
    return safe_prop(safe_prop(manager, "ActiveConfiguration"), "Name")


def _find_sw2urdf_attribute(doc, features, *, configuration=None):
    """Prefer the requested configuration's folder entry, then shared attributes."""
    scoped_features = []
    attribute_features = []
    for fi in features:
        kind = safe_call(fi, "GetTypeName2")
        if kind == "Attribute":
            attribute_features.append(fi)
        elif kind == "FtrFolder" and safe_prop(fi, "Name") == _SW2URDF_ATTRIBUTE_NAMES[-1]:
            folder = as_iface(safe_call(fi, "GetSpecificFeature2"), "IFeatureFolder")
            for feature in safe_call(folder, "GetFeatures") or ():
                child = as_iface(feature, "IFeature")
                if safe_call(child, "GetTypeName2") == "Attribute":
                    scoped_features.append(child)

    scoped_ids = set()
    if scoped_features:
        if not configuration:
            configuration = _active_configuration_name(doc)
        for fi in scoped_features:
            feature_id = safe_call(fi, "GetID")
            if feature_id is not None:
                scoped_ids.add(feature_id)
            attribute = as_iface(safe_call(fi, "GetSpecificFeature2"), "IAttribute")
            if configuration and safe_call(attribute, "GetName") == configuration:
                marker, payload = _find_sw2urdf_attribute_by_parameters([attribute])
                if payload:
                    return marker, payload

    found = {}
    unnamed = []
    for fi in attribute_features:
        attribute = as_iface(
            safe_call(fi, "GetSpecificFeature2"), "IAttribute")
        name = str(safe_call(attribute, "GetName") or "")
        if name in _SW2URDF_ATTRIBUTE_NAMES:
            found.setdefault(name, attribute)
        elif not scoped_features or (
                safe_call(fi, "GetID") not in scoped_ids and fi not in scoped_features):
            # Only shared attributes are eligible for the parameter fallback.
            # The flat scan can return separate wrappers for folder members.
            unnamed.append(attribute)
    for name in _SW2URDF_ATTRIBUTE_NAMES:
        if name in found:
            payload = _sw2urdf_attribute_payload_xml(found[name])
            if payload is None:
                print("      WARN: SW2URDF marker found but attribute payload "
                      "could not be read")
            return name, payload
    return _find_sw2urdf_attribute_by_parameters(unnamed)


def _find_sw2urdf_attribute_by_parameters(attributes):
    """Fallback for an add-in attribute whose own name is generic.

    An assembly saved by the add-in can keep the configuration in an
    attribute named ``Default``; only its feature-tree folder carries the
    configuration name.  Such an attribute is recognised by the parameters
    the add-in writes: ``data`` and ``exporterVersion``.  The highest
    ``exporterVersion`` wins, and the marker is the name the add-in would
    have given that version.
    """
    best = None
    for attribute in attributes:
        version = _sw2urdf_attribute_string(attribute, "exporterVersion")
        if version is None:
            continue
        payload = _sw2urdf_attribute_payload_xml(attribute)
        if not payload:
            continue
        key = _version_key(version)
        if best is None or key > best[0]:
            best = (key, version.strip(), payload)
    if best is None:
        return None, None
    _key, version, payload = best
    marker = f"URDF Export Configuration (v{version})"
    if marker not in _SW2URDF_ATTRIBUTE_NAMES:
        marker = _SW2URDF_ATTRIBUTE_NAMES[-1]
    return marker, payload


def extract_sw2urdf_attribute(doc, *, configuration=None):
    """Return ``(marker, payload_xml)`` for the SW2URDF attribute feature.

    ``(None, None)`` when the document carries no ``URDF Export
    Configuration`` attribute.  Kept separate from the frame readers so the
    frame-refresh path can update the marker without going through them.
    Supply the referenced configuration when reading a sub-assembly instance.
    """
    return _find_sw2urdf_attribute(doc, _document_features(doc), configuration=configuration)


def resolve_sw2urdf_pids(doc, payload_xml):
    """{stored PID name: current component Name2} for the SW2URDF payload.

    The add-in finds a link's components by persistent ID, which survives a
    rename or a component replaced in place; the name recorded inside the ID
    does not.  Each ID is resolved here through SolidWorks, as the add-in
    does, so the build can match the component the ID means now.  An ID
    SolidWorks cannot resolve is left out (the stored name is used, and the
    build says when that fails).
    """
    if not payload_xml:
        return {}
    import pythoncom
    import win32com.client.dynamic
    from win32com.client import VARIANT

    from .sw2urdf_import import component_pid_blobs

    # Late-bound on purpose: the typed IModelDocExtension wrapper turns the
    # out ErrorCode into a return value and rejects the by-reference VARIANT
    # the late-bound call needs ("Parameter not optional" without it).
    extension = safe_prop(doc, "Extension")
    if extension is None:
        return {}
    ole = getattr(extension, "_oleobj_", None)
    if ole is not None:
        extension = win32com.client.dynamic.Dispatch(ole)
    out = {}
    unresolved = 0
    failure = None
    for raw, names in component_pid_blobs(payload_xml):
        if not names:
            continue
        err = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
        try:
            obj = extension.GetObjectByPersistReference3(
                VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_UI1, raw), err)
        except Exception as exc:
            obj = None
            failure = failure or exc
        current = safe_prop(obj, "Name2") if obj is not None else None
        if not current:
            unresolved += 1
            continue
        for name in names:
            out[name] = str(current)
    renamed = sorted((k, v) for k, v in out.items()
                     if k.split("@", 1)[0] != v.split("/", 1)[0])
    if renamed:
        print(f"      SW2URDF: {len(renamed)} component(s) renamed or replaced "
              "since the configuration was saved: "
              + ", ".join(f"{k.split('@', 1)[0]} -> {v}" for k, v in renamed[:8])
              + (" ..." if len(renamed) > 8 else ""))
    if unresolved:
        print(f"      WARN: SW2URDF: {unresolved} component ID(s) in the "
              "configuration resolve to no component; their stored names "
              "are used" + (f" (SolidWorks: {failure!r})" if failure else ""))
    return out


def extract_reference_geometry(doc):
    """Return reference geometry and SW2URDF marker data in one feature walk.

    Returns
    -------
    tuple
        ``(coordinate_systems, reference_axes, sw2urdf_marker,
        sw2urdf_config_xml)``.
    """
    coordinate_systems = []
    reference_axes = []
    features = _document_features(doc)
    sw2urdf_marker, sw2urdf_config_xml = _find_sw2urdf_attribute(doc, features)

    extension = as_iface(
        safe_prop(doc, "Extension"), "IModelDocExtension")
    for fi in features:
        name = str(safe_prop(fi, "Name") or "")
        kind = safe_call(fi, "GetTypeName2")
        if kind == "CoordSys":
            data = None
            accessed = False
            try:
                transform = safe_call(
                    extension, "GetCoordinateSystemTransformByName", name)
                data = as_iface(safe_call(fi, "GetDefinition"),
                                "ICoordinateSystemFeatureData")
                if data is not None:
                    # SolidWorks' examples access the feature selections before
                    # reading Transform (and OriginEntity needs them too).  Some
                    # releases return the transform without this call, but use
                    # the documented path here.
                    accessed = bool(safe_call(
                        data, "AccessSelections", doc, None))
                if transform is None and data is not None:
                    transform = safe_prop(data, "Transform")
                if transform is None:
                    raise ValueError("coordinate system has no Transform")
                document_from_frame = transform_to_matrix(transform.ArrayData)
                coordinate_systems.append(CoordinateSystemState(
                    name=name,
                    document_from_frame=[
                        float(x) for x in document_from_frame.flatten()
                    ],
                    owner_component=(_coordsys_owner_component(data, doc)
                                     if accessed else None)))
            except Exception as e:
                print(f"      WARN: coordinate system {name!r} could not be "
                      f"read: {e!r}")
            finally:
                if accessed:
                    safe_call(data, "ReleaseSelectionAccess")
        elif kind == "RefAxis":
            try:
                axis = as_iface(safe_call(fi, "GetSpecificFeature2"), "IRefAxis")
                params = np.asarray(
                    list(safe_call(axis, "GetRefAxisParams") or []), float)
                if params.size < 6:
                    raise ValueError("reference axis has no start/end points")
                start = params[:3]
                end = params[3:6]
                direction = start - end
                norm = float(np.linalg.norm(direction))
                if norm <= 1e-12:
                    raise ValueError("reference axis direction is degenerate")
                reference_axes.append(ReferenceAxisState(
                    name=name,
                    document_point=[float(x) for x in start],
                    document_direction=[float(x) for x in direction / norm],
                ))
            except Exception as e:
                print(f"      WARN: reference axis {name!r} could not be "
                      f"read: {e!r}")

    if coordinate_systems:
        print("      coordinate systems: " +
              ", ".join(repr(c.name) for c in coordinate_systems))
    if reference_axes:
        print("      reference axes: " +
              ", ".join(repr(axis.name) for axis in reference_axes))
    if sw2urdf_marker is not None:
        print(f"      SW2URDF marker: {sw2urdf_marker!r}")
    return (coordinate_systems, reference_axes,
            sw2urdf_marker, sw2urdf_config_xml)


def _coordsys_owner_component(data, doc):
    """Name2 of the component the coordinate system's ORIGIN selection belongs
    to, or None.

    In an assembly a coordinate system is normally built on a component's
    vertex/edge, and ``IEntity.GetComponent`` names that component -- which is
    the link the frame is meant to travel with.  A frame built on the
    assembly's own origin/planes has no owning component (returns None), and so
    does every frame in a part document (the part itself is the owner).
    Requires ``AccessSelections`` to have been called on ``data`` already.
    """
    try:
        entity = safe_prop(data, "OriginEntity")
        if entity is None:
            return None
        comp = safe_call(as_iface(entity, "IEntity"), "GetComponent")
        if comp is None:
            return None
        name = safe_prop(as_iface(comp, "IComponent2"), "Name2")
        return str(name) if name else None
    except Exception as e:
        print(f"      WARN: coordinate system owner lookup failed: {e!r}")
        return None


def extract_coordinate_systems(doc, owners=False):
    """Return named ``CoordSys`` features in the owning document frame.

    Use the same ``GetCoordinateSystemTransformByName`` result as the official
    SolidWorks URDF Exporter and store it in the same column-vector convention
    as ``ComponentState.world``.  Keeping both sources in one CAD-frame
    convention lets the existing root-relative transform path handle them.

    ``ICoordinateSystemFeatureData.Transform`` is retained as a fallback for
    COM wrappers that do not expose ``IModelDocExtension``.

    ``owners=True`` (ASSEMBLY documents only) additionally records WHICH
    component each frame's origin was built on -- the link an assembly-level
    frame belongs to (see :func:`_coordsys_owner_component`).  It costs an
    ``AccessSelections`` round trip per frame, so the transform-only fast path
    stays the default: in a PART document the part itself is the owner, and
    there is nothing to look up.
    """
    out = []
    extension = as_iface(
        safe_prop(doc, "Extension"), "IModelDocExtension")
    for fi in _document_features(doc):
        if safe_call(fi, "GetTypeName2") == "CoordSys":
            frame = _coordinate_system_state(fi, doc, extension, owners)
            if frame is not None:
                out.append(frame)
    if out:
        print("      coordinate systems: " +
              ", ".join(repr(c.name) for c in out))
    return out


def _coordinate_system_state(fi, doc, extension, owners=False):
    """One ``CoordSys`` feature -> :class:`CoordinateSystemState`, or None
    (with a warning) when it cannot be read.  See
    :func:`extract_coordinate_systems`."""
    name = safe_prop(fi, "Name") or ""
    data = None
    accessed = False
    try:
        transform = safe_call(
            extension, "GetCoordinateSystemTransformByName", name)
        if transform is None or owners:
            data = as_iface(safe_call(fi, "GetDefinition"),
                            "ICoordinateSystemFeatureData")
            # SolidWorks' examples access the feature selections before
            # reading Transform (and OriginEntity needs them too).  Some
            # releases return the transform without this call, but use
            # the documented path here.
            accessed = bool(safe_call(
                data, "AccessSelections", doc, None))
        if transform is None and data is not None:
            transform = safe_prop(data, "Transform")
        if transform is None:
            raise ValueError("coordinate system has no Transform")
        document_from_frame = transform_to_matrix(transform.ArrayData)
        return CoordinateSystemState(
            name=str(name),
            document_from_frame=[
                float(x) for x in document_from_frame.flatten()
            ],
            owner_component=(_coordsys_owner_component(data, doc)
                             if accessed else None))
    except Exception as e:
        print(f"      WARN: coordinate system {name!r} could not be "
              f"read: {e!r}")
        return None
    finally:
        if accessed:
            safe_call(data, "ReleaseSelectionAccess")


def extract_reference_axes(doc):
    """Return named top-level ``RefAxis`` features in the document frame.

    ``IRefAxis.GetRefAxisParams`` returns ``start + end``.  The official
    SolidWorks URDF Exporter computes ``start - end`` before localizing the
    vector into the selected reference coordinate system, so preserve that
    direction convention for compatible collapsed-joint output.
    """
    out = []
    for fi in _document_features(doc):
        if safe_call(fi, "GetTypeName2") != "RefAxis":
            continue
        axis = _reference_axis_state(fi)
        if axis is not None:
            out.append(axis)
    if out:
        print("      reference axes: " +
              ", ".join(repr(axis.name) for axis in out))
    return out


def _reference_axis_state(fi):
    """One ``RefAxis`` feature -> :class:`ReferenceAxisState`, or None (with
    a warning) when it cannot be read.  See :func:`extract_reference_axes`."""
    name = str(safe_prop(fi, "Name") or "")
    try:
        axis = as_iface(safe_call(fi, "GetSpecificFeature2"), "IRefAxis")
        params = np.asarray(
            list(safe_call(axis, "GetRefAxisParams") or []), float)
        if params.size < 6:
            raise ValueError("reference axis has no start/end points")
        start = params[:3]
        end = params[3:6]
        direction = start - end
        norm = float(np.linalg.norm(direction))
        if norm <= 1e-12:
            raise ValueError("reference axis direction is degenerate")
        return ReferenceAxisState(
            name=name,
            document_point=[float(x) for x in start],
            document_direction=[float(x) for x in direction / norm],
        )
    except Exception as e:
        print(f"      WARN: reference axis {name!r} could not be "
              f"read: {e!r}")
        return None


def extract_part_reference_geometry(doc, *, sw2urdf_out=None, part_path=None):
    """``(coordinate_systems, reference_axes)`` of a PART document.

    Both come from ONE feature walk: walking a part's feature tree is the
    most expensive step of an extraction (see :func:`extract_components`),
    so axes and optional SW2URDF data share the scan. When given,
    ``sw2urdf_out`` is updated at ``part_path``. Same conventions as
    :func:`extract_coordinate_systems` and :func:`extract_reference_axes`.
    """
    frames, axes = [], []
    extension = as_iface(
        safe_prop(doc, "Extension"), "IModelDocExtension")
    annotation_features = []
    for fi in _document_features(doc):
        kind = safe_call(fi, "GetTypeName2")
        if sw2urdf_out is not None and kind in ("Attribute", "FtrFolder"):
            annotation_features.append(fi)
        if kind == "CoordSys":
            frame = _coordinate_system_state(fi, doc, extension)
            if frame is not None:
                frames.append(frame)
        elif kind == "RefAxis":
            axis = _reference_axis_state(fi)
            if axis is not None:
                axes.append(axis)
    if sw2urdf_out is not None:
        _, xml = _find_sw2urdf_attribute(doc, annotation_features)
        if xml:
            sw2urdf_out[part_path] = xml
        else:
            sw2urdf_out.pop(part_path, None)
    if frames:
        print("      coordinate systems: " +
              ", ".join(repr(c.name) for c in frames))
    if axes:
        print("      reference axes: " +
              ", ".join(repr(axis.name) for axis in axes))
    return frames, axes


def extract_part_graph(doc, robot_name, part_path):
    """A single ``.SLDPRT`` -> the same ``(comps, adjacency, ground)`` triple
    ``extract_graph`` returns, but with exactly ONE component and no mates.

    A lone part has no assembly structure to infer a kinematic tree from, so the
    result is a trivial one-link robot: the part itself, at the identity pose in
    its own frame, carrying its SolidWorks-native mass/COM/inertia.  The build
    then emits a 1-link, 0-joint URDF -- useful for a static prop / environment
    object / single rigid body you want in a simulator with an accurate inertial.
    ``adjacency`` is empty and the sole component is its own ground (the base)."""
    # _read_part_props guards every COM call in try/except, so pass the raw doc
    # straight in -- an unguarded as_iface() here would import win32com and blow
    # up the cross-platform unit test on macOS/Linux (there is no SolidWorks).
    material, density, sw, appearance = _read_part_props(doc)
    sw = sw or {}
    ln = safe_name(os.path.splitext(os.path.basename(part_path))[0])
    comp = Component(
        name=ln, link_name=ln, part_path=part_path,
        is_subassembly=False, world=np.eye(4), fixed=True, dof=0,
        material=material, density=density, appearance=appearance,
        sw_mass=sw.get("mass"), sw_com=sw.get("com"),
        sw_inertia=sw.get("inertia"))
    return [comp], {}, [comp.name]


def _warn_unsolved_mates(comps, adjacency):
    """Flag components whose saved pose ignores a CONCENTRIC mate.

    SolidWorks keeps the mate's entity axis at the SOLVED location even when
    the mate is suppressed/erroring, while the component transform stays at
    the last-dragged position.  Distance from a part's origin to a mate axis
    is meaningless in absolute terms (a long arm is mated at its tip), so
    compare INSTANCES of the same part in the same mate pattern: when some
    sit on their axis and a sibling sits decimetres off, the sibling's mate
    is not being solved."""
    pos = {c.name: c.world[:3, 3] for c in comps}
    path_of = {c.name: c.part_path for c in comps}
    # (owner part_path, partner part_path) -> [(owner instance, offset)]
    pattern = {}
    for key, rec in adjacency.items():
        a, b = tuple(key)
        for g in rec.get("mates", []):
            if g.get("type") != "CONCENTRIC":
                continue
            for owner, p, d in zip(g.get("owners", []), g.get("points", []),
                                   g.get("dirs", [])):
                top = _top_level(owner) if owner else None
                if top not in pos:
                    continue
                dvec = np.asarray(d, float)
                if np.linalg.norm(dvec) < 1e-9:
                    continue
                off = float(np.linalg.norm(np.cross(
                    pos[top] - np.asarray(p, float), dvec)))
                partner = b if top == a else a
                sig = (path_of.get(top), path_of.get(partner))
                per = pattern.setdefault(sig, {})
                # ONE representative value per owner INSTANCE: its smallest
                # offset.  A single instance legitimately carries several
                # mates at different distances (a cover bolted to two
                # boards) -- comparing those against each other mis-fires.
                if top not in per or off < per[top][0]:
                    per[top] = (off, p, d)
    flagged = {}
    for _sig, per in pattern.items():
        if len(per) < 2:               # needs at least two DISTINCT instances
            continue
        best = min(off for off, _, _ in per.values())
        for top, (off, p, d) in per.items():
            if top in flagged:
                continue
            if off > max(10 * best, 0.02) and off - best > 0.02:
                flagged[top] = (off, best, p, d)
                print(f"      WARN: '{top}' sits {off*1000:.0f} mm off its "
                      f"CONCENTRIC mate axis while a sibling instance sits "
                      f"at {best*1000:.0f} mm -- this mate is likely "
                      f"SUPPRESSED or erroring in SolidWorks; the exported "
                      f"pose is the dragged position")
    return flagged


def _snap_unsolved_mates(comps, adjacency):
    """Repair components whose saved pose ignores their CONCENTRIC mate.

    The mate's entity data remembers the SOLVED location while the saved
    transform is the dragged one (see :func:`_warn_unsolved_mates`).  The
    sibling instances both detect the outlier and license the fix: they show
    at what distance from the mate axis this part family is supposed to sit,
    so translate the outlier perpendicular to the axis until it matches.
    Rotation about the axis is left untouched."""
    flagged = _warn_unsolved_mates(comps, adjacency)
    if not flagged:
        return
    by_name = {c.name: c for c in comps}
    # original positions of every OTHER instance of each part, for the
    # collapse guard below (snapshot before any moves)
    same_part_pos = {}
    for c in comps:
        same_part_pos.setdefault(c.part_path, []).append(
            (c.name, c.world[:3, 3].copy()))
    for top, (off, best, p, d) in flagged.items():
        c = by_name.get(top)
        if c is None:
            continue
        pos = c.world[:3, 3]
        p = np.asarray(p, float)
        d = np.asarray(d, float)
        v = p - pos
        perp = v - d * float(d @ v)          # shortest path onto the axis
        if np.linalg.norm(perp) < 1e-12:
            continue
        move = perp * (1.0 - best / max(off, 1e-12))
        new_pos = pos + move
        # GUARD: the snap must not stack this part onto a SIBLING instance.
        # The same part is sometimes used in different roles (e.g. a finger
        # part as both the proximal AND the middle phalanx); the proximal one
        # legitimately sits the inter-joint distance off the shared mate axis,
        # so the "sibling sits at 0 mm" outlier test mis-fires and would snap
        # it right on top of its neighbour.  A genuine suppressed-mate repair
        # snaps to an EMPTY axis location, never onto another instance -- so if
        # the target coincides with a sibling, keep the exported pose instead.
        clash = min((float(np.linalg.norm(new_pos - q))
                     for nm, q in same_part_pos.get(c.part_path, [])
                     if nm != top), default=np.inf)
        if clash < 0.003:                    # 3 mm: a clear overlap, not a repair
            print(f"      skipped auto-correct of '{top}': snapping "
                  f"{np.linalg.norm(move)*1000:.1f} mm would stack it on a "
                  f"sibling instance (same part in a different role) -- "
                  f"keeping the exported pose")
            continue
        c.world[:3, 3] = new_pos
        print(f"      auto-corrected '{top}': moved {np.linalg.norm(move)*1000:.1f} mm "
              f"onto its mate-solved axis (matching sibling instances)")


def _component_states(comps):
    return [ComponentState(
            name=c.name, link_name=c.link_name, part_path=c.part_path,
            is_subassembly=c.is_subassembly,
            world=[float(x) for x in c.world.flatten()],
            fixed=c.fixed, dof=c.dof, mesh_file=c.mesh_file,
            material=c.material, density=c.density,
            appearance=getattr(c, "appearance", None),
            color=getattr(c, "color", None),
            sw_mass=c.sw_mass, sw_com=c.sw_com, sw_inertia=c.sw_inertia,
            sw_mass_overridden=c.sw_mass_overridden,
            mass_inherited_from=getattr(c, "mass_inherited_from", None),
            mass_target=c.mass_target,
            configuration=getattr(c, "configuration", None),
            solving=c.solving)
            for c in comps]


def _mate_edges(adjacency):
    edges = []
    for key, rec in (adjacency or {}).items():
        a, b = tuple(key)
        ax = rec.get("axis")
        mates = [MateGeo(**g) for g in rec.get("mates", [])] or None
        edges.append(MateEdge(
            a=a, b=b, types=list(rec.get("types", [])),
            axis_point=([float(x) for x in ax[0]] if ax is not None else None),
            axis_dir=([float(x) for x in ax[1]] if ax is not None else None),
            mates=mates, force_fixed=bool(rec.get("force_fixed", False))))
    return edges


def to_graph_state(comps, adjacency, ground, robot_name, source_assembly,
                   assembly_mesh=None, subassemblies=None, deep_worlds=None,
                   hidden=None, limit_joints=None, coordinate_systems=None,
                   subassembly_coordinate_systems=None, reference_axes=None,
                   sw2urdf_marker=None, sw2urdf_config_xml=None,
                   part_coordinate_systems=None, configuration=None,
                   configurations=None, subassembly_limit_joints=None,
                   subassembly_reference_axes=None, part_reference_axes=None,
                   deep_colors=None, subassembly_sw2urdf=None,
                   part_sw2urdf_config_xml=None, deep_solving=None):
    subs = {}
    for path, (scomps, sadj, sground) in (subassemblies or {}).items():
        annotation = (subassembly_sw2urdf or {}).get(path, {})
        subs[path] = SubGraph(components=_component_states(scomps),
                              edges=_mate_edges(sadj),
                              ground=sorted(sground),
                              assembly_mates=_assembly_mates_for_state(sadj),
                              sw2urdf_config_xml=annotation.get("config_xml"),
                              sw2urdf_pid_names=annotation.get("pid_names", {}),
                              coordinate_systems=list(
                                  (subassembly_coordinate_systems or {})
                                  .get(path, [])),
                              reference_axes=list(
                                  (subassembly_reference_axes or {})
                                  .get(path, [])),
                              limit_joints=[
                                  LimitJoint(**j) for j in
                                  (subassembly_limit_joints or {})
                                  .get(path, [])])
    return GraphState(robot_name=robot_name, source_assembly=source_assembly,
                      components=_component_states(comps),
                      edges=_mate_edges(adjacency), ground=sorted(ground),
                      assembly_mates=_assembly_mates_for_state(adjacency),
                      assembly_mesh=assembly_mesh,
                      coordinate_systems=list(coordinate_systems or []),
                      part_coordinate_systems={
                          k: list(v) for k, v in
                          (part_coordinate_systems or {}).items() if v},
                      reference_axes=list(reference_axes or []),
                      part_reference_axes={
                          k: list(v) for k, v in
                          (part_reference_axes or {}).items() if v},
                      sw2urdf_marker=sw2urdf_marker,
                      sw2urdf_config_xml=sw2urdf_config_xml,
                      part_sw2urdf_config_xml=part_sw2urdf_config_xml or {},
                      subassemblies=subs,
                      deep_worlds=deep_worlds or {},
                      deep_colors=deep_colors or {}, hidden=hidden or [],
                      deep_solving=deep_solving or {},
                      limit_joints=[LimitJoint(**j) for j in
                                    (limit_joints or [])],
                      configuration=configuration,
                      configurations=list(configurations or []),
                      source=_solidworks_source())


def _solidworks_source():
    from .. import __version__
    return SourceInfo(cad="solidworks", extractor=f"sw2robot {__version__}")


def capture_deep_worlds(doc, colors_out=None, solving_out=None, cad_sources=None):
    """(worlds, hidden): full Name2 -> 16-float ROOT-frame transform for
    EVERY component at every depth (GetComponents(False) returns the
    flattened tree), plus the names of components that are HIDDEN.  Records
    the AS-POSED state, so flexible sub-assembly instances keep their own
    internal poses. If provided, colors_out receives each nested occurrence's
    component-level RGBA or None. When provided, solving_out captures known
    solving modes for nested sub-assemblies in the root context. Hidden
    components are omitted by default, like
    SolidWorks omits them from rendering, except a hidden part a visible
    part's only joint hangs on: that one is kept as a frame-only link (see
    :func:`_hidden_anchors`)."""
    out, hidden = {}, []
    for c in list(safe_call(doc, "GetComponents", False) or []):
        ct = as_iface(c, "IComponent2")
        name = safe_prop(ct, "Name2")
        if not name:
            continue
        if "/" in name:
            # The flattened tree includes occurrences of alternate subassembly
            # configurations that share one extracted mate graph.
            if cad_sources is not None and safe_call(ct, "GetSuppression") != 0:
                md = safe_call(ct, "GetModelDoc2")
                _record_cad_source(cad_sources, md, safe_prop(ct, "ReferencedConfiguration"),
                                   safe_prop(ct, "GetPathName") if md is None else None)
            if colors_out is not None:
                colors_out[name] = component_appearance_color(ct)
            if solving_out is not None:
                mode = _component_solving(ct)
                if mode is not None:
                    solving_out[name] = mode
        if not safe_prop(ct, "Visible"):
            hidden.append(name)
        td = safe_prop(ct, "Transform2")
        try:
            world = transform_to_matrix(td.ArrayData)
        except Exception:
            continue
        out[name] = [float(x) for x in world.flatten()]
    if hidden:
        print(f"      {len(hidden)} HIDDEN components recorded")
    return out, hidden


def extract_subgraphs(doc, comps, sw=None, progress=None,
                      coordinate_systems_out=None,
                      part_coordinate_systems_out=None,
                      part_frames_scanned=None,
                      limit_joints_out=None,
                      reference_axes_out=None,
                      part_reference_axes_out=None, part_sw2urdf_out=None,
                      sw2urdf_out=None, cad_sources=None):
    """{part_path: (comps, adjacency, ground)} for every unique sub-assembly
    appearing in ``comps``, RECURSIVELY (each sub-assembly's own internals in
    its own local frame).  Prefers the in-memory doc the parent resolved;
    falls back to opening a throwaway copy.  Yields the open ModelDoc to the
    optional ``on_doc(path, md, subcomps)`` hook... (kept simple: caller may
    re-open for meshes via the returned part paths).  ``progress(link_name)`` is
    forwarded per child component (see :func:`extract_components`) so the load
    indicator shows which part is being read.  ``limit_joints_out``, when
    given, receives ``{part_path: [limit joint spec, ...]}`` for the limit
    mates authored inside each sub-assembly (see :func:`extract_limit_joints`).
    ``reference_axes_out``, when given, receives ``{part_path:
    [ReferenceAxisState, ...]}`` for the reference axes drawn in each
    sub-assembly document; ``part_reference_axes_out`` is forwarded to
    :func:`extract_components` for the parts inside."""
    live = {}
    for c in list(safe_call(doc, "GetComponents", True) or []):
        ct = as_iface(c, "IComponent2")
        live[safe_prop(ct, "Name2")] = ct

    out = {}
    out_cfg = {}
    opened_docs = []
    work = [(c.part_path, c.name, live.get(c.name),
             getattr(c, "configuration", None))
            for c in comps if c.is_subassembly and c.part_path]
    while work:
        path, instance_name, ct, cfg = work.pop(0)
        if not path:
            continue
        if path in out:
            if cfg and out_cfg.get(path) and out_cfg[path] != cfg:
                print(f"      WARN: sub-assembly instance {instance_name!r} "
                      f"({os.path.basename(path)}) references configuration "
                      f"{cfg!r}; it shares the mate/joint structure extracted "
                      f"from configuration {out_cfg[path]!r}")
            continue
        md = safe_call(ct, "GetModelDoc2") if ct is not None else None
        if md is None and sw is not None:
            try:
                md = sw.open_copy(path)
                opened_docs.append(md)
            except Exception as e:
                raise_if_dead(e, "opening a sub-assembly", path)
                print(f"      WARN: cannot open sub-assembly "
                      f"{os.path.basename(path)}: {e!r}")
                continue
        if md is None:
            print(f"      WARN: no document for sub-assembly "
                  f"{os.path.basename(path)}; internals not extracted")
            continue
        # The instance references a specific CONFIGURATION of this
        # sub-assembly.  The file may be SAVED on a different one, where the
        # children reference other configs of their own parts (a hinge clevis
        # plate becomes a 22 mm spacer) or are suppressed -- reading the
        # saved-active state then extracts the wrong internals.  Switch first.
        if cfg:
            try:
                switched = True
                model_doc = as_iface(md, "IModelDoc2")
                if _active_configuration_name(model_doc) != cfg:
                    switched = model_doc.ShowConfiguration2(cfg)
                out_cfg[path] = cfg
            except Exception as e:
                raise_if_dead(e, f"switching to configuration {cfg!r}", path)
                print(f"      WARN: could not switch "
                      f"{os.path.basename(path)} to configuration "
                      f"{cfg!r}: {e!r}")
            else:
                if switched is False:
                    print(f"      WARN: could not switch "
                          f"{os.path.basename(path)} to configuration {cfg!r}; "
                          "geometry and persistent ID resolution may use the active configuration")
        _record_cad_source(cad_sources, md, cfg)
        subcomps = extract_components(
            md, progress=progress,
            part_coordinate_systems_out=part_coordinate_systems_out,
            part_frames_scanned=part_frames_scanned,
            part_reference_axes_out=part_reference_axes_out,
            part_sw2urdf_out=part_sw2urdf_out, cad_sources=cad_sources)
        subadj, subground = build_mate_graph(md, subcomps)
        out[path] = (subcomps, subadj, subground)
        if coordinate_systems_out is not None:
            coordinate_systems_out[path] = extract_coordinate_systems(
                md, owners=True)
        if reference_axes_out is not None:
            reference_axes_out[path] = extract_reference_axes(md)
        if sw2urdf_out is not None:
            marker, xml = extract_sw2urdf_attribute(md, configuration=cfg)
            if xml:
                sw2urdf_out[path] = {
                    "marker": marker, "config_xml": xml,
                    "pid_names": resolve_sw2urdf_pids(md, xml),
                }
        if limit_joints_out is not None:
            limit_joints_out[path] = extract_limit_joints(md, subcomps)
        print(f"      sub-assembly {os.path.basename(path)}: "
              f"{len(subcomps)} children, {len(subadj)} internal mate pairs")
        live2 = {}
        for c2 in list(safe_call(md, "GetComponents", True) or []):
            ct2 = as_iface(c2, "IComponent2")
            live2[safe_prop(ct2, "Name2")] = ct2
        for sc in subcomps:
            if sc.is_subassembly and sc.part_path:
                work.append((sc.part_path, f"{instance_name}/{sc.name}",
                             live2.get(sc.name),
                             getattr(sc, "configuration", None)))
    if sw is not None:
        for md in opened_docs:
            sw.close_doc(md)
    return out


def _edge_rec(e):
    """MateEdge -> internal adjacency record."""
    ax = None
    if e.axis_point and e.axis_dir:
        ax = (np.asarray(e.axis_point, float), np.asarray(e.axis_dir, float))
    return {"types": list(e.types), "axis": ax,
            "mates": [g.model_dump() for g in e.mates] if e.mates else [],
            "force_fixed": bool(getattr(e, "force_fixed", False))}


def _excluded(name, link_name, exclude):
    """True if an ``exclude`` entry matches a component's SolidWorks ``name`` OR
    its (sanitised) URDF ``link_name``.  The editor's Delete may send either form
    -- the raw component name (``vial_phi30_all.SLDPRT-2/vial_phi30-1``) or the
    link name (``vial_phi30_all_SLDPRT_2__vial_phi30_1``) -- and the two differ
    by '.'/'/'/'-' vs '_', so matching only the component name silently missed
    links whose Delete fell back to the link name."""
    n = (name or "").lower()
    ln = (link_name or "").lower()
    return any(e in n or (ln and e in ln) for e in exclude)


def frame_link_component(name, link_name, world, cad_frame=None):
    """A link with no geometry and no mass: only a coordinate frame.

    Unlike a port it is a link of the tree, so it can be the root or have
    children.  ``world`` is the frame's 4x4 pose in the assembly.
    """
    return Component(
        name=name, link_name=link_name, part_path=None,
        is_subassembly=False,
        world=np.array(world, float).reshape(4, 4),
        fixed=False, dof=0, frame_only=True, cad_frame=cad_frame)


def _sw2urdf_frame_components(sw2cfg, link_names):
    """Frame-only components for the SW2URDF links that carry no component."""
    out = []
    for key in sorted(sw2cfg.get("frame_components") or {}):
        rec = sw2cfg["links"][key]
        out.append(frame_link_component(
            key, link_names.get(key) or safe_name(rec["link_name"]),
            rec["origin"], cad_frame=rec.get("origin_name")))
    return out


def _sw2urdf_sanitized_link_names(swcfg, graph_components=None):
    """Return component -> sanitised link name for a SW2URDF mapping.

    Raises ValueError on any post-sanitisation collision: among the SW2URDF
    links themselves, against a non-SW2URDF top-level component's link name,
    or between two sanitised joint names.
    """
    used = {}
    out = {}
    for comp_name, rec in sorted(swcfg["links"].items()):
        ln = safe_name(rec["link_name"])
        prev = used.get(ln)
        if prev is not None and prev != comp_name:
            raise ValueError(
                f"sanitised SW2URDF link name collision: {comp_name!r} and "
                f"{prev!r} -> {ln!r}"
            )
        used[ln] = comp_name
        out[comp_name] = ln
    for c in graph_components or []:
        if c.name in swcfg["links"]:
            continue
        other = safe_name(getattr(c, "link_name", None) or c.name)
        if other in used:
            raise ValueError(
                f"SW2URDF link name {other!r} collides with non-SW2URDF "
                f"component {c.name!r}")
    jused = {}
    for j in swcfg["joints"]:
        jn = safe_name(str(j["name"]))
        if jn in jused and jused[jn] != j["name"]:
            raise ValueError(
                f"sanitised SW2URDF joint name collision: {j['name']!r} and "
                f"{jused[jn]!r} -> {jn!r}")
        jused[jn] = j["name"]
    return out


def _apply_sw2urdf_inertials(comps, swcfg):
    """Give each configured link the ``<inertial>`` the add-in itself computed.

    SW2URDF stores mass, centre of mass and inertia tensor -- taken from the
    CAD geometry and materials, expressed in the link frame -- in the same
    payload that holds the link tree, and writes exactly those numbers into
    the URDF it exports.  Reusing them is the whole point of the
    ``sw2urdf_compat`` migration: a link the add-in configured is usually a
    whole sub-assembly, which sw2robot keeps unexpanded and therefore has no
    SolidWorks-native mass properties for, so its own estimate falls back to a
    convex hull at a default density and can be off by a factor of several.

    Two cases are refused rather than approximated, each named on stdout:
    a link with no inertial block in the payload, and a link that bundles
    extra components -- sw2robot emits those as separate fixed child links
    carrying their own inertials, so copying the add-in's whole-link value
    onto the main component would double-count them.

    Parameters
    ----------
    comps : list of Component
        Components of the model being built; mutated in place.
    swcfg : dict
        Mapping from the payload route, whose link records carry ``inertial``.
    """
    by_name = {c.name: c for c in comps}
    applied = 0
    skipped = []
    for comp_name, rec in sorted(swcfg["links"].items()):
        comp = by_name.get(comp_name)
        if comp is None:
            continue
        label = rec.get("link_name") or comp_name
        inertial = rec.get("inertial")
        if not inertial:
            skipped.append(f"{label} (no inertial in the payload)")
            continue
        members = rec.get("extra_components") or []
        if members:
            skipped.append(
                f"{label} (bundles {len(members)} extra component(s) that stay "
                "separate links here -- copying would double-count them)")
            continue
        ixx, ixy, ixz, iyy, iyz, izz = (float(v) for v in inertial["inertia"])
        tensor = np.array([[ixx, ixy, ixz],
                           [ixy, iyy, iyz],
                           [ixz, iyz, izz]], float)
        rpy = np.asarray(inertial.get("rpy") or [0.0, 0.0, 0.0], float)
        if np.any(np.abs(rpy) > 1e-12):
            # A URDF tensor is expressed in the inertial ORIGIN's frame, and
            # the writer always emits rpy="0 0 0", so rotate it into the link
            # frame instead of silently dropping the orientation.
            R = rpy2homogeneous(*rpy)[:3, :3]
            tensor = R @ tensor @ R.T
        comp.inertial_override = {
            "mass": float(inertial["mass"]),
            "com": [float(v) for v in inertial["com"]],
            "inertia": (tensor[0, 0], tensor[0, 1], tensor[0, 2],
                        tensor[1, 1], tensor[1, 2], tensor[2, 2]),
        }
        applied += 1
    print(f"      SW2URDF config: {applied} link inertial(s) copied from "
          "the payload")
    for msg in skipped:
        print(f"      !!! SW2URDF compat inertial skipped: {msg}")


def _sw2urdf_print_mapping(swcfg, route="name"):
    """Print a compact SW2URDF mapping summary."""
    links = swcfg["links"]
    root = swcfg["root_link"]
    if route == "name":
        print("      SW2URDF config: applied")
    else:
        print(f"      SW2URDF config: applied ({route} route)")
    print(f"        links: {len(links)}, joints: {len(swcfg['joints'])}, "
          f"root: {links[root]['link_name']} ({root})")
    for j in swcfg["joints"]:
        if j.get("axis_direction") is None:
            # a configured FIXED joint needs no axis
            print("        - {}: {} -> {}  ({}, no axis)".format(
                j["name"], j["parent"], j["child"],
                j.get("type", "fixed")))
            continue
        p = np.asarray(j["axis_point"], float)
        d = np.asarray(j["axis_direction"], float)
        print("        - {}: {} -> {}  axis_point=[{:.6g}, {:.6g}, {:.6g}] "
              "axis_dir=[{:.6g}, {:.6g}, {:.6g}]  origin_dist={:.3e}m  "
              "flip={}".format(
                  j["name"], j["parent"], j["child"],
                  float(p[0]), float(p[1]), float(p[2]),
                  float(d[0]), float(d[1]), float(d[2]),
                  float(j["axis_origin_distance"]),
                  "yes" if j.get("flipped") else "no"))


def _sw2urdf_directed_joints(swcfg):
    """SW2URDF mapping -> directed config entries for ``_config_parent_map``."""
    out = []
    for j in swcfg["joints"]:
        child_origin = np.asarray(
            swcfg["links"][j["child"]]["origin"][:3, 3], float)
        # a configured FIXED joint may carry no axis at all
        axis_dir = j.get("axis_direction")
        if axis_dir is not None:
            axis_dir = [float(x) for x in np.asarray(axis_dir, float)]
        out.append({
            "name": safe_name(str(j["name"])),
            "parent": j["parent"],
            "child": j["child"],
            # the payload route carries the full joint spec; the name and
            # geometric routes only ever produce bare revolute entries
            "type": j.get("type", "revolute"),
            "lower": j.get("lower"),
            "upper": j.get("upper"),
            "axis_point": [float(x) for x in child_origin],
            "axis_dir": axis_dir,
            "reference_axis": j.get("reference_axis"),
            "mimic": j.get("mimic"),
            "effort": j.get("effort"),
            "velocity": j.get("velocity"),
            "dynamics": j.get("dynamics"),
            "safety": j.get("safety"),
            "calibration": j.get("calibration"),
        })
    # SW2URDF links may bundle several loose components; the main one carries
    # the joint tree and the rest ride along as rigid FIXED children.
    for main_comp, rec in sorted(swcfg["links"].items()):
        for member in rec.get("extra_components") or []:
            out.append({
                "name": None, "parent": main_comp, "child": member,
                "type": "fixed", "lower": None, "upper": None,
                "axis_point": None, "axis_dir": None,
                "mimic": None, "effort": None, "velocity": None,
                "dynamics": None, "safety": None, "calibration": None,
            })
    return out


def _sw2urdf_rebind_expanded(comps, directed, adjacency):
    """Move SW2URDF joints off components this build expanded.

    A SW2URDF link names a top-level component.  When that component is a
    sub-assembly the build expanded, the name is gone from ``comps`` and the
    joint would be dropped, leaving every joint fixed.  Bind each such end the
    way a joints.yaml row naming an expanded sub-assembly binds: to the part
    whose mate carries the joint to the other end (``resolve_directed``).

    Parameters
    ----------
    comps : list of Component
        The model's components after expansion.
    directed : list of dict
        ``_sw2urdf_directed_joints`` entries.
    adjacency : dict
        ``frozenset((a, b)) -> mate edge record``.

    Returns
    -------
    directed : list of dict
        The entries, each end renamed to the part it binds to.  An entry
        whose end binds to nothing is dropped with the resolver's warning.
    bound : dict
        ``{expanded component: part}``, the part that carries the SW2URDF
        link, preferring the part that receives the link's own joint.
    """
    names = {c.name for c in comps}
    out, as_child, as_parent = [], {}, {}
    for d in directed:
        if d["parent"] in names and d["child"] in names:
            out.append(d)
            continue
        hit = resolve_directed(comps, [d], adjacency)
        if not hit:
            continue
        new = dict(d, parent=hit[0]["parent"], child=hit[0]["child"])
        if d["child"] not in names:
            as_child.setdefault(d["child"], new["child"])
        if d["parent"] not in names:
            as_parent.setdefault(d["parent"], new["parent"])
        out.append(new)
    return out, {**as_parent, **as_child}


def _sw2urdf_rigid_members(comps, sw2cfg, sw2_directed, bound):
    """Fixed rows holding each expanded SW2URDF link together.

    A SW2URDF link is rigid: every component listed under it -- a whole
    sub-assembly included -- moves as one.  Expanded, that sub-assembly's
    parts would otherwise be placed by their mates one by one, and a part
    mated across a joint (a motor seated on the next link's bearing, a plate
    bolted to the motor that turns it) lands on the wrong side of it.

    Parameters
    ----------
    comps : list of Component
        The model's components.
    sw2cfg : dict
        The SW2URDF mapping.
    sw2_directed : list of dict
        Its directed rows after :func:`_sw2urdf_rebind_expanded`.
    bound : dict
        Expanded component -> the part its joint rows were bound to.

    Returns
    -------
    list of dict
        One fixed row per member part, from the part the link's joint
        enters (the root link: the part its children hang from).
    """
    names = {c.name for c in comps}
    children = {d["child"] for d in sw2_directed}
    rows = []
    for comp in sorted(sw2cfg["links"]):
        if comp in names or comp not in bound:
            continue
        anchor = bound[comp]
        for c in comps:
            if (not c.name.startswith(comp + "/") or c.name == anchor
                    or c.name in children):
                continue
            rows.append({
                "name": None, "parent": anchor, "child": c.name,
                "type": "fixed", "lower": None, "upper": None,
                "axis_point": None, "axis_dir": None, "mimic": None,
                "effort": None, "velocity": None, "dynamics": None,
                "safety": None, "calibration": None})
    return rows


def _sw2urdf_claim_rows(sw2cfg, sw2_raw, sw2_directed, rows):
    """Split joints.yaml rows into those restating a SW2URDF joint and the rest.

    Parameters
    ----------
    sw2cfg : dict
        The SW2URDF mapping (its ``links`` carry each link's name).
    sw2_raw : list of dict
        The SW2URDF directed rows, ends named by component.
    sw2_directed : list of dict
        The same rows after :func:`_sw2urdf_rebind_expanded`.
    rows : list of dict
        The config's ``joints:`` rows.

    Returns
    -------
    claimed : list of dict
        Rows naming both ends of a SW2URDF joint -- by component or by the
        SW2URDF link name -- with the ends that joint was bound to.
    rest : list of dict
        Every other row, unchanged.
    """
    def aliases(comp):
        rec = sw2cfg["links"].get(comp) or {}
        return {str(comp), str(rec.get("link_name") or comp)}

    # named joints only: the unnamed rows tie a link's extra components on
    by_name = {d["name"]: d for d in sw2_directed if d.get("name")}
    bound = {(r["parent"], r["child"]): by_name[r["name"]]
             for r in sw2_raw if r.get("name") in by_name}
    keys = {}
    for (parent, child), new in bound.items():
        for p in aliases(parent):
            for c in aliases(child):
                keys.setdefault((p, c), new)
    claimed, rest = [], []
    for row in rows:
        new = keys.get((str(row.get("parent")), str(row.get("child"))))
        if new is None:
            rest.append(row)
        else:
            claimed.append(dict(row, parent=new["parent"],
                                child=new["child"]))
    return claimed, rest


def _joint_type_summary(joints):
    """``"2 revolute, 0 prismatic, 5 fixed"`` for the build log.

    Continuous joints get their own count, shown when there are any: counted
    with the fixed ones they made a robot of wheels or endless servos read
    as if nothing moved.
    """
    count = {t: sum(1 for j in joints if j.jtype == t)
             for t in (*_MOVABLE_TYPES, "planar", "floating")}
    parts = [f"{count['revolute']} revolute"]
    if count["continuous"]:
        parts.append(f"{count['continuous']} continuous")
    parts.append(f"{count['prismatic']} prismatic")
    parts.extend(f"{count[t]} {t}" for t in ("planar", "floating") if count[t])
    parts.append(f"{len(joints) - sum(count.values())} fixed")
    return ", ".join(parts)


def _sw2urdf_merge_directed(sw2_directed, user_directed):
    """Merge user ``joints:`` entries onto the SW2URDF directed tree.

    The generated joints.yaml snapshots the applied tree, so a user entry
    repeating a configured joint (same child, parent and type) contributes
    only its explicit overrides; an entry that RE-WIRES a configured child
    replaces that joint.  Returns ``(directed, replaced_names)``.
    """
    by_child = {d["child"]: dict(d) for d in sw2_directed}
    extra, replaced = [], []
    for u in user_directed:
        s = by_child.get(u["child"])
        if s is None:
            extra.append(u)
            continue
        if u["parent"] == s["parent"] and u.get("type", "fixed") in (
            "from_cad", s.get("type")
        ):
            if u.get("axis_dir") is not None:
                s.pop("reference_axis", None)
            for k, v in u.items():
                if k in ("parent", "child", "type") or v is None:
                    continue
                s[k] = v
        else:
            replaced.append(s["name"])
            by_child[u["child"]] = u
    ordered = [by_child[d["child"]] for d in sw2_directed]
    return ordered + extra, replaced


def _hidden_support_path(start, moving_side, hidden, neighbors, held):
    """Hidden parts linking ``start`` to the part that holds it, or None.

    Walks breadth-first from ``start`` through hidden parts only, never
    through ``moving_side``, until it reaches a fixed or grounded part or a
    visible part other than ``moving_side``.

    Parameters
    ----------
    start : str
        The hidden part the joint hangs from.
    moving_side : str
        The visible part that moves on ``start``.
    hidden : set of str
        Hidden part names.
    neighbors : dict
        Part name -> set of part names it shares a mate with.
    held : set of str
        Fixed or grounded part names.

    Returns
    -------
    list of str or None
        The hidden parts on the shortest such chain, ``start`` included, or
        None when nothing holds ``start``.
    """
    previous = {start: None}
    queue = [start]
    for node in queue:
        if node in held or (node != start and node not in hidden):
            chain = []
            while node is not None:
                if node in hidden:
                    chain.append(node)
                node = previous[node]
            return chain
        for other in sorted(neighbors.get(node, ())):
            if other == moving_side or other in previous:
                continue
            previous[other] = node
            queue.append(other)
    return None


def _hidden_anchors(graph, names, hidden, use_limit_joints, *, strict=False,
                    min_radius=None, hardware=None, fasteners=None,
                    turning=(), weld_fasteners=False):
    """Hidden parts to keep as frame-only links because a joint hangs on them.

    A hidden part H is kept when all of these hold:

    - H has a moving mate to a visible part V: a limit mate, or a mate edge
      that classifies as movable the way the build classifies it (strict
      mode inside sub-assemblies, and fastener welding / bearing evidence);
    - V is not fixed or grounded, and V has no moving mate (limit mate or
      movable edge) to another visible part, so without H it would lose its
      joint;
    - H is held by the rest: it is fixed or grounded, or a chain of hidden
      parts (not through V) reaches a fixed or grounded part or another
      visible part.  The hidden parts on that chain are kept too.

    Parameters
    ----------
    graph : GraphState or SubGraph
        Components, mate edges, ground and limit joints of one assembly level.
    names : set of str
        Component names taking part in the build at this level.
    hidden : set of str
        Hidden component names at this level.
    use_limit_joints : bool
        Whether limit mates count as moving mates.
    strict : bool
        Classify edges in strict mode (sub-assembly internals).
    min_radius : float or None
        Fastener radius cut-off for strict mode.
    hardware : set of str or None
        Fastener children of a sub-assembly, for the bearing evidence.
    fasteners : tuple or None
        ``(extra, keep)`` fastener rule for :func:`is_fastener_part`.
    turning : collection of frozenset
        Pairs a placed instance shows turning (strict mode only).
    weld_fasteners : bool
        Whether the build welds edges touching a fastener part fixed.

    Returns
    -------
    set of str
        Hidden part names to keep as frame-only links.
    """
    hidden = hidden & names
    if not hidden:
        return set()

    visible = names - hidden
    held = (set(graph.ground)
            | {cs.name for cs in graph.components if cs.fixed}) & names
    welded = set()
    if weld_fasteners and fasteners is not None:
        welded = _hardware_names(graph, fasteners) & names

    def movable(edge):
        rec = _edge_rec(edge)
        if strict:
            rec["strict"] = True
            rec["strict_min_radius"] = min_radius
            _bearing_evidence(rec, frozenset((edge.a, edge.b)), hardware,
                              fasteners, turning)
        if welded & {edge.a, edge.b}:
            rec["fastener"] = True
        return classify_edge_auto(rec)[0] in _MOVABLE_TYPES

    neighbors = {}
    moving = set()
    if use_limit_joints:
        for limit in getattr(graph, "limit_joints", None) or []:
            if limit.a in names and limit.b in names and limit.a != limit.b:
                moving.add((limit.a, limit.b))
                moving.add((limit.b, limit.a))
    for edge in graph.edges:
        if edge.a not in names or edge.b not in names or edge.a == edge.b:
            continue
        neighbors.setdefault(edge.a, set()).add(edge.b)
        neighbors.setdefault(edge.b, set()).add(edge.a)
        if (edge.a, edge.b) in moving:
            continue
        if edge.a in hidden and edge.b in hidden:
            continue
        if movable(edge):
            moving.add((edge.a, edge.b))
            moving.add((edge.b, edge.a))

    moves_visibly = {a for a, b in moving if a in visible and b in visible}
    anchors = set()
    for h, v in sorted(moving):
        if h not in hidden or v not in visible:
            continue
        if v in held or v in moves_visibly:
            continue
        chain = _hidden_support_path(h, v, hidden, neighbors, held)
        if chain:
            anchors.update(chain)
    return anchors


def from_graph(graph, exclude=None, expand=None, no_expand=None,
               strict_min_radius_cfg=None,
               force_no_expand=None, use_limit_joints=True,
               fasteners=(None, None), force_expand=None, base_held_out=None,
               *, weld_fasteners=True, keep_hidden=False, motion_config=None,
               dropped_hidden=None):
    """GraphState -> (comps, adjacency, ground), applying ``exclude`` and
    expanding sub-assemblies whose internals move (see
    :func:`_expand_subassemblies`; ``force_expand`` names instances, by
    exact instance path, that are expanded whatever they contain).  ``use_limit_joints`` turns the
    LimitDistance/LimitAngle mates -- top-level and inside expanded
    sub-assemblies -- into the slider/hinge on their edge.  ``fasteners``
    is passed to :func:`observed_turning_pairs`.  ``weld_fasteners`` says
    whether the build welds fastener mates fixed, which decides whether a
    hidden fastener can anchor a joint (see :func:`_hidden_anchors`).
    ``keep_hidden`` retains all hidden components as frame-only links.
    ``base_held_out`` collects limit mates whose excluded side no mate holds
    (see :func:`_attach_limit_joints`). ``motion_config`` can override CAD
    solving modes and concentric lock rotation for individual occurrences."""
    overrides = read_overrides(motion_config or {})
    solving = overrides["solving"]
    locks = locks_by_instance(overrides["lock_rotation"])
    graph = apply_locks(graph, "", locks.get(""))
    exclude = [e.lower() for e in (exclude or [])]
    included = [cs for cs in graph.components
                if not _excluded(cs.name, cs.link_name, exclude)]
    names = {cs.name for cs in included}
    hidden = names.intersection(getattr(graph, "hidden", None) or [])
    anchors = hidden if keep_hidden else _hidden_anchors(
        graph, names, hidden, use_limit_joints, fasteners=fasteners,
        weld_fasteners=weld_fasteners)
    if hidden:
        print(f"      excluding {len(hidden - anchors)} hidden top-level components, "
              f"keeping {len(anchors)} as frame-only links")
    comps = []
    for cs in included:
        if cs.name in hidden and cs.name not in anchors:
            if dropped_hidden is not None:
                dropped_hidden.append(cs.name)
            continue
        comps.append(Component(
            name=cs.name, link_name=cs.link_name, part_path=cs.part_path,
            is_subassembly=cs.is_subassembly, world=cs.world_matrix(),
            fixed=cs.fixed, dof=cs.dof, mesh_file=cs.mesh_file,
            material=cs.material, density=cs.density,
            appearance=getattr(cs, "appearance", None),
            color=getattr(cs, "color", None),
            sw_mass=cs.sw_mass, sw_com=cs.sw_com, sw_inertia=cs.sw_inertia,
            sw_mass_overridden=getattr(cs, "sw_mass_overridden", False),
            mass_inherited_from=getattr(cs, "mass_inherited_from", None),
            mass_target=getattr(cs, "mass_target", None),
            mass_only=getattr(cs, "mass_only", False),
            frame_only=cs.name in anchors,
            configuration=getattr(cs, "configuration", None),
            solving=solving.get(cs.name, cs.solving)))
    names = {c.name for c in comps}
    adjacency = MateAdjacency()
    adjacency.assembly_mates.update({
        (part, None): [m.model_dump() for m in mates]
        for part, mates in graph.assembly_mates.items() if part in names
    })
    adjacency.fixed_to_frame.update({c.name: None for c in comps if c.fixed})
    # edges of excluded parts: a limit mate on one is carried to the kept part
    # that holds it (see _attach_limit_joints)
    dropped = {}
    for e in graph.edges:
        if e.a not in names or e.b not in names:
            if exclude:
                dropped[frozenset((e.a, e.b))] = _edge_rec(e)
            continue
        adjacency[frozenset((e.a, e.b))] = _edge_rec(e)
    ground = {g for g in graph.ground if g in names}
    if solving.get(TOP_LEVEL) != "rigid":
        _snap_unsolved_mates(comps, adjacency)
    limit_specs = []
    comps, adjacency, ground = _expand_subassemblies(
        graph, comps, adjacency, ground, expand=expand, no_expand=no_expand,
        force_no_expand=force_no_expand, min_radius=strict_min_radius_cfg,
        use_limit_joints=use_limit_joints, limit_specs=limit_specs,
        fasteners=fasteners, force_expand=force_expand,
        weld_fasteners=weld_fasteners, keep_hidden=keep_hidden,
        solving=solving, locks=locks, dropped_hidden=dropped_hidden)
    if exclude:
        # Apply `exclude` AGAIN after expansion: the filter at the top of this
        # function only sees top-level graph.components, so a part excluded from
        # INSIDE an expanded sub-assembly (e.g. the editor's Delete on a
        # palm_1__* child) would otherwise be spliced back in here.  Prune the
        # matching components and any adjacency edge / ground entry that
        # referenced them.
        keep = {c.name for c in comps
                if not _excluded(c.name, c.link_name, exclude)}
        comps = [c for c in comps if c.name in keep]
        dropped.update({k: v for k, v in adjacency.items()
                        if not all(n in keep for n in k)})
        for key in list(adjacency):
            if not key <= keep:
                del adjacency[key]
        ground = {g for g in ground if g in keep}
        nodes = keep | adjacency.frames
        adjacency.assembly_mates = {
            (part, frame): mates for (part, frame), mates in adjacency.assembly_mates.items()
            if part in nodes
        }
        adjacency.fixed_to_frame = {
            part: frame for part, frame in adjacency.fixed_to_frame.items() if part in nodes
        }
    # SolidWorks LimitDistance/LimitAngle mates ARE the assembly's real DOFs:
    # promote their edges to prismatic/revolute with the CAD axis + travel,
    # overriding the (over-constrained) geometric classification.  Only now,
    # after every expansion, is it known which part each side landed on.
    if use_limit_joints:
        limit_specs = [_limit_spec(lj) for lj in
                       getattr(graph, "limit_joints", None) or []] + limit_specs
        n_lim = _attach_limit_joints(comps, adjacency, limit_specs,
                                     dropped=dropped,
                                     base_held_out=base_held_out)
        if n_lim:
            print(f"      limit-mate joints: {n_lim} "
                  f"(SolidWorks sliders/hinges)")
    _attach_assembly_tree_edges(comps, adjacency, use_limit_joints)
    _lock_mate_less_children(comps, adjacency, ground)
    return comps, adjacency, ground


def _attach_assembly_tree_edges(comps, adjacency, use_limit_joints):
    """Connect datum-only joints and locate assembly travel bounds."""
    if not adjacency.assembly_mates:
        return
    names = {c.name for c in comps}
    incident = {name for pair in adjacency for name in pair}
    held = {pair for pair, mates in adjacency.assembly_mates.items() if _datum_is_rigid(mates)}
    for part, frame in sorted(held, key=lambda pair: (pair[0], pair[1] or "")):
        adjacency.fixed_to_frame.setdefault(part, frame)
    anchors = {}
    for part, frame in adjacency.fixed_to_frame.items():
        if part in names:
            anchors.setdefault(frame, []).append(part)
    for (part, frame), mates in adjacency.assembly_mates.items():
        if part not in names:
            continue
        candidates = sorted(a for a in anchors.get(frame, ()) if a != part)
        if (part, frame) in held:
            if candidates and not any(frozenset((part, a)) in adjacency for a in candidates):
                key = frozenset((part, candidates[0]))
                adjacency[key] = {"types": ["LOCK"], "axis": None, "mates": [],
                                  "assembly_datum": True}
            continue
        if part in adjacency.fixed_to_frame:
            continue
        anchor = next((a for a in candidates if frozenset((part, a)) in adjacency),
                      candidates[0] if candidates and part not in incident else None)
        if anchor is None:
            if use_limit_joints and any(m.get("travel") is not None for m in mates):
                print(f"      WARN: assembly travel limit on {part!r} has no frame-fixed joint endpoint")
            continue
        pair = frozenset((part, anchor))
        if pair not in adjacency:
            geometry = [dict(m, assembly_datum=True) for m in mates if m.get("travel") is None]
            if geometry:
                adjacency[pair] = {"types": [m["type"] for m in geometry], "axis": None,
                                   "mates": geometry, "assembly_datum": True}
        if not use_limit_joints or not any(m.get("travel") is not None for m in mates):
            continue
        rec = adjacency.get(pair)
        if rec is None:
            _attach_assembly_limit(adjacency, part, anchor, mates, joint_axis=None)
        elif not rec.get("limit_joint"):
            rec["assembly_limit"] = (part, anchor, mates)


def _attach_assembly_limit(adjacency, part, anchor, mates, *, joint_axis,
                           joint_type="prismatic"):
    """Apply authored travel along an assembly slider or hinge."""
    pair = frozenset((part, anchor))
    rec = adjacency.get(pair)
    bounds = []
    origin, axis = joint_axis if joint_axis is not None else (None, None)
    if axis is not None:
        norm = np.linalg.norm(axis)
        if norm < 1e-9:
            return
        axis = axis / norm
    mate_type = "ANGLE" if joint_type == "revolute" else "DISTANCE"
    for m in mates:
        if m["type"] != mate_type or m.get("travel") is None:
            continue
        entities = _mate_entities(m)
        if len(entities) != 2:
            continue
        (moving_kind, point, moving), (kind, datum, normal) = entities
        lo, hi = m["travel"]
        if joint_type == "revolute":
            # Keep the mate classified as a limit, but leave the hinge's range
            # alone until SolidWorks' line-to-plane Angle semantics are verified.
            if (_ET_PLANE in (kind, moving_kind)
                    and {kind, moving_kind} & {_ET_LINE, _ET_CYL, _ET_CIRCLE}):
                continue
            if moving is None or normal is None:
                continue
            direction = np.cross(normal, moving)  # positive rotation increases the angle
            norm = np.linalg.norm(direction)
            if norm < 1e-9:
                if axis is None or abs(float(axis @ normal)) > 1e-6:
                    continue
                # At 0 or pi the unsigned angle changes the same way in either
                # direction. Both sides of the hinge can reach the same bound.
                extent = max(abs(lo), abs(hi))
                lo, hi = -extent, extent
                direction = axis
            else:
                direction /= norm
        else:
            if kind != _ET_PLANE or normal is None:
                continue
            direction = -normal if float((point - datum) @ normal) < 0 else normal
        if axis is None:
            axis = direction
            origin = point
        alignment = float(axis @ direction)
        if abs(alignment) < 0.999:
            continue
        bounds.append((lo, hi) if alignment > 0 else (-hi, -lo))
    if not bounds:
        return
    twist = (np.r_[axis, np.cross(origin, axis)] if joint_type == "revolute"
             else np.r_[np.zeros(3), axis])
    if any(abs(float(row @ twist)) > 1e-6
           for m in mates for row in _assembly_mate_rows(m, [], set())):
        return
    lo, hi = max(lo for lo, _ in bounds), min(hi for _, hi in bounds)
    if lo <= hi:
        result = _attach_limit_joint(adjacency, part, anchor, joint_type, origin, axis, lo, hi)
        result["limit_joint"]["assembly_datum"] = True
        if rec is None:
            result["assembly_datum"] = True


def _rebase_assembly_travel(mate, posed):
    """Shift a travel bound from its saved pose to the placed occurrence."""
    if mate.type == "ANGLE":
        shift = _angle_between_directions(posed["dirs"]) - _angle_between_directions(mate.dirs)
        posed["travel"] = tuple(bound - shift for bound in mate.travel)
        return
    p, q = np.asarray(mate.points, float)
    before = float((p - q) @ mate.dirs[1])
    p, q = np.asarray(posed["points"], float)
    after = float((p - q) @ posed["dirs"][1])
    shift = after - before
    lo, hi = mate.travel
    if before < 0:
        lo, hi = -hi, -lo
    lo, hi = lo - shift, hi - shift
    posed["travel"] = (-hi, -lo) if after < 0 else (lo, hi)


def _lock_mate_less_children(comps, adjacency, ground):
    """Fix each mate-less island of expanded sub-assembly children to the
    child fixed to the frame of the sub-assembly that holds it.

    A child with no mate at all (a component-pattern instance, typically),
    or a group of children mated only to each other, keeps its saved place in
    the sub-assembly, so it moves with the unit -- not with the robot's base,
    where the tree would otherwise weld a mate-less island.  The island hangs
    from its own frame-fixed child when it has one.  Runs after the limit
    mates are attached, so a part a limit mate moves is not mate-less.
    """
    names = [c.name for c in comps]
    by_name = {c.name: c for c in comps}
    nbrs = {n: set() for n in names}
    for key in adjacency:
        if len(key) == 2 and all(n in nbrs for n in key):
            a, b = tuple(key)
            nbrs[a].add(b)
            nbrs[b].add(a)
    anchor_of = {}
    for n in names:
        for prefix in by_name[n].frame_anchor_of:
            anchor_of.setdefault(prefix, []).append(n)
    islands, island_of = [], {}
    for n in names:
        if n in island_of:
            continue
        island, todo = set(), [n]
        while todo:
            m = todo.pop()
            if m in island:
                continue
            island.add(m)
            todo.extend(nbrs[m] - island)
        for m in island:
            island_of[m] = len(islands)
        islands.append(island)

    def up(prefix):
        return prefix.rsplit("/", 1)[0] if "/" in prefix else ""

    def hub_for(island, prefix):
        # only a frame-fixed child (a unit can fix several): hanging a unit's
        # fixed part from one of its MOVING parts (a slider) would make the
        # fixed part ride it
        return next((a for a in anchor_of.get(prefix, ())
                     if a not in island), None)

    for island in islands:
        if any("/" not in m or m in ground for m in island):
            continue
        prefix = min((m.rsplit("/", 1)[0] for m in island), key=len)
        while prefix and not all(m.startswith(prefix + "/") for m in island):
            prefix = up(prefix)
        anchor = None
        while prefix:
            anchor = hub_for(island, prefix)
            if anchor is not None:
                break
            prefix = up(prefix)
        if anchor is None:
            continue
        member = min(island, key=lambda m: (not by_name[m].sub_anchor,
                                            m.count("/"), m))
        adjacency[frozenset((anchor, member))] = {
            "types": ["LOCK"], "axis": None, "mate_less_lock": True,
            "mates": [{"type": "LOCK", "etypes": [], "points": [],
                       "dirs": [], "radii": [], "owners": []}]}


# --------------------------------------------------------------------
# Build-time sub-assembly expansion.
#
# A sub-assembly is one rigid link by default.  But some hide real joints
# (a servo unit whose horn turns, a gripper with sliding fingers): for
# those the extracted internals (GraphState.subassemblies) are spliced
# into the parent -- children become components (instance transform
# composed), internal mates become edges, and the top-level mates that
# touched the instance are re-attached to the child that actually owns
# the mated face.
# --------------------------------------------------------------------

def _transform_rec(rec, T):
    """Adjacency record with all geometry mapped through 4x4 ``T``."""
    R = T[:3, :3]
    out = {"types": list(rec["types"]), "axis": None, "mates": []}
    if rec.get("axis") is not None:
        p, d = rec["axis"]
        out["axis"] = (R @ np.asarray(p, float) + T[:3, 3],
                       R @ np.asarray(d, float))
    for g in rec.get("mates", []):
        g2 = dict(g)
        g2["points"] = [list(R @ np.asarray(p, float) + T[:3, 3])
                        for p in g.get("points", [])]
        g2["dirs"] = [list(R @ np.asarray(d, float))
                      for d in g.get("dirs", [])]
        out["mates"].append(g2)
    return out


def _turned_about_axis(rel_saved, rel_posed, axis, min_angle=1e-3,
                       tol=1e-4):
    """Is ``rel_posed`` ``rel_saved`` turned about ``axis``, and nothing else?

    Parameters
    ----------
    rel_saved, rel_posed : numpy.ndarray
        4x4 pose of one part in the frame of the other, as the sub-assembly
        document saved it and as one placed instance shows it.
    axis : tuple of numpy.ndarray
        ``(point, unit direction)`` of the mate axis in that same frame.
    min_angle : float
        Turns smaller than this (radians) are solver noise, not motion.
    tol : float
        Allowed drift of the axis under the motion (metres for the point,
        unit length for the direction).

    Returns
    -------
    bool
        True when the two poses differ by a rotation of at least
        ``min_angle`` that leaves the axis line where it is.
    """
    delta = rel_posed @ np.linalg.inv(rel_saved)
    rot = delta[:3, :3]
    cos = float(np.clip((np.trace(rot) - 1.0) / 2.0, -1.0, 1.0))
    if np.arccos(cos) < min_angle:
        return False
    pt, d = axis
    moved_pt = rot @ pt + delta[:3, 3]
    return bool(np.linalg.norm(moved_pt - pt) < tol
                and np.linalg.norm(rot @ d - d) < tol)


def _hardware_names(sub, fasteners):
    """Names of the fastener parts directly inside ``sub``.

    Parameters
    ----------
    sub : SubGraph
        A sub-assembly's internals.
    fasteners : tuple or None
        ``(extra, keep)`` for :func:`is_fastener_part`; None names none.

    Returns
    -------
    set of str
        Child names that are screws, nuts, washers or pins.
    """
    if fasteners is None:
        return set()
    return {cs.name for cs in sub.components
            if is_fastener_part(cs.name, cs.part_path, extra=fasteners[0],
                                keep=fasteners[1])}


def _bearing_evidence(rec, pair, hardware, fasteners, turning):
    """Stamp the radius cut-off's two exemptions onto a sub-assembly edge.

    ``turns_in_cad``: a placed instance shows the pair turned (see
    :func:`observed_turning_pairs`).  ``hardware_free``: the fastener rule
    is on and neither part is a fastener, so a small boss is not a screw.
    """
    rec["turns_in_cad"] = pair in turning
    rec["hardware_free"] = fasteners is not None and not (pair & hardware)


def observed_turning_pairs(graph, fasteners=(None, None)):
    """Sub-assembly mate pairs the CAD itself shows turning about their axis.

    When a placed instance (``deep_worlds``) poses a pair inside a
    sub-assembly at a different angle about its concentric mate than the
    saved sub-assembly does -- a servo whose horn sits at a different angle
    in each instance -- that axis has been seen to rotate.  It is a bearing,
    so it is not welded by the fastener radius cut-off
    (:func:`strict_min_radius`) however small its boss is.

    Parameters
    ----------
    graph : GraphState
        The extracted graph.
    fasteners : tuple or None
        ``(extra, keep)`` for :func:`is_fastener_part` (the config's
        ``fastener:`` / ``not_fastener:``).  A pair with a fastener in it is
        no evidence -- a screw spins in its hole from one instance to the
        next.  None counts every pair.

    Returns
    -------
    dict
        ``part_path`` of the sub-assembly -> set of ``frozenset((a, b))``
        child-name pairs observed turning.
    """
    subs = getattr(graph, "subassemblies", None) or {}
    deep = getattr(graph, "deep_worlds", None) or {}
    out = {}
    if not deep:
        return out
    for part_path, instances in _subassembly_instances(graph).items():
        sub = subs.get(part_path)
        if sub is None:
            continue
        local = {cs.name: cs.world_matrix() for cs in sub.components}
        hardware = _hardware_names(sub, fasteners)
        found = set()
        for e in sub.edges:
            if e.a not in local or e.b not in local \
                    or e.a in hardware or e.b in hardware:
                continue
            axis = _concentric_axis_of(_edge_rec(e))
            if axis is None:
                continue
            inv_a = np.linalg.inv(local[e.a])
            rel_saved = inv_a @ local[e.b]
            axis_a = (inv_a[:3, :3] @ axis[0] + inv_a[:3, 3],
                      inv_a[:3, :3] @ axis[1])
            for path, _world in instances:
                wa = deep.get(f"{path}/{e.a}")
                wb = deep.get(f"{path}/{e.b}")
                if wa is None or wb is None:
                    continue
                rel_posed = (np.linalg.inv(np.array(wa, float).reshape(4, 4))
                             @ np.array(wb, float).reshape(4, 4))
                if _turned_about_axis(rel_saved, rel_posed, axis_a):
                    found.add(frozenset((e.a, e.b)))
                    break
        if found:
            out[part_path] = found
    return out


def _subgraph_is_movable(sub, subs, _seen=None, min_radius=None,
                         use_limit_joints=True, turning=None,
                         part_path=None, fasteners=None, *,
                         instance="", deep_solving=None, instance_subgraphs=None):
    """Does any internal mate edge -- at ANY nesting depth -- classify as a
    movable joint? Internal edges are judged in strict mode (sub-assembly
    fastener heuristics). Recurse through children whose motion is enabled
    in the parent.  A limit mate inside counts as movable: its plain
    DISTANCE/ANGLE edge alone classifies fixed.

    ``turning`` is :func:`observed_turning_pairs`' result and ``part_path``
    the key of ``sub`` in it; ``fasteners`` is the ``(extra, keep)`` fastener
    rule (None: off).  Together they decide which small bosses are exempt
    from the fastener radius cut-off (see :func:`classify_edge_auto`)."""
    _seen = _seen if _seen is not None else {part_path}
    deep_solving = deep_solving or {}
    instance_subgraphs = instance_subgraphs or {}
    turning = turning or {}
    if use_limit_joints and getattr(sub, "limit_joints", None):
        return True
    if any(c.fixed for c in sub.components):
        for mates in sub.assembly_mates.values():
            if use_limit_joints and any(m.travel is not None for m in mates):
                return True
            geo = classify_edge_geo([dict(m.model_dump(), assembly_datum=True) for m in mates])
            if geo is not None and geo[0] in _MOVABLE_TYPES:
                return True
    seen_turning = turning.get(part_path, ())
    hardware = _hardware_names(sub, fasteners)
    for e in sub.edges:
        rec = _edge_rec(e)
        rec["strict"] = True
        rec["strict_min_radius"] = min_radius
        _bearing_evidence(rec, frozenset((e.a, e.b)), hardware, fasteners,
                          seen_turning)
        if classify_edge_auto(rec)[0] in _MOVABLE_TYPES:
            return True
    for cs in sub.components:
        p = cs.part_path
        child = f"{instance}/{cs.name}"
        if (cs.is_subassembly and p in subs and p not in _seen
                and deep_solving.get(child, cs.solving) != "rigid"):
            if _subgraph_is_movable(
                    instance_subgraphs.get(child, subs[p]), subs,
                    _seen | {p}, min_radius,
                    use_limit_joints, turning, p, fasteners,
                    instance=child, deep_solving=deep_solving,
                    instance_subgraphs=instance_subgraphs):
                return True
    return False


def _expand_one(inst, sub, comps, adjacency, ground, deep=None, hidden=None,
                min_radius=None, use_limit_joints=True, limit_specs=None,
                turning=None, fasteners=None, deep_colors=None,
                *, weld_fasteners=True, keep_hidden=False, deep_solving=None,
                dropped_hidden=None):
    T = inst.world
    rigid = inst.solving == "rigid"
    turning = turning or set()
    hardware = _hardware_names(sub, fasteners)
    deep = deep or {}
    deep_colors = deep_colors or {}
    deep_solving = deep_solving or {}
    hidden = hidden or set()
    names = {cs.name for cs in sub.components}
    local_hidden = {name for name in names if f"{inst.name}/{name}" in hidden}
    anchors = local_hidden if keep_hidden else set()
    if not keep_hidden and not rigid:
        anchors = _hidden_anchors(
            sub, names, local_hidden, use_limit_joints, strict=True,
            min_radius=min_radius, hardware=hardware, fasteners=fasteners,
            turning=turning, weld_fasteners=weld_fasteners)
    print(f"      expanding sub-assembly '{inst.name}' "
          f"({len(sub.components)} children)")
    used_links = {c.link_name for c in comps}
    children, name_map, local_of, world_of = [], {}, {}, {}
    flexible = 0
    for cs in sub.components:
        gname = f"{inst.name}/{cs.name}"
        if gname in hidden and cs.name not in anchors:
            if dropped_hidden is not None:
                dropped_hidden.append(gname)
            continue
        ln = safe_name(f"{inst.link_name}__{cs.link_name}")
        base, i = ln, 1
        while ln in used_links:
            i += 1
            ln = f"{base}_{i}"
        used_links.add(ln)
        local = cs.world_matrix()
        composed = T @ local
        # a FLEXIBLE sub-assembly poses its internals differently per
        # instance: prefer the actual as-posed world captured from the root
        if gname in deep:
            actual = np.array(deep[gname], float).reshape(4, 4)
            if not np.allclose(actual, composed, atol=1e-6):
                flexible += 1
            world = actual
        else:
            world = composed
        # An outer component override covers all descendants. Otherwise keep
        # the occurrence's own appearance, including an explicit lack of one.
        color = inst.color
        if color is None:
            color = deep_colors.get(gname, getattr(cs, "color", None))
        solving = deep_solving.get(gname, cs.solving)
        if rigid and cs.is_subassembly:
            solving = "rigid"
        children.append(Component(
            name=gname, link_name=ln, part_path=cs.part_path,
            is_subassembly=cs.is_subassembly, world=world,
            fixed=False, dof=None, mesh_file=cs.mesh_file,
            material=cs.material, density=cs.density,
            appearance=getattr(cs, "appearance", None),
            color=color,
            sw_mass=cs.sw_mass, sw_com=cs.sw_com, sw_inertia=cs.sw_inertia,
            sw_mass_overridden=getattr(cs, "sw_mass_overridden", False),
            mass_inherited_from=getattr(cs, "mass_inherited_from", None),
            mass_target=getattr(cs, "mass_target", None),
            frame_only=cs.name in anchors or inst.frame_only,
            mass_only=getattr(cs, "mass_only", False),
            configuration=getattr(cs, "configuration", None),
            solving=solving,
            sub_anchor=bool(cs.fixed) or cs.name in sub.ground))
        datums = sub.assembly_mates.get(cs.name, ())
        direct = (m.model_dump() for m in datums if m.owners and m.owners[0] == cs.name)
        fixed_to_instance = (cs.fixed or (not datums and cs.name in sub.ground)
                             or _datum_is_rigid(direct))
        if rigid or fixed_to_instance:
            adjacency.fixed_to_frame[gname] = inst.name
        if fixed_to_instance:
            children[-1].frame_anchor_of = (inst.name, *inst.frame_anchor_of)
        name_map[cs.name] = gname
        local_of[cs.name] = local
        world_of[cs.name] = world
    if flexible:
        print(f"        ({flexible} children re-posed from the live "
              f"instance state -- flexible sub-assembly)")
    child_names = set(name_map.values())

    # internal edges -> world frame, instance-global names; classified in
    # strict mode (fastener-radius heuristics) at build time.  The mate
    # geometry is stored in the sub-assembly's SAVED frame; for a flexible
    # instance the joint moved with its child, so map sub-frame -> world
    # through one owning child:  M = world_actual(child) @ inv(local(child))
    def sub_to_world(a, b):
        for owner in (a, b):
            try:
                return world_of[owner] @ np.linalg.inv(local_of[owner])
            except Exception:
                continue
        return T

    adjacency.frames.add(inst.name)
    if not rigid:
        for part, mates in sub.assembly_mates.items():
            if part not in name_map:
                continue
            posed = sub_to_world(part, None)
            transformed = []
            for mate in mates:
                g = mate.model_dump()
                if len(g["points"]) != 2 or len(g["dirs"]) != 2:
                    continue
                for i, frame in enumerate((posed, T)):
                    R = frame[:3, :3]
                    g["points"][i] = (R @ g["points"][i] + frame[:3, 3]).tolist()
                    g["dirs"][i] = (R @ g["dirs"][i]).tolist()
                if g["travel"] is not None:
                    _rebase_assembly_travel(mate, g)
                if g["owners"] and g["owners"][0]:
                    g["owners"][0] = inst.name + "/" + g["owners"][0]
                transformed.append(g)
            adjacency.assembly_mates[(name_map[part], inst.name)] = transformed

    for e in (() if rigid else sub.edges):
        if e.a not in name_map or e.b not in name_map:
            continue
        rec = _transform_rec(_edge_rec(e), sub_to_world(e.a, e.b))
        rec["strict"] = True
        rec["strict_min_radius"] = min_radius
        _bearing_evidence(rec, frozenset((e.a, e.b)), hardware, fasteners,
                          turning)
        for g in rec["mates"]:
            g["owners"] = [f"{inst.name}/{o}" if o else ""
                           for o in g.get("owners", [])]
        adjacency[frozenset((name_map[e.a], name_map[e.b]))] = rec

    # limit mates authored inside the sub-assembly: same sub-frame -> world
    # mapping as its edges, so the slide/hinge axis follows a flexible pose.
    # Collected, not attached: a side may sit in a nested sub-assembly that
    # is expanded later (see from_graph)
    n_lim = 0
    sub_limits = getattr(sub, "limit_joints", None) or []
    for lj in (sub_limits if use_limit_joints and not rigid else []):
        if lj.a not in name_map or lj.b not in name_map:
            continue
        if limit_specs is not None:
            limit_specs.append(_limit_spec(lj, inst.name + "/",
                                           sub_to_world(lj.a, lj.b)))
        n_lim += 1
    if n_lim:
        print(f"        {n_lim} limit-mate joint(s) inside "
              f"(SolidWorks sliders/hinges)")

    # children mated to the sub-assembly ORIGIN are rigid w.r.t. each other.
    # The synthetic LOCK needs a mate RECORD (not just a type string) so the
    # global twist solve sees its rows -- otherwise grounded electronics
    # (RasPi PCB + headers) stay "free" globally despite being grounded.
    grounded = [name_map[g] for g in sub.ground if g in name_map and
                (g not in sub.assembly_mates or adjacency.fixed_to_frame.get(name_map[g]) == inst.name)]
    if rigid and children:
        # Weld every child at its saved pose, including disconnected parts.
        anchor = next((c for c in children if c.sub_anchor), children[0])
        grounded = [anchor.name] + [c.name for c in children if c is not anchor]
    for i in range(1, len(grounded)):
        key = frozenset((grounded[0], grounded[i]))
        adjacency.setdefault(key, {
            "types": ["LOCK"], "axis": None,
            "mates": [{"type": "LOCK", "etypes": [], "points": [],
                       "dirs": [], "radii": [], "owners": []}]})

    def child_of_owner(owner):
        # inst.name itself may contain '/' once expansion nests, so match
        # by prefix, not by first path segment
        pre = inst.name + "/"
        if owner and owner.startswith(pre):
            tail = owner[len(pre):].split("/")[0]
            cand = pre + tail
            if cand in child_names:
                return cand
        return None

    def nearest_child(point):
        return min(children, key=lambda c: float(
            np.sum((c.world[:3, 3] - np.asarray(point, float)) ** 2))).name

    # An outer mate on a nested part follows that part through expansion.
    # A mate on the expanded instance's own geometry stays on its frame node.
    for (part, frame), mates in list(adjacency.assembly_mates.items()):
        if part != inst.name:
            continue
        del adjacency.assembly_mates[(part, frame)]
        for g in mates:
            owner = next(iter(g.get("owners", ())), "")
            target = child_of_owner(owner) or inst.name
            adjacency.assembly_mates.setdefault((target, frame), []).append(g)

    # top-level edges that touched the collapsed instance -> per-child edges
    for key in [k for k in list(adjacency) if inst.name in k]:
        rec = adjacency.pop(key)
        others = [x for x in key if x != inst.name]
        if not others:
            continue
        other = others[0]
        groups, leftovers = {}, []
        for g in rec.get("mates", []):
            target = None
            for o in g.get("owners", []):
                target = child_of_owner(o)
                if target:
                    break
            (groups.setdefault(target, []) if target else leftovers) \
                .append(g)
        if leftovers:
            if groups:
                tgt = max(groups, key=lambda t: len(groups[t]))
            else:
                pts = [p for g in leftovers for p in g.get("points", [])]
                point = np.mean(np.asarray(pts, float), axis=0) if pts else inst.world[:3, 3]
                holders = [c for c in children if inst.name in c.frame_anchor_of]
                if sub.assembly_mates and holders:
                    tgt = min(holders, key=lambda c: np.linalg.norm(c.world[:3, 3] - point)).name
                else:
                    tgt = nearest_child(point)
            groups.setdefault(tgt, []).extend(leftovers)
        for tgt, gs in groups.items():
            rec2 = adjacency.setdefault(
                frozenset((tgt, other)),
                {"types": [], "axis": None, "mates": []})
            for g in gs:
                rec2["types"].append(g["type"])
                rec2["mates"].append(g)
                if rec2["axis"] is None and g["type"] == "CONCENTRIC" \
                        and g.get("dirs"):
                    d = np.asarray(g["dirs"][0], float)
                    if np.linalg.norm(d) > 1e-9:
                        rec2["axis"] = (np.asarray(g["points"][0], float), d)

    comps = [c for c in comps if c.name != inst.name] + children
    if inst.name in ground:
        # the instance was grounded as a whole; what stays put inside it is
        # the child fixed to its frame, which need not be the nearest one
        ground.discard(inst.name)
        anchors = [c.name for c in children if c.sub_anchor]
        ground.update(anchors or [nearest_child(inst.world[:3, 3])])
    return comps, adjacency, ground


def _expand_subassemblies(graph, comps, adjacency, ground,
                          expand=None, no_expand=None,
                          force_no_expand=None, min_radius=None,
                          use_limit_joints=True, limit_specs=None,
                          fasteners=(None, None), force_expand=None,
                          *, weld_fasteners=True, keep_hidden=False,
                          solving=None, locks=None, dropped_hidden=None):
    """Expand instances whose internals move.  The limit mates inside them
    are appended to ``limit_specs`` for :func:`from_graph` to attach.

    ``expand``/``no_expand`` are case-insensitive substring overrides from the
    joint config. ``force_no_expand`` is an exact-name hold list used by
    auto-applied SW2URDF link components; explicit ``expand`` still wins.
    ``force_expand`` is an exact-name list of instances that must open
    because a SW2URDF link names a component inside them; it wins over
    everything else.
    """
    subs = getattr(graph, "subassemblies", None) or {}
    if not subs:
        return comps, adjacency, ground
    if not isinstance(adjacency, MateAdjacency):
        pairs = adjacency
        adjacency = MateAdjacency()
        adjacency.update(pairs)
    expand = [s.lower() for s in (expand or [])]
    no_expand = [s.lower() for s in (no_expand or [])]
    force_no_expand = {s.lower() for s in (force_no_expand or [])}
    force_expand = {s.lower() for s in (force_expand or [])}
    movable = {}
    deep_solving = {**graph.deep_solving, **(solving or {})}
    instance_subgraphs = {}
    if locks:
        for part, instances in _subassembly_instances(graph).items():
            if part not in subs:
                continue
            for instance, _ in instances:
                if instance in locks:
                    instance_subgraphs[instance] = apply_locks(
                        subs[part], instance, locks[instance])
    turning = observed_turning_pairs(graph, fasteners)
    hidden = set(getattr(graph, "hidden", None) or [])
    empty_noted = set()

    def want(inst):
        if inst.frame_only and not keep_hidden:
            return False
        nm = inst.name.lower()
        if nm in force_expand and subs.get(inst.part_path) is not None:
            return True
        if any(s in nm for s in no_expand):
            return False
        if nm in force_no_expand and not any(s in nm for s in expand):
            return False
        sub = subs.get(inst.part_path)
        if sub is None:
            return False
        # every part suppressed, or its file missing: nothing to expand into
        if all(f"{inst.name}/{cs.name}" in hidden for cs in sub.components):
            if inst.name not in empty_noted:
                empty_noted.add(inst.name)
                print(f"      sub-assembly '{inst.name}' has no loaded parts "
                      "(suppressed or missing in the CAD); kept whole")
            return False
        if any(s in nm for s in expand):
            return True
        if inst.solving == "rigid":
            return False
        # Instances of the same document may have different nested settings.
        key = inst.name if deep_solving or instance_subgraphs else inst.part_path
        if key not in movable:
            movable[key] = _subgraph_is_movable(
                instance_subgraphs.get(inst.name, sub), subs, min_radius=min_radius,
                use_limit_joints=use_limit_joints, turning=turning,
                part_path=inst.part_path, fasteners=fasteners,
                instance=inst.name, deep_solving=deep_solving,
                instance_subgraphs=instance_subgraphs)
        return movable[key]

    deep = getattr(graph, "deep_worlds", None) or {}
    deep_colors = getattr(graph, "deep_colors", None) or {}
    while True:
        inst = next((c for c in comps if c.is_subassembly and want(c)), None)
        if inst is None:
            return comps, adjacency, ground
        comps, adjacency, ground = _expand_one(
            inst, instance_subgraphs.get(inst.name, subs[inst.part_path]),
            comps, adjacency, ground,
            deep=deep, hidden=hidden, min_radius=min_radius,
            use_limit_joints=use_limit_joints, limit_specs=limit_specs,
            turning=turning.get(inst.part_path), fasteners=fasteners,
            deep_colors=deep_colors, weld_fasteners=weld_fasteners,
            keep_hidden=keep_hidden, deep_solving=deep_solving,
            dropped_hidden=dropped_hidden)


# ====================================================================
# Build (no SolidWorks): GraphState + config -> RobotModel
# ====================================================================

def apply_link_overrides(comps, config, warn=True, index=None):
    """Apply the per-link config overrides to ``comps``.

    The sections are ``densities:``, ``masses:``, ``mass_only:``,
    ``frame_only:`` and ``collision:``.  Each key resolves to one link
    through :class:`~.linkref.LinkIndex`, as ``colors:`` does: the link's
    key, its SolidWorks name, an old key, its URDF name or the mesh only it
    uses.  A key naming several links (a shared mesh) or a part inside a
    link applies to none, with a warning.

    Factored out because it runs TWICE: once over the extracted components,
    and again over the links ``mirror_limbs`` generates, which do not exist
    yet on the first pass.  Without the second pass a mass or a frame-only
    tick the web editor writes for a generated link is accepted and silently
    does nothing -- the editor cannot tell a generated link from a real one.

    Parameters
    ----------
    comps : list of Component
        The components to set.
    config : dict or None
        The joint config.
    warn : bool
        Print the notes and warnings; False on the second pass, where most
        keys name a link set on the first.
    index : LinkIndex, optional
        The index the keys resolve in; a key resolving to a link not in
        ``comps`` is skipped.  Default: an index of ``comps`` alone, which
        knows no URDF names.
    """
    from .linkref import component_index

    report = print if warn else None

    def warn_(msg):
        if warn:
            print(msg)

    if index is None:
        index = component_index(comps)
    by_ln = {c.link_name: c for c in comps}

    def section_map(name):
        raw = config.get(name) if config else None
        if not raw:
            return {}
        if not isinstance(raw, dict):
            warn_(f"      WARN: {name}: expected a mapping of link to value")
            return {}
        return {key: value for key, value
                in index.resolve_map(raw, name, report=report).items()
                if key in by_ln}

    def section_list(name):
        raw = config.get(name) if config else None
        if not raw:
            return []
        if not isinstance(raw, (list, tuple)):
            warn_(f"      WARN: {name}: expected a list of links")
            return []
        return [key for key in index.resolve_keys(raw, name, report=report)
                if key in by_ln]

    # per-link density overrides (kg/m^3) -- the web editor's material
    # setting; wins over the part's SolidWorks material
    for key, v in section_map("densities").items():
        c = by_ln[key]
        # the solid's volume is SolidWorks mass / SolidWorks density,
        # so take it while ``density`` is still the CAD material's
        # (once: a second pass sees the overridden density)
        if not c.density_override and c.sw_volume is None:
            c.sw_volume = solidworks_solid_volume(c)
        c.density = float(v)
        # explicit density => mass is this density x the solid's
        # volume, not the SolidWorks value computed with the CAD
        # material (see urdf_writer._inertial_xml)
        c.density_override = True

    # per-link target mass (kg) -- the web editor's direct-weight setting.
    # Mutually exclusive with a density override: a target mass rescales the
    # inertial to an exact weight, so clear any density override on the same
    # link (mass wins).  Consumed in urdf_writer._inertial_xml via
    # skrobot.utils.inertia.rescale_inertial_to_mass.
    for key, v in section_map("masses").items():
        c = by_ln[key]
        try:
            m = float(v)
        except (TypeError, ValueError):
            warn_(f"      WARN: masses: '{key}' -> {v!r} is not a number")
            continue
        if not (m > 0):
            warn_(f"      WARN: masses: '{key}' -> {m} is not positive")
            continue
        c.mass_target = m
        c.density_override = False   # mass wins over any density override

    if config and "inertial" in config:
        if not isinstance(config["inertial"], dict):
            raise InertialOverrideError("inertial must map link names to overrides")
        validated = {key: normalize_inertial_override(fields)
                     for key, fields in config["inertial"].items()}
        for key, values in index.resolve_map(validated, "inertial", report=report).items():
            if key in by_ln:
                by_ln[key].cad_inertial = values

    # mass-only links: keep the weight, drop the geometry.  The only-fixed
    # check happens in build_model, once the tree (and so each part's joint)
    # is known.
    for key in section_list("mass_only"):
        by_ln[key].mass_only = True

    # frame-only links: a CAD-only part (dummy axis / locator) whose shape
    # and weight are both fictional -- keep the frame, drop everything else.
    # No only-fixed check, a dummy part is just as fictional when it sits on
    # a revolute joint.
    for key in section_list("frame_only"):
        c = by_ln[key]
        c.frame_only = True
        # a frame carries no weight: drop any mass/density override that
        # would otherwise fight the empty <inertial>
        c.mass_target = None
        c.mass_only = False

    # per-link collision geometry (`collision:`); a malformed entry raises
    from .collision import apply_collision_config
    apply_collision_config(comps, config, warn=warn, index=index)


def resolve_mimic_masters(joints, joint_names=None, index=None):
    """Point every ``mimic`` at its master's joint id.

    A joint config names a mimic's master by joint id (the row's ``name:``,
    else ``parent__child``: the key ``joint_names:`` uses), and the URDF
    writer maps that id to the emitted name, so the reference follows the
    master through a rename.  Other references resolve through
    :class:`~.jointref.JointIndex`: the row's pair written the other way
    round (a row reversed after the mimic was written; with a note), and a
    ``joint_names:`` display name of exactly one joint (the form an older
    editor wrote).  A master that names no joint of the model is reported,
    not dropped.

    Parameters
    ----------
    joints : list of Joint
        The model's joints; a resolved ``mimic`` dict is replaced, not
        mutated in place.
    joint_names : dict, optional
        The config's ``joint_names:`` renames (joint id -> display name).
    index : JointIndex, optional
        The index of ``joints`` with ``joint_names``; built when omitted.

    Returns
    -------
    list of tuple of str
        ``(follower, master)`` for each mimic whose master names no joint.
    """
    if index is None:
        from .jointref import JointIndex
        index = JointIndex.from_joints(joints, joint_names)
    multi_dof = {j.name for j in joints if j.jtype in ("planar", "floating")}
    dangling = []
    for j in joints:
        mimic = getattr(j, "mimic", None)
        if not mimic or not mimic.get("joint"):
            continue
        master = str(mimic["joint"])
        m = index.match(master)
        if m.key in multi_dof:
            print(f"      WARN: joint {j.name!r} cannot mimic multi-DOF joint {master!r}")
            j.mimic = None
            continue
        if m.how == "key":
            continue
        if m.key is not None:
            if m.note:
                print(f"      note: joint '{j.name}' mimic: {m.note}")
            j.mimic = dict(mimic, joint=m.key)
            continue
        dangling.append((j.name, master))
        why = (m.note if m.how == "ambiguous" else
               "neither a joint id nor a joint_names: display name")
        print(f"      !!! WARN: joint '{j.name}' mimics '{master}', which "
              f"names no joint of this model ({why}); its <mimic> points at "
              f"a missing joint and simulators will refuse the model -- fix "
              f"the mimic's `joint:` in the joint config")
    return dangling


def graph_with_joint_settings(graph, config=None, **kwargs):
    """Build the mate graph using the settings shared by export and detection."""
    cfg = config or {}
    return from_graph(
        graph, expand=cfg.get("expand"), no_expand=cfg.get("no_expand"),
        strict_min_radius_cfg=cfg.get("strict_min_radius"),
        use_limit_joints=cfg.get("use_limit_joints", True),
        fasteners=(cfg.get("fastener"), cfg.get("not_fastener")),
        weld_fasteners=cfg.get("weld_fasteners", True),
        keep_hidden=bool(cfg.get("keep_hidden", False)),
        motion_config=config, **kwargs)


def weld_configured_fasteners(comps, adjacency, config=None):
    """Keep standard hardware rigid when classifying joints from the graph."""
    cfg = config or {}
    if not cfg.get("weld_fasteners", True):
        return
    extra, keep = cfg.get("fastener"), cfg.get("not_fastener")
    fastener_names = set()
    for c in comps:
        if is_fastener_part(c.name, c.part_path, extra=extra, keep=keep):
            c.is_fastener = True
            fastener_names.add(c.name)
    if fastener_names:
        for key, rec in adjacency.items():
            if any(n in fastener_names for n in key):
                rec["fastener"] = True
        print(f"      fasteners welded fixed: {len(fastener_names)} "
              f"parts (screws/nuts/washers/pins)")


def _config_link_index(comps, config, base_link, root_link_name):
    """The :class:`~.linkref.LinkIndex` of ``comps`` with their URDF names.

    Parameters
    ----------
    comps : list of Component
    config : dict or None
        The joint config (its ``link_names:``).
    base_link : str
        The root component's link name.
    root_link_name : str
        The root link's emitted name; empty keeps ``base_link``.

    Returns
    -------
    LinkIndex
    """
    from .linkref import component_index
    from .urdf_writer import component_output_names

    outputs = component_output_names(
        comps, base_link, root_link_name or base_link,
        (config or {}).get("link_names") or {})
    return component_index(comps, outputs)


class AllLinksExcludedError(ValueError):
    """The configured exclusions leave no link to use as the root."""


def build_model(graph, robot_name=None, base_hint=None, config=None,
                exclude=None, meshes_dir=None, *, force_expand=()):
    robot_name = robot_name or graph.robot_name
    exclude = list(exclude or [])
    if config and config.get("exclude"):
        exclude += list(config["exclude"])

    sw2_mode = "auto"
    if config and config.get("sw2urdf_config") is not None:
        sw2_mode = str(config.get("sw2urdf_config")).strip().lower() or "auto"
    # YAML reads a bare `off:` as the boolean False (and `on:`/`yes:` as True),
    # so `sw2urdf_config: off` -- the spelling the generated joints.yaml
    # documents -- arrived here as 'false', was rejected as unknown, and the
    # embedded config stayed applied.
    sw2_mode = {"false": "off", "true": "auto"}.get(sw2_mode, sw2_mode)
    if sw2_mode not in ("auto", "off", "require", "sw2urdf_compat"):
        print(f"      WARN: sw2urdf_config={sw2_mode!r} is unknown; using 'auto'")
        sw2_mode = "auto"
    # 'sw2urdf_compat' migrates the add-in's OWN output: it only has meaning
    # payload route (the other routes reconstruct from geometry and have no
    # authored sign or inertial to copy), so it implies 'require'.
    sw2_compat = sw2_mode == "sw2urdf_compat"

    sw2_present = detect_sw2urdf_reference_geometry(
        graph.components,
        graph.coordinate_systems,
        graph.reference_axes,
    )
    sw2_marker = str(getattr(graph, "sw2urdf_marker", "") or "").strip() or None
    sw2_payload_xml = str(
        getattr(graph, "sw2urdf_config_xml", "") or "").strip() or None
    sw2cfg = None
    sw2_link_names = None
    sw2_force_no_expand = None
    sw2_force_expand = None
    sw2_route = None
    if sw2_compat and not sw2_payload_xml:
        raise RuntimeError(
            "sw2urdf_config=sw2urdf_compat needs the add-in's embedded "
            "configuration payload in the parent assembly. Re-extract an "
            "annotated parent, or use 'auto' to reuse nested annotations "
            "or reconstruct from reference geometry.")
    if sw2_mode != "off":
        payload = parse_sw2urdf_payload(sw2_payload_xml) if sw2_payload_xml else None
        payload = compose_nested_payloads(
            payload, graph.components,
            subassemblies=getattr(graph, "subassemblies", None),
            part_payloads=getattr(graph, "part_sw2urdf_config_xml", None),
            part_coordinate_systems=getattr(graph, "part_coordinate_systems", None),
            pid_names=getattr(graph, "sw2urdf_pid_names", None),
            deep_worlds=getattr(graph, "deep_worlds", None),
        )
        if payload is not None or sw2_payload_xml:
            if payload is not None:
                sw2cfg = reconstruct_sw2urdf_config_from_payload(
                    payload,
                    graph.components,
                    graph.coordinate_systems,
                    graph.reference_axes,
                    subassemblies=getattr(graph, "subassemblies", None),
                    compat=sw2_compat,
                    pid_names=getattr(graph, "sw2urdf_pid_names", None),
                    deep_worlds=getattr(graph, "deep_worlds", None),
                    part_coordinate_systems=getattr(
                        graph, "part_coordinate_systems", None),
                    part_reference_axes=getattr(
                        graph, "part_reference_axes", None),
                )
            if sw2cfg is not None:
                sw2_route = "payload"
            elif sw2_compat:
                raise RuntimeError(
                    "sw2urdf_config=sw2urdf_compat but the embedded SW2URDF "
                    "could not be reconstructed (see the warnings above); the "
                    "other routes cannot reproduce the add-in's own output")
            else:
                print("      !!! SW2URDF payload route failed; "
                      "trying other routes")
    explicit_mapping = (config or {}).get("sw2urdf_mapping")
    if sw2_mode != "off" and sw2cfg is None and explicit_mapping is not None:
        from .sw2urdf_import.naming import reconstruct_explicit_mapping

        sw2cfg = reconstruct_explicit_mapping(
            explicit_mapping, graph.components, graph.edges,
            lambda ref: resolve_cad_frame(graph, ref),
            lambda ref: _resolve_cad_axis(graph, ref),
        )
        sw2_route = "explicit mapping"
    if sw2_mode != "off" and sw2cfg is None:
        sw2cfg = reconstruct_sw2urdf_config(
            graph.components,
            graph.coordinate_systems,
            graph.reference_axes,
            graph.edges,
            graph.ground,
        )
        if sw2cfg is not None:
            sw2_route = "name"
        if sw2cfg is None and sw2_marker is not None:
            print("      !!! SW2URDF marker found; name route failed, "
                  "trying geometric reconstruction")
            sw2cfg = reconstruct_sw2urdf_config_geometric(
                graph.components,
                graph.coordinate_systems,
                graph.reference_axes,
                graph.edges,
                graph.ground,
            )
            if sw2cfg is not None:
                sw2_route = "geometric"
    # post-processing runs for whichever route produced the mapping
    if sw2_mode != "off":
        if sw2cfg is None:
            if sw2_mode == "require":
                if sw2_marker is not None:
                    raise RuntimeError(
                        "sw2urdf_config=require but the embedded SW2URDF "
                        "mapping could not be reconstructed by any route")
                raise RuntimeError(
                    "sw2urdf_config=require but embedded SW2URDF mapping "
                    "could not be reconstructed")
            if sw2_marker is not None:
                print("      !!! SW2URDF marker found but reconstruction "
                      "failed in every applicable route; falling back to "
                      "normal mate inference")
            elif sw2_present:
                print("      !!! SW2URDF config detected but reconstruction "
                      "failed; falling back to normal mate inference")
        else:
            try:
                sw2_link_names = _sw2urdf_sanitized_link_names(
                    sw2cfg, graph.components)
            except ValueError as e:
                if sw2_route == "explicit mapping":
                    raise ValueError(f"sw2urdf_mapping: {e}") from e
                if sw2_mode in ("require", "sw2urdf_compat"):
                    raise RuntimeError(
                        f"sw2urdf_config={sw2_mode} but " + str(e)) from e
                print("      !!! SW2URDF config warning: "
                      f"{e}; falling back to normal mate inference")
                sw2cfg = None
                sw2_link_names = None
            if sw2cfg is not None:
                _sw2urdf_print_mapping(sw2cfg, route=sw2_route or "name")
                sw2_force_no_expand = set(sw2cfg["links"])
                for rec in sw2cfg["links"].values():
                    sw2_force_no_expand.update(
                        rec.get("extra_components") or [])
                # a link naming a component inside a sub-assembly: open
                # every sub-assembly on its instance path (#69)
                sw2_force_expand = {
                    name.rsplit("/", i)[0]
                    for name in sw2_force_no_expand
                    for i in range(1, name.count("/") + 1)}
                if sw2_force_expand:
                    print("      SW2URDF config: expanding "
                          f"{len(sw2_force_expand)} sub-assembly instance(s) "
                          "that hold configured links: "
                          + ", ".join(sorted(sw2_force_expand)))
                exp = [s.lower() for s in
                       ((config.get("expand") if config else None) or [])]
                if exp:
                    overridden = sorted(
                        name for name in sw2_force_no_expand
                        if any(s in name.lower() for s in exp))
                    if overridden:
                        print("      SW2URDF config: user `expand:` override "
                              "keeps expansion for: "
                              + ", ".join(repr(x) for x in overridden))

    dropped_hidden = []
    base_held = []         # limit mates on excluded parts that nothing holds
    comps, adjacency, ground = graph_with_joint_settings(
        graph, config, exclude=exclude,
        force_no_expand=sw2_force_no_expand,
        force_expand=set(sw2_force_expand or ()) | set(force_expand),
        base_held_out=base_held, dropped_hidden=dropped_hidden)

    if sw2cfg is not None and sw2_link_names is not None:
        # links the configuration defines by a coordinate system alone
        comps = comps + _sw2urdf_frame_components(sw2cfg, sw2_link_names)
        for c in comps:
            ln = sw2_link_names.get(c.name)
            if ln:
                c.link_name = ln

    if sw2_compat and sw2cfg is not None:
        _apply_sw2urdf_inertials(comps, sw2cfg)

    # Joints the source DECLARED (a CAD joint feature, a user, an agent) are
    # taken as given for their pair; only the remaining pairs are inferred.
    # `use_declared_joints: false` ignores them and infers everything.
    if config is None or config.get("use_declared_joints", True):
        apply_declared_joints(comps, adjacency,
                              getattr(graph, "joints", None) or [])

    # Standard hardware (screws/nuts/washers/pins) welds RIGIDLY to whatever it
    # fastens: tag it so its concentric-into-tapped-hole mate is never read as a
    # hinge.  On by default; `weld_fasteners: false` keeps the old behaviour,
    # `fastener:`/`not_fastener:` tune the match.
    weld_configured_fasteners(comps, adjacency, config)

    # CAD reference axes as a PER-JOINT override: `axis_joints:` says which
    # pair each axis belongs to.  Skipped when an SW2URDF route already
    # supplied the tree (its axes come from the same features, via the
    # author's own mapping).
    ra_mode = str((config or {}).get("reference_axes") or "auto").strip().lower()
    # YAML reads a bare `off:` as the boolean False
    ra_mode = {"false": "off", "true": "auto"}.get(ra_mode, ra_mode)
    if ra_mode not in ("auto", "off"):
        print(f"      WARN: reference_axes={ra_mode!r} is unknown; using 'auto'")
        ra_mode = "auto"
    if ra_mode != "off" and sw2cfg is None:
        apply_reference_axis_overrides(
            comps, adjacency, graph.reference_axes,
            (config or {}).get("axis_joints"))

    if config and config.get("force_fixed"):
        # weld these edges and REBUILD the auto tree around them (editing a
        # type in the joints list keeps the old tree shape; this re-routes)
        alias = {}
        for c in comps:
            alias[c.name] = c.name
            alias[c.link_name] = c.name
        for pair in config["force_fixed"]:
            a, b = alias.get(str(pair[0])), alias.get(str(pair[1]))
            key = frozenset((a, b)) if a and b else None
            if key in adjacency:
                adjacency[key]["force_fixed"] = True
                print(f"      force_fixed: {pair[0]} -- {pair[1]}")
            else:
                print(f"      WARN: force_fixed edge not found: {pair}")

    # frame-only links the config declares by coordinate system (`frames:`)
    frame_rows, frame_root = [], None
    if config and config.get("frames"):
        frame_comps, frame_rows, frame_root = config_frame_links(
            graph, comps, config["frames"])
        comps = comps + frame_comps
    if exclude and not comps:
        raise AllLinksExcludedError("cannot delete every link")

    directed = None
    root_rpy = None
    ports = []
    root_link_name = "base_link"
    user_rows = list((config or {}).get("joints") or [])
    row_index = {id(r): i for i, r in enumerate(user_rows)}
    user_rows = frame_rows + user_rows
    if config:
        base_hint = base_hint or config.get("base") or frame_root
        if sw2cfg is None:
            directed = resolve_directed(comps, user_rows, adjacency,
                                        row_index=row_index)
        root_rpy = config.get("root_rpy")
        if "root_link_name" in config:
            # falsy -> keep the component's own link name (no rename)
            root_link_name = config.get("root_link_name") or ""

    sw2_bound = {}
    if sw2cfg is not None:
        # a SW2URDF link names a component this build expanded (a variant,
        # or a user `expand:`): its joints move to the parts that carry them
        sw2_raw = _sw2urdf_directed_joints(sw2cfg)
        sw2_directed, sw2_bound = _sw2urdf_rebind_expanded(
            comps, sw2_raw, adjacency)
        # a joints.yaml row restating a SW2URDF joint (the generated template
        # names its links) takes the parts that joint was bound to; resolved
        # on its own it could land on another part of an expanded link
        claimed, user_rows = _sw2urdf_claim_rows(
            sw2cfg, sw2_raw, sw2_directed, user_rows)
        sw2_directed = sw2_directed + _sw2urdf_rigid_members(
            comps, sw2cfg, sw2_directed, sw2_bound)
        if config:
            directed = claimed + resolve_directed(comps, user_rows,
                                                  adjacency,
                                                  row_index=row_index)
        # component-less config links become ports (empty dummy links); their
        # pose is the authored frame expressed in the parent link's anchor
        for fl in sw2cfg.get("frame_links") or []:
            parent_comp = fl["parent_component"]
            parent_rec = sw2cfg["links"].get(parent_comp) or {}
            parent_anchor = np.asarray(
                parent_rec.get("origin", np.eye(4)), float).reshape(4, 4)
            rel = matrix_relative(parent_anchor,
                                  np.asarray(fl["origin"], float))
            xyz, rpy = matrix_to_xyz_rpy(rel)
            parent_comp = sw2_bound.get(parent_comp, parent_comp)
            parent_link = next((c.link_name for c in comps
                                if c.name == parent_comp), None)
            if parent_link is None:
                print(f"      WARN: frame link {fl['link_name']!r} parent "
                      f"{parent_comp!r} is not in the model; skipping")
                continue
            ports.append(Port(name=safe_name(fl["link_name"]),
                              parent_link=parent_link,
                              xyz=list(xyz), rpy=list(rpy),
                              joint_name=safe_name(fl["joint_name"] or ""),
                              cad_frame=fl.get("origin_name")))
        base_hint = sw2_bound.get(sw2cfg["root_link"], sw2cfg["root_link"])
        directed, replaced = _sw2urdf_merge_directed(
            sw2_directed, directed or [])
        print("      SW2URDF config: using directed revolute tree "
              f"({len(directed)} joints)")
    base_hint = base_hint or getattr(graph, "base", None)
    if not base_hint and sw2_mode != "off" and sw2_marker and sw2cfg is None:
        fixed_components = [c for c in comps if c.fixed]
        if len(fixed_components) == 1:
            base_hint = fixed_components[0].name
        else:
            origin = next((cs for cs in graph.coordinate_systems
                           if cs.name == "Origin_global"), None)
            if origin is not None:
                point = origin.document_from_frame_matrix()[:3, 3]
                distances = sorted((np.linalg.norm(c.world[:3, 3] - point), c.name)
                                   for c in comps)
                if distances and (len(distances) == 1
                                  or distances[1][0] - distances[0][0]
                                      > SW2URDF_BASE_TIE_TOLERANCE):
                    base_hint = distances[0][1]
        if base_hint:
            print(f"      base from SW2URDF marker: {base_hint} (authored tree not used)")
    root_z_offset = (config.get("root_z_offset", 0.0) if config else 0.0)
    root_xyz = (config.get("root_xyz") if config else None)

    base = choose_base(comps, ground, base_hint, adjacency)
    print(f"      base link: {base.link_name}")
    if base_held:
        attach_base_held_limits(adjacency, base, base_held)
    # the per-link sections and the ports name links as the URDF will (the
    # root's `base_link`, a `link_names:` rename), so they are resolved once
    # the root is known
    link_index = _config_link_index(comps, config, base.link_name,
                                    root_link_name)
    apply_link_overrides(comps, config, index=link_index)
    if config:
        # the config's ports come before the SW2URDF frame links
        ports = resolve_ports(comps, config.get("ports"),
                              index=link_index) + ports
    closures_out = []
    # authored link frames (CoordSys) -> anchors, so the URDF comes out in
    # the frames the SW2URDF config declares
    anchor_frames = {}
    authored_name = None
    if sw2cfg is not None:
        for comp, rec in sw2cfg["links"].items():
            bound = sw2_bound.get(comp, comp)
            origin_name = rec.get("origin_name")
            if origin_name or rec.get("origin_from_instance"):
                anchor_frames[bound] = rec["origin"]
            if origin_name and bound == base.name:
                authored_name = origin_name
        if anchor_frames:
            print(f"      SW2URDF config: {len(anchor_frames)} authored link "
                  "frame(s) used as anchors")
    if base.name == frame_root:
        anchor_frames[base.name] = base.world
        authored_name = base.link_name
    if authored_name is None:
        # The same conventional assembly frames may be present without an
        # SW2URDF tree, for example when mates determine the joints.
        for name in ("Origin_global", "base_origin"):
            coord = next((cs for cs in graph.coordinate_systems if cs.name == name), None)
            if coord is not None:
                anchor_frames[base.name] = coord.document_from_frame_matrix()
                authored_name = coord.name
                break
    up_axis = str((config or {}).get("up_axis", "y")).lower()
    if up_axis not in _VALID_UP_AXES:
        raise ValueError(f"up_axis must be 'y' or 'z', got {up_axis!r}")
    if authored_name is not None:
        if up_axis == "z":
            print(f"      WARN: up_axis: z ignored for authored base frame {authored_name!r}")
        if root_rpy or root_xyz or root_z_offset:
            print(f"      WARN: root pose offsets ignored for authored base frame {authored_name!r}")
        up_axis = "y"
    anchors = {}
    joints = build_tree(comps, adjacency, base, directed=directed,
                        root_rpy=root_rpy, root_z_offset=root_z_offset,
                        root_xyz=root_xyz, closures_out=closures_out,
                        anchor_frames=anchor_frames, anchors_out=anchors,
                        up_axis=up_axis,
                        rigid=(config or {}).get("solving", {}).get(TOP_LEVEL) == "rigid")

    mapping = _root_axis_mapping(anchors[base.name])
    if authored_name is not None:
        root_frame = f"authored base frame {authored_name!r} (no extra rotation); URDF {mapping}"
    else:
        rule = "up_axis: z" if up_axis == "z" else "assembly axes"
        root_frame = f"URDF {mapping} ({rule})"
    print(f"      root frame: {root_frame}")

    # Named CAD coordinate systems -> frame-only links.  Done here, not with the
    # config ports above, because the pose is expressed in the owning link's
    # ANCHOR frame -- which only exists once the tree is built.
    cs_mode = "auto"
    if config and config.get("coordinate_system_links") is not None:
        cs_mode = config.get("coordinate_system_links")
    consumed = set()
    if sw2cfg is not None:
        consumed = {rec.get("origin_name") for rec in sw2cfg["links"].values()
                    if rec.get("origin_name")}
    taken = {p.name for p in ports}
    cad_ports = [p for p in coordinate_system_ports(
        graph, comps, joints, anchors, base, mode=cs_mode, consumed=consumed)
        if p.name not in taken]
    if cad_ports:
        print(f"      CAD coordinate systems: {len(cad_ports)} frame-only "
              f"link(s) -- " + ", ".join(f"{p.name} on {p.parent_link}"
                                         for p in cad_ports))
        ports = list(ports) + cad_ports

    # a joint the SW2URDF configuration defines was authored, not inferred
    # from mates: it stays as the author set it
    authored = ({safe_name(str(j["name"])) for j in sw2cfg["joints"]
                 if j.get("name")} if sw2cfg is not None else set())
    # every movable joint is tagged with how likely a motor turns it, for
    # the editor to list the likely ones first; nothing changes unless
    # actuated_joints_only asks for it
    review_joint_drives(joints, comps, adjacency,
                        extra=(config or {}).get("actuators"),
                        keep=(config or {}).get("not_actuator"),
                        authored=authored)
    if config and config.get("actuated_joints_only"):
        keep_actuated_joints(joints, comps, adjacency,
                             extra=config.get("actuators"),
                             keep=config.get("not_actuator"),
                             authored=authored)

    print(f"      joint types: {_joint_type_summary(joints)}")

    # mass-only is valid only on a FIXED child (its inertial lumps into the fixed
    # parent on export); a movable or root link must keep its geometry, so clear
    # the flag there and say why rather than emit an invisible movable link.
    if any(c.mass_only for c in comps):
        parent_jtype = {j.child: j.jtype for j in joints}
        for c in comps:
            if c.mass_only and parent_jtype.get(c.link_name) != "fixed":
                why = ("it is the base link" if c.link_name == base.link_name
                       else f"its joint is '{parent_jtype.get(c.link_name)}', "
                            f"not fixed")
                print(f"      WARN: mass_only ignored for '{c.link_name}': {why}")
                c.mass_only = False

    name2link = {c.name: c.link_name for c in comps}
    detected = []
    for key, rec in adjacency.items():
        a, b = tuple(key)
        if a in name2link and b in name2link:
            jt, ax = classify_edge(rec.get("types", []), rec.get("axis"))
            detected.append({"between": [name2link[a], name2link[b]],
                             "mates": rec.get("types", []), "suggested": jt})
    # carry the meshes so the URDF writer can reference them
    for c in comps:
        if c.mesh_file is None:
            for cs in graph.components:
                if cs.name == c.name:
                    c.mesh_file = cs.mesh_file
                    break
    n_ports = ", ".join(p.name for p in ports)
    if ports:
        print(f"      output ports: {n_ports}")
    lumped = []
    configured_components = set()
    if sw2cfg is not None:
        by_comp = {c.name: c.link_name for c in comps}
        for anchor, rec in sw2cfg["links"].items():
            configured_components.add(sw2_bound.get(anchor, anchor))
            for member in rec.get("extra_components") or []:
                configured_components.add(sw2_bound.get(member, member))
                ln = by_comp.get(member)
                if ln:
                    lumped.append(ln)
    model = RobotModel(name=robot_name, components=comps, joints=joints,
                       detected_edges=detected, base_link=base.link_name,
                       ports=ports,
                       root_link_name=root_link_name or base.link_name,
                       loop_closures=closures_out[0] if closures_out else None,
                       lumped_links=lumped, up_axis=up_axis, root_frame=root_frame,
                       authored_root=authored_name is not None,
                       cad_from_root=anchors[base.name], root_frame_name=authored_name,
                       authored_root_frame_name=authored_name if base.name != frame_root else None,
                       configured_components=configured_components,
                       dropped_hidden=sorted(dropped_hidden),
                       reference_axes=model_reference_axes(
                           graph, comps, joints, anchors, base))
    # `mirror_limbs:` builds the side that was never modelled.  It runs HERE --
    # after the tree exists, because reflecting a limb needs its link frames --
    # and its output then goes back through the per-link overrides, so a mass or
    # a frame-only tick set on a generated link behaves exactly as it does on an
    # extracted one.  (It used to run in export.build(), after the overrides had
    # already been applied, where those edits were accepted and silently lost.)
    if config and config.get("mirror_limbs"):
        from .limb_mirror import mirror_limbs, print_limb_report

        before = len(model.components)
        print_limb_report(mirror_limbs(
            model, config["mirror_limbs"], meshes_dir=meshes_dir,
            link_overrides=config.get("link_names")))
        generated = model.components[before:]
        if generated:
            from .linkref import model_index
            apply_link_overrides(
                generated, config, warn=False,
                index=model_index(model, config.get("link_names")))
    joint_names = (config or {}).get("joint_names")
    joint_names = joint_names if isinstance(joint_names, dict) else {}
    from .jointref import JointIndex
    jindex = JointIndex.from_joints(model.joints, joint_names)
    model.joint_names = jindex.resolve_map(joint_names, "joint_names",
                                           keep_unknown=True)
    resolve_mimic_masters(model.joints, joint_names, index=jindex)
    return model
