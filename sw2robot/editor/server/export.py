"""Build the ROS / MuJoCo package zip."""
from sw2robot.exporter import sectioncfg
from .jobs import _prog_log
from .package_lock import package_lock
from .urdf_mode import _um_export_urdf
import logging
import os
import secrets
import threading
import time
from pathlib import Path

from sw2robot.exporter.jointcfg_text import yaml_config as _yaml_config
from sw2robot.exporter.package_paths import cad_mode as _cad_mode

from .jobs import _prog_finish, _prog_gen, _prog_stage, _prog_update, _ros2_package_lock
from .package import _default_mass_links, _default_mass_names, _read_colors
from .urdf_mode import _um, _um_colors, _um_materialized
from .variants import _require_variant, _variant_preview_cached




logger = logging.getLogger(__name__)


def _um_export_params(pkg_dir, params):
    """:func:`_export_params` for a URDF opened directly: the overlay
    rendered in memory (:func:`_um_export_urdf`) and the sidecars beside it
    read now, so the job never reads the opened file again and nothing
    writes over it.

    Raises
    ------
    ValueError
        When no overlay is loaded for the package, or a sidecar cannot be
        read (:class:`~sw2robot.exporter.package_file.PackageFileError`).
    """
    from sw2robot.exporter.ros_export import (
        _read_gz_sensors,
        _read_loop_closures,
        _read_mass_only,
    )
    state = _um["state"]
    if state is None:
        raise ValueError(f"no URDF overlay is loaded for {pkg_dir}")
    out = dict(params, urdf_text=_um_export_urdf(state),
               mass_only=_read_mass_only(pkg_dir),
               loop_closures=_read_loop_closures(pkg_dir))
    if out.get("target") != "mujoco":
        out["gazebo_sensors"] = _read_gz_sensors(pkg_dir)
    return out


def _export_colors(pkg_dir, urdf_rel):
    """``{link -> '#RRGGBB'}`` the export repaints meshes with: the joint
    config's ``colors:`` of a CAD package, the overlay's of a URDF."""
    return (_read_colors(pkg_dir, urdf_rel) if _cad_mode(pkg_dir)
            else _um_colors(_um["state"]))


def _export_snapshot(pkg_dir, urdf_rel, robot_name, params):
    """``(robot name, export params, colours)``: everything an export
    packages, taken at one moment under the package's lock.

    The job then reads only this and the mesh files (replaced whole), so an
    edit made while it runs is neither in the zip nor lost.  The lock is held
    only while the state is taken, never during the mesh conversion, and
    nothing here waits for another thread (see :mod:`.package_lock`).

    Raises
    ------
    _VariantExportError, ValueError
        As :func:`_export_params`.
    """
    with package_lock(pkg_dir):
        robot, out = _export_params(pkg_dir, urdf_rel, robot_name, params)
        return robot, out, _export_colors(pkg_dir, urdf_rel)


def _read_root_pose(cfg):
    """Current root_rpy / root_xyz / root_z_offset from joint settings."""
    def vec(key, default):
        value = cfg.get(key)
        return [float(x) for x in value] if isinstance(value, list) else default

    return (vec("root_rpy", [0, 0, 0]), vec("root_xyz", [0, 0, 0]),
            float(cfg.get("root_z_offset") or 0))


# Build-and-launch one-liner (robot-compiler style).  {pkg} = ROS 2 package
# name, {zip_url} = this server's /api/export/zip URL.  Run with:
#   curl -s http://<host>/api/launch_it.sh | bash
_LAUNCH_IT_SH = r"""#!/bin/bash
set -e
G='\033[0;32m'; R='\033[0;31m'; N='\033[0m'
PKG="{pkg}"
ZIP_URL="{zip_url}"
# safety: PKG must be a plain package name (never empty, a slash or '..'), so the
# scoped removals below can only ever touch <ws>/{{src,build,install}}/$PKG
case "$PKG" in ""|*/*|*..*) echo -e "${{R}}refusing: unsafe package name${{N}}"; exit 1 ;; esac
WS="$(pwd)/${{PKG}}_ws"
echo -e "${{G}}sw2robot: build + launch ${{PKG}}${{N}}  ($WS)"
mkdir -p "$WS/src"
# replace ONLY this package (never wipe the whole workspace) -- any other
# packages or files you keep in ${{PKG}}_ws are left untouched
rm -rf "$WS/src/$PKG" "$WS/build/$PKG" "$WS/install/$PKG"
cd "$WS"
echo -e "${{G}}downloading package zip ...${{N}}"
code=$(curl -sSL -w "%{{http_code}}" -o robot.zip "$ZIP_URL")
if [ "$code" != "200" ]; then echo -e "${{R}}download failed (HTTP $code)${{N}}"; cat robot.zip; rm -f robot.zip; exit 1; fi
( cd src && unzip -oq ../robot.zip ) && rm -f robot.zip
# pick a ROS 2 distro: an already-sourced $ROS_DISTRO wins; else choose by the
# Ubuntu release (focal->foxy, jammy->humble, noble->jazzy) when that distro is
# installed, else fall back to whatever is under /opt/ros.  (Hard-coding humble
# broke `curl | bash` on any non-22.04 box -- no /opt/ros/humble there.)
ros_setup=""
if [ -n "$ROS_DISTRO" ] && [ -f "/opt/ros/$ROS_DISTRO/setup.bash" ]; then
  ros_setup="/opt/ros/$ROS_DISTRO/setup.bash"
else
  codename=$(. /etc/os-release 2>/dev/null && echo "$VERSION_CODENAME")
  case "$codename" in
    focal) cand=foxy ;;
    jammy) cand=humble ;;
    noble) cand=jazzy ;;
    *)     cand= ;;
  esac
  if [ -n "$cand" ] && [ -f "/opt/ros/$cand/setup.bash" ]; then
    ros_setup="/opt/ros/$cand/setup.bash"
  else
    for s in /opt/ros/*/setup.bash; do
      if [ -f "$s" ]; then ros_setup="$s"; break; fi
    done
  fi
fi
if [ -z "$ros_setup" ]; then
  echo -e "${{R}}no ROS 2 found under /opt/ros -- install ROS 2 (or source it) first${{N}}"; exit 1
fi
echo -e "${{G}}using ROS: $ros_setup${{N}}"
source "$ros_setup"
echo -e "${{G}}rosdep + colcon build ...${{N}}"
rosdep install --from-paths src --ignore-src -r -y 2>/dev/null || true
colcon build --symlink-install --packages-select "$PKG"
source install/setup.bash
echo -e "${{G}}launching display.launch.py ...${{N}}"
exec ros2 launch "$PKG" display.launch.py
"""


def _warn_dropped_geometry_on_export(pkg_dir, diagnostic=None):
    """Print the dropped-geometry warning for the package about to be exported.

    Best-effort by design -- it is advisory, and an export must never fail
    because an optional check could not run.  Reads the package's OWN
    joints.yaml so the ``frame_only:`` / ``mass_only:`` exemptions match what
    the build applied (see exporter.export.dropped_geometry_exempt).
    """
    try:
        import glob as _glob
        import json as _json

        from sw2robot.exporter.export import dropped_geometry_exempt
        from sw2robot.exporter.model import build_model
        from sw2robot.exporter.state import GraphState
        from sw2robot.exporter.validate import warn_dropped_geometry

        graph_path = os.path.join(pkg_dir, "graph.json")
        if not os.path.exists(graph_path):
            return                       # URDF-input mode: no CAD to compare to
        urdf = sorted(_glob.glob(os.path.join(pkg_dir, "urdf", "*.urdf")))
        if not urdf:
            return
        cfgs = sorted(_glob.glob(os.path.join(pkg_dir, "*.joints.yaml")))
        from sw2robot.exporter import jointcfg
        graph = GraphState.load(graph_path)
        config = jointcfg.for_graph(jointcfg.load(cfgs[0]), graph) if cfgs else None
        import contextlib
        import io as _sio
        with contextlib.redirect_stdout(_sio.StringIO()):   # model log, not ours
            model = build_model(graph, config=config,
                                meshes_dir=os.path.join(pkg_dir, "meshes"))
        with open(graph_path, encoding="utf-8") as f:
            raw = _json.load(f)
        dropped = warn_dropped_geometry(
            pkg_dir, urdf[0], raw,
            skip_components=dropped_geometry_exempt(model, raw))
        if dropped:
            if diagnostic:
                diagnostic("missing", "Geometry missing from export: " + ", ".join(dropped))
            print("      -> add the parent sub-assembly to the joint config's "
                  "`expand:` list to bring these parts into the exported "
                  "package.")
    except (OSError, ValueError, TypeError, LookupError, RuntimeError, ImportError) as e:
        message = f"Dropped-geometry check skipped on export: {e!r}"
        print(f"      ({message})")
        if diagnostic:
            diagnostic("skipped", message)


def _export_mjcf_zip(pkg_dir, robot_name, pkg_name=None, mjcf_name=None,
                     colors=None, collision="copy", coacd_quality="balanced",
                     floating_base=True, armature=0.0, actuator_kp=50.0,
                     progress=None, urdf_text=None, mass_only=None,
                     loop_closures=None, diagnostic=None):
    """ZIP a MuJoCo package (MJCF + STL assets).

    Returns ``(pkg, bytes)`` like :func:`_export_zip`, so the same start /
    progress / download plumbing carries either target.  The MuJoCo builder runs
    to completion in one call rather than reporting per mesh, so progress here is
    per stage, not per file.  ``urdf_text`` / ``mass_only`` /
    ``loop_closures`` package a URDF rendered in memory (a build variant)
    instead of the on-disk one and its sidecars.
    """
    import io as _io
    import zipfile

    from sw2robot.exporter.mjcf_export import build_mjcf_package

    _warn_dropped_geometry_on_export(pkg_dir, diagnostic)

    stages = {"urdf": 0, "mjcf": 1, "extras": 2}

    def _stage(stage, detail=""):
        if progress:
            progress("mjcf", stages.get(stage, 0), len(stages), detail)

    pkg, files = build_mjcf_package(
        pkg_dir, robot_name, pkg_name=pkg_name, mjcf_name=mjcf_name,
        colors=colors, collision=collision, coacd_quality=coacd_quality,
        floating_base=floating_base, armature=armature,
        actuator_kp=actuator_kp, progress=_stage, urdf_text=urdf_text,
        mass_only=mass_only, loop_closures=loop_closures)

    buf = _io.BytesIO()
    n = len(files)
    if progress:
        progress("zip", 0, n)
    with zipfile.ZipFile(buf, "w", zipfile.ZIP_DEFLATED) as z:
        for i, (arc, data) in enumerate(files):
            z.writestr(arc, data)
            if progress:
                progress("zip", i + 1, n)
    return pkg, buf.getvalue()


def _export_zip(pkg_dir, robot_name, visual_fmt="dae", collision_fmt="stl",
                ros_version=1, pkg_name=None, urdf_name=None, robot_tag=None,
                colors=None,
                collision="copy", coacd_quality="balanced",
                merge_fixed=False, mesh_dir=None, progress=None,
                should_cancel=None, urdf_text=None, mass_only=None,
                loop_closures=None, gazebo_sensors=None, materials=None, combine_link_meshes=False,
                ros_pkg_dir=None, colcon_ignore=None,
                root_axis=None, occurrence_links=None, cad_from_root=None, description_only=False,
                allow_incomplete_meshes=False, diagnostic=None, live_package=True, authored_root=None):
    """ZIP a portable ROS package (package:// URLs), named ``pkg_name`` if given
    else ``<robot_name>_description``; the URDF inside is named ``urdf_name`` if
    given, else the package name, and its ``<robot name>`` is ``robot_tag`` if
    given, else the URDF stem.

    ``visual_fmt`` (``dae`` default / ``stl`` / ``glb`` / ``obj``) and
    ``collision_fmt`` (``stl`` default / ``glb`` / ``obj``) pick the mesh format
    per context, independently.
    ``dae`` visual keeps colour as COLLADA; ``stl`` visual is colourless, so the
    per-link colour is emitted as a URDF ``<material>`` instead (RViz-friendly);
    ``glb`` keeps colour in the mesh (three.js / native-mesh consumers; not
    RViz-loadable).

    ``ros_version`` (1 = catkin, 2 = ament_cmake) selects the build files.
    ``urdf_text`` / ``mass_only`` / ``loop_closures`` / ``gazebo_sensors``
    package a URDF rendered in memory (the build's result,
    :func:`_export_params`) instead of the on-disk one and its sidecars;
    ``materials`` is the joint config's ``materials:`` (PBR finish of ``glb``
    visuals), as the CLI's ``--ros-pkg`` passes it.
    Returns ``(pkg, bytes)`` so the caller can name the download after the
    actual package."""
    if visual_fmt not in ("dae", "stl", "glb", "obj"):
        raise ValueError(f"unsupported visual mesh format: {visual_fmt}")
    if collision_fmt not in ("stl", "glb", "obj"):
        raise ValueError(f"unsupported collision mesh format: {collision_fmt}")

    # The per-edit rebuilds skip the dropped-geometry check (it re-decodes every
    # mesh -- 46.7 s of a 48.1 s rebuild on one humanoid -- to answer a question
    # only the extraction and `expand:` can change).  Run it HERE instead, on the
    # way out: shipping a package with parts silently missing is the failure it
    # exists to catch, and this is the last moment to say so.
    if not description_only:
        _warn_dropped_geometry_on_export(pkg_dir, diagnostic)

    import io as _io
    import zipfile

    from sw2robot.exporter.ros_export import (
        ExportCancelled,
        build_ros_description,
        read_ros_package_destination,
        ros_pkg_name,
        save_package_revision,
        save_ros_package_destination,
        set_colcon_ignore,
        validate_ros_package_layout,
        write_ros_description_files,
    )
    pkg = ros_pkg_name(robot_name, pkg_name)
    ctx_fmt = (("visual", visual_fmt), ("collision", collision_fmt))
    working = Path(pkg_dir).resolve()
    destination = (working / ros_pkg_dir).resolve() if ros_pkg_dir else None
    source = None
    if destination is not None and ros_version == 2 and live_package and _cad_mode(pkg_dir):
        from sw2robot.exporter import ros2_package_state

        source = ros2_package_state.capture_package_source(pkg_dir, robot_name)
    existing_package = None
    if description_only:
        saved = (read_ros_package_destination(pkg_dir)
                 if ros_version == 2 and ros_pkg_dir is None else "")
        mesh_parent = destination or (working / saved if saved else working.parent)
        existing_package = mesh_parent / pkg
    files = build_ros_description(pkg_dir, robot_name,
                                  ros_version=ros_version,
                                  pkg_name=pkg,
                                  urdf_name=urdf_name,
                                  robot_tag=robot_tag,
                                  colors=colors,
                                  collision=collision,
                                  coacd_quality=coacd_quality,
                                  merge_fixed=merge_fixed,
                                  combine_link_meshes=combine_link_meshes,
                                  mesh_dir=mesh_dir,
                                  ctx_fmt=ctx_fmt,
                                  progress=progress,
                                  should_cancel=should_cancel,
                                  urdf_text=urdf_text, mass_only=mass_only,
                                  loop_closures=loop_closures,
                                  gazebo_sensors=gazebo_sensors, materials=materials, root_axis=root_axis,
                                  authored_root=authored_root,
                                  occurrence_links=occurrence_links, cad_from_root=cad_from_root,
                                  existing_package=existing_package,
                                  allow_incomplete_meshes=allow_incomplete_meshes)
    buf = _io.BytesIO()
    n = len(files)
    if progress:
        progress("zip", 0, n)
    with zipfile.ZipFile(buf, "w", zipfile.ZIP_DEFLATED) as z:
        for i, (arc, data) in enumerate(files):
            if should_cancel and should_cancel():   # stop mid-compression
                raise ExportCancelled()
            # a node under scripts/ must extract executable (0755) so ament's
            # install(PROGRAMS) + `colcon build --symlink-install` leaves a
            # runnable libexec entry that `ros2 launch` can find
            if "/scripts/" in arc and arc.endswith(".py"):
                zi = zipfile.ZipInfo(arc)
                zi.external_attr = 0o755 << 16
                zi.compress_type = zipfile.ZIP_DEFLATED
                z.writestr(zi, data)
            else:
                z.writestr(arc, data)
            # DEFLATE on hundreds of mesh files takes seconds -- report per file
            # so the "package + zip" counter moves instead of sitting at 0/N
            if progress:
                progress("zip", i + 1, n)
    if ros_pkg_dir is not None or colcon_ignore is not None:
        # Use the same generated bytes for both outputs.
        with _ros2_package_lock, _export_lock:
            generated = []
            if destination is not None:
                write_ros_description_files(
                    pkg_dir, destination, pkg, files, ros_version, colcon_ignore=colcon_ignore,
                    description_only=description_only, mesh_dir=mesh_dir,
                    remove_colcon_ignore=colcon_ignore is False,
                    generated_paths=generated if source is not None else None)
            if colcon_ignore:
                if destination is None:
                    saved = read_ros_package_destination(pkg_dir) if ros_pkg_dir is None else ""
                    validate_ros_package_layout(
                        pkg_dir, working / saved if saved else None, colcon_ignore=True)
            if colcon_ignore is not None:
                set_colcon_ignore(pkg_dir, colcon_ignore)
            if ros_pkg_dir is not None:
                save_ros_package_destination(pkg_dir, destination)
            if source is not None:
                options = {
                    "pkg_name": pkg_name, "urdf_name": urdf_name, "robot_tag": robot_tag,
                    "collision": collision, "coacd_quality": coacd_quality,
                    "merge_fixed": merge_fixed, "combine_link_meshes": combine_link_meshes,
                    "description_only": description_only,
                    "allow_incomplete_meshes": allow_incomplete_meshes,
                    "mesh_dir": mesh_dir, "ctx_fmt": ctx_fmt, "package_revision": None,
                }
                ros2_package_state.remember_written_package(
                    pkg_dir, robot_name, destination, options, generated, source)
    if ros_version == 2:
        save_package_revision(pkg_dir, robot_name)
    return pkg, buf.getvalue()


# ---- async ZIP export (observable, one at a time) ---------------------------
# The sync /api/export/zip blocks the download with no feedback; CoACD-on-export
# is minutes.  The editor instead starts /api/export/zip/start (a background job
# reporting into _prog), watches /api/progress, then fetches the finished bytes
# from /api/export/zip/download.  The sync endpoint stays for the launch_it.sh
# curl one-liner, which needs a direct URL.
_EXPORT_STAGES = ["collision", "convert meshes", "package + zip"]


# the MuJoCo export runs one URDF rebuild and one conversion instead of a
# per-mesh pass, so it reports its own, shorter set of stages
_MJCF_EXPORT_STAGES = ["build MJCF", "package + zip"]


def _export_stages(params):
    return (_MJCF_EXPORT_STAGES if params.get("target") == "mujoco"
            else _EXPORT_STAGES)


_export_out = {"data": None, "fname": None}


_export_log = {}


_EXPORT_LOG_SECONDS = 300


_export_lock = threading.Lock()


def _discard_export_log(token):
    with _export_lock:
        _export_log.pop(token, None)


# cooperative cancel for the async export (checked between links/meshes; CoACD
# is not interruptible mid-link, so a cancel lands at the next boundary)
_export_cancel = threading.Event()


def _parse_export_query(cls, query):
    """Validate the shared /api/export/zip[/start] query params.  Returns
    ``(kwargs_for__export_zip, None)`` or ``(None, (error_str, code))``."""
    if not cls.pkg_dir:
        return None, ("no package open", 400)
    target = (query.get("target") or ["ros"])[0]
    if target not in ("ros", "mujoco"):
        return None, (f"unsupported export target: {target}", 400)
    description_only = query.get("description_only", ["0"])[0] == "1"
    allow_incomplete = query.get("allow_incomplete_meshes", ["0"])[0] == "1"
    if description_only and target != "ros":
        return None, ("description-only export requires a ROS target", 400)
    if allow_incomplete and not description_only:
        return None, ("allow_incomplete_meshes requires description_only", 400)
    visual_fmt = (query.get("meshes") or ["dae"])[0]
    if visual_fmt not in ("dae", "stl", "glb", "obj"):
        return None, (f"unsupported visual mesh format: {visual_fmt}", 400)
    collision_fmt = (query.get("colfmt") or ["stl"])[0]
    if collision_fmt not in ("stl", "glb", "obj"):
        return None, (f"unsupported collision mesh format: {collision_fmt}", 400)
    ros = (query.get("ros") or ["1"])[0]
    if ros not in ("1", "2"):
        return None, (f"unsupported ros version: {ros}", 400)
    from sw2robot.exporter.ros_export import COLLISION_MODES
    collision = (query.get("collision") or ["copy"])[0]
    if collision not in COLLISION_MODES:
        return None, (f"unsupported collision mode: {collision}", 400)
    cquality = (query.get("cquality") or ["balanced"])[0]
    if cquality not in ("balanced", "fine"):
        return None, (f"unsupported collision quality: {cquality}", 400)
    variant = (query.get("variant") or [""])[0].strip()
    if variant and not _cad_mode(cls.pkg_dir):
        return None, ("build variants need the CAD graph.json", 400)
    # the ROS exporter hardcodes the urdf/<robot_name>.urdf + meshes/ layout; in
    # URDF-input mode the opened file may sit elsewhere, so fail clearly instead
    # of with a confusing missing-file 500
    if not _cad_mode(cls.pkg_dir) \
            and os.path.normpath(os.path.join(cls.pkg_dir, cls.urdf_rel)) \
            != os.path.normpath(os.path.join(
                cls.pkg_dir, "urdf", cls.robot_name + ".urdf")):
        return None, ("export needs the standard <pkg>/urdf/<name>.urdf + "
                      "<pkg>/meshes/ layout; open the URDF from inside a "
                      "urdf/ folder", 400)
    if target == "mujoco":
        # the MuJoCo package has no ROS manifests and no per-context mesh
        # format to choose -- MJCF assets are always binary STL -- so only the
        # parameters that mean something there are read
        try:
            armature = float((query.get("armature") or ["0"])[0])
            kp = float((query.get("kp") or ["50"])[0])
        except ValueError:
            return None, ("armature and kp must be numbers", 400)
        return {
            "target": "mujoco", "variant": variant,
            "collision": collision, "coacd_quality": cquality,
            "pkg_name": (query.get("name") or [""])[0].strip() or None,
            "mjcf_name": (query.get("urdf") or [""])[0].strip() or None,
            "floating_base": (query.get("fixedbase") or ["0"])[0] != "1",
            "armature": armature, "actuator_kp": kp,
        }, None
    layout = {}
    if "ros_pkg_dir" in query:
        layout["ros_pkg_dir"] = query["ros_pkg_dir"][0].strip()
    if "colcon_ignore" in query:
        layout["colcon_ignore"] = query["colcon_ignore"][0] == "1"
    if layout and ros != "2":
        return None, ("asset layout options require ROS 2", 400)
    return {
        "target": "ros", **layout, "variant": variant,
        "description_only": description_only, "allow_incomplete_meshes": allow_incomplete,
        "visual_fmt": visual_fmt, "collision_fmt": collision_fmt,
        "ros_version": int(ros), "collision": collision,
        "coacd_quality": cquality,
        "merge_fixed": (query.get("mergefixed") or ["0"])[0] == "1",
        "combine_link_meshes": (query.get("combine_link_meshes") or ["0"])[0] == "1",
        "pkg_name": (query.get("name") or [""])[0].strip() or None,
        "urdf_name": (query.get("urdf") or [""])[0].strip() or None,
        "robot_tag": (query.get("robotname") or [""])[0].strip() or None,
        "mesh_dir": (query.get("meshdir") or [""])[0].strip() or None,
    }, None


def _export_layout_error(pkg_dir, robot_name, params):
    """Check disk placement before either export route starts packaging."""
    destination = params.get("ros_pkg_dir")
    colcon_ignore = params.get("colcon_ignore")
    if not destination and not colcon_ignore:
        return None
    from sw2robot.exporter.ros_export import (
        RosPackageLayoutError,
        read_ros_package_destination,
        ros_pkg_name,
        validate_ros_package_layout,
    )

    if destination is None:
        destination = read_ros_package_destination(pkg_dir)
    try:
        validate_ros_package_layout(
            pkg_dir, Path(pkg_dir).resolve() / destination if destination else None,
            ros_pkg_name(robot_name, params.get("pkg_name")), colcon_ignore=colcon_ignore,
            remove_colcon_ignore=colcon_ignore is False)
    except RosPackageLayoutError as e:
        return {"error": str(e), "code": "ros_package_layout"}
    return None


def _export_gate(cls, query):
    """Block export while CAD-mode links still carry an unreviewed default
    SolidWorks mass, so a guessed weight never silently reaches the URDF.

    Bypassed with ``?ack=1`` (the client's "export anyway" after showing the
    list, and the launch_it.sh one-liner).  Returns ``(payload, code)`` to send
    back, or None to let the export proceed."""
    if (query.get("ack") or ["0"])[0] == "1":
        return None
    if not _cad_mode(cls.pkg_dir):
        return None
    flagged = _default_mass_links(cls.pkg_dir, cls.urdf_rel)
    if not flagged:
        return None
    return ({"error": f"{len(flagged)} link(s) still have a default SolidWorks "
                       "mass (no material / unset). Set a mass or density, or "
                       "acknowledge them, before export.",
             "default_mass_links": _default_mass_names(cls.pkg_dir, cls.urdf_rel, flagged)}, 409)


def _export_fname(robot_name, pkg, params):
    if params.get("description_only"):
        return f"{pkg}_description_only.zip"
    return (f"{robot_name}_glb.zip"
            if params.get("visual_fmt") == "glb"
            and params.get("collision_fmt") == "glb"
            else f"{pkg}.zip")


def _export_target(pkg_dir, robot_name, colors, params, progress=None,
                   should_cancel=None, diagnostic=None):
    """Run whichever export ``params['target']`` names; return ``(pkg, bytes)``.

    Keeps the target choice in one place, so the sync endpoint, the async job
    and the filename all agree on it.
    """
    from sw2robot.exporter.cad_source import warn_before_build

    warn_before_build(pkg_dir, robot_name)
    params = dict(params)
    target = params.pop("target", "ros")
    params.pop("variant", None)
    params.pop("dropped_hidden_components", None)
    if target == "mujoco":
        # no should_cancel: the MuJoCo builder is a single call, with nothing to
        # interrupt between -- claiming otherwise would just ignore the request
        return _export_mjcf_zip(pkg_dir, robot_name, colors=colors,
                                progress=progress, diagnostic=diagnostic, **params)
    return _export_zip(pkg_dir, robot_name, colors=colors, progress=progress,
                       should_cancel=should_cancel, diagnostic=diagnostic, **params)


class _VariantExportError(ValueError):
    """A build variant that cannot be exported; carries the plan's issues."""

    def __init__(self, message, validation):
        super().__init__(message)
        self.validation = validation


def _export_params(pkg_dir, urdf_rel, robot_name, params):
    """``(robot name, export params)`` for what ``params`` exports.

    A CAD package is packaged from the build's result, made by the sequence
    the CLI's ``build`` (:func:`~sw2robot.exporter.pipeline.normal_output`)
    or ``build --variant`` (:func:`~sw2robot.exporter.pipeline.
    variant_output`, through the variant preview) runs, not from the files a
    rebuild left on disk; the joint config's ``materials:`` go with it, as
    the CLI's ``--ros-pkg`` passes them.  A URDF opened directly (the
    overlay) is returned unchanged.

    Parameters
    ----------
    pkg_dir, urdf_rel, robot_name : str
        The open package, its URDF and robot name.
    params : dict
        :func:`_parse_export_query`'s result; its ``variant`` names the
        variant (empty: the normal robot).

    Returns
    -------
    (str, dict)
        The robot name (a variant's is ``<robot>_<variant>``, so the package
        is named after it) and the params carrying the in-memory URDF, its
        mass-only links, its Gazebo sensors (a variant's re-placed onto its
        links), its closed-loop data and the ``materials:`` overrides.

    Raises
    ------
    _VariantExportError
        When the variant's plan has errors: nothing is packaged.
    ValueError
        When the joint config does not define the variant, as
        ``build --variant`` refuses it, or when the robot does not build
        (an invalid config, an output that fails the check).
    """
    if not _cad_mode(pkg_dir):
        return robot_name, params
    if not (params.get("variant") or ""):
        return robot_name, _normal_export_params(pkg_dir, urdf_rel, params)
    from sw2robot.exporter.state import GraphState
    from sw2robot.exporter.variant import variant_robot_name

    name = params.get("variant") or ""
    _require_variant(pkg_dir, urdf_rel, name)
    graph = GraphState.load(os.path.join(pkg_dir, "graph.json"))
    stem = os.path.splitext(os.path.basename(urdf_rel))[0]
    yml = os.path.join(pkg_dir, stem + ".joints.yaml")
    txt = ""
    if os.path.exists(yml):
        with open(yml, encoding="utf-8") as f:
            txt = f.read()
    variant_robot = variant_robot_name(robot_name, name, _yaml_config(txt, graph))
    preview = _variant_preview_cached(pkg_dir, graph, yml, txt, name,
                                      urdf_rel)
    if preview["urdf"] is None:
        errors = [i["message"] for i in preview["plan"].errors()]
        raise _VariantExportError(
            f"variant {preview['name']!r} cannot be exported: "
            + "; ".join(errors), preview["payload"]["validation"])
    from sw2robot.exporter.export import hidden_export_diagnostics
    out = dict(params, urdf_text=preview["urdf"],
               dropped_hidden_components=hidden_export_diagnostics(preview["model"]),
               mass_only=set(preview["mass_only"]),
               loop_closures=preview["closures"])
    if out.get("target") != "mujoco":
        out["live_package"] = False
        out["root_axis"] = preview["root_axis"]
        out["occurrence_links"] = preview["occurrence_links"]
        if preview["model"].has_mount_datum and preview["root_axis"]:
            out["authored_root"] = preview["root_axis"][1]
        out["cad_from_root"] = preview["model"].cad_from_root
        out["gazebo_sensors"] = preview["sensors"]
        out["materials"] = _yaml_config(txt).get("materials")
    return variant_robot, out


def _normal_export_params(pkg_dir, urdf_rel, params):
    """:func:`_export_params` for the normal robot of a CAD package: the
    joints.yaml built as the editor's rebuild builds it (:func:`_rebuild`)."""
    from sw2robot.exporter import jointcfg
    from sw2robot.exporter.export import hidden_export_diagnostics
    from sw2robot.exporter.pipeline import normal_output
    from sw2robot.exporter.report import ignoring
    from sw2robot.exporter.ros_export import _own_pkg_names
    from sw2robot.exporter.state import GraphState

    graph = GraphState.load(os.path.join(pkg_dir, "graph.json"))
    stem = os.path.splitext(os.path.basename(urdf_rel))[0]
    yml = os.path.join(pkg_dir, stem + ".joints.yaml")
    config = jointcfg.for_graph(jointcfg.load(yml), graph) if os.path.exists(yml) else None
    # the rebuild that made the served URDF already reported this build
    with ignoring():
        out = normal_output(graph, config, copy_renamed_meshes=True,
                            urdf_path=os.path.join(pkg_dir, urdf_rel),
                            meshes_dir=os.path.join(pkg_dir, "meshes"),
                            own_pkgs=_own_pkg_names(pkg_dir))
    result = dict(params, urdf_text=out.urdf, mass_only=out.mass_only,
                  dropped_hidden_components=hidden_export_diagnostics(out.model),
                  loop_closures=out.closures)
    if result.get("target") != "mujoco":
        from sw2robot.exporter.urdf_writer import emitted_occurrence_links
        result["root_axis"] = (out.model.up_axis, out.emitted["links"][out.model.base_link])
        if out.model.has_mount_datum:
            result["authored_root"] = result["root_axis"][1]
        result["occurrence_links"] = emitted_occurrence_links(out.model, out.emitted)
        result["cad_from_root"] = out.model.cad_from_root
        result["gazebo_sensors"] = out.sensors
        if isinstance(config, dict):
            result["materials"] = config.get("materials")
    return result


def _run_export(pkg_dir, robot_name, urdf_rel, params, gen, capture_log=False):
    """Background ZIP export; stashes the bytes for /api/export/zip/download.
    ``gen`` is this job's progress generation: cancelling abandons in-flight
    CoACD parts, so their late progress reports must not touch a newer job."""
    lines = []
    try:
        message, status = _export_result(pkg_dir, robot_name, urdf_rel, params, gen,
                                         capture_log, lines)
    except Exception as exc:
        # Thread boundary: a backend can raise outside the expected export errors.
        # Keep the diagnostic in the optional transcript and release the guard.
        message = f"{type(exc).__name__}: {exc}"
        status = {"error": message}
        logging.exception("Export worker failed")
    try:
        if capture_log:
            lines.append(message)
            token = secrets.token_urlsafe()
            with _export_lock:
                _export_log[token] = ("\n".join(lines) + "\n").encode("utf-8")
            expiry = threading.Timer(_EXPORT_LOG_SECONDS, _discard_export_log, args=(token,))
            expiry.daemon = True
            expiry.start()
            status.setdefault("result", {}).update(
                log_download=f"/api/export/log?token={token}",
                log_expires_at=time.time() + _EXPORT_LOG_SECONDS)
    except Exception as exc:
        # Log publication also runs on the worker. Keep an earlier export error.
        status.setdefault("error", f"{type(exc).__name__}: {exc}")
        logging.exception("Export log publication failed")
    finally:
        _prog_finish(**status)


def _export_result(pkg_dir, robot_name, urdf_rel, params, gen, capture_log, lines):
    from sw2robot.exporter.ros_export import ExportCancelled, MeshPreflightError
    _stage_map = {"collision": "collision", "meshes": "convert meshes",
                  "mjcf": "build MJCF", "zip": "package + zip"}
    started = time.monotonic()
    lines.append(f"Export started: {robot_name} ({', '.join(_export_stages(params))})")
    if capture_log:
        lines.extend(f"Hidden component omitted: {name}"
                     for name in params.get("dropped_hidden_components", []))
    last_stage = None

    def _bp(stage, done, total, detail=""):
        nonlocal last_stage
        if _prog_gen() != gen:      # a newer job owns the panel; drop stale ticks
            return
        # title = the (i18n) stage name (renderProgress maps it), count in the
        # sub line; keep the bar animated (indeterminate) until the first item
        # of a stage completes, so a slow first CoACD part never looks frozen
        name = _stage_map.get(stage, stage)
        if capture_log and (name != last_stage or detail or done == total):
            elapsed = time.monotonic() - started
            count = f" {done}/{total}" if total else ""
            lines.append(f"+{elapsed:.2f}s {name}{count} {detail}".rstrip())
            last_stage = name
        _prog_stage(name, frac=((done / total) if (total and done) else None))
        _prog_update(sub=(f"{done}/{total}" if total else (detail or "")))
    try:
        # URDF-input mode keeps the on-disk URDF pristine and serves edits live;
        # materialize them so the exporter picks them up (no-op in CAD mode)
        colors = (_read_colors(pkg_dir, urdf_rel) if _cad_mode(pkg_dir)
                  else _um_colors(_um["state"]))
        geometry_diagnostics = []

        def report_geometry(kind, message):
            geometry_diagnostics.append({"kind": kind, "message": message})
            if capture_log:
                lines.append(message)

        with _um_materialized(pkg_dir, urdf_rel):
            pkg, data = _export_target(pkg_dir, robot_name, colors, params,
                                       progress=_bp,
                                       should_cancel=_export_cancel.is_set,
                                       diagnostic=report_geometry)
        fname = _export_fname(robot_name, pkg, params)
        result = {"ready": True, "fname": fname,
                  "download": "/api/export/zip/download",
                  "dropped_hidden_components": params.get("dropped_hidden_components", [])}
        if geometry_diagnostics:
            result["geometry_diagnostics"] = geometry_diagnostics
        with _export_lock:
            _export_out.update(data=data, fname=fname)
        print(f"[sw2robot.web] export ready: {fname} ({len(data)} bytes)")
        return f"Export complete: {fname} ({len(data)} bytes)", {"result": result}
    except ExportCancelled:
        print("[sw2robot.web] export CANCELLED by user")
        return "Export cancelled", {"cancelled": True}
    except MeshPreflightError as e:
        if capture_log:
            lines.extend(f"{issue['reason']}: {issue['filename']}" for issue in e.issues)
        return str(e), {"result": {"mesh_issues": e.issues, "can_continue": e.can_continue}}
