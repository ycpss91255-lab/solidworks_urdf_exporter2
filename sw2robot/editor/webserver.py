"""Serve sw2robot.exporter module packages to the urdf-loaders web viewer.

    uv run python -m sw2robot.editor.webserver [package_dir] [--root output] [--host IPv4] [--port N]

Prototype of the sw2robot.editor web View: a static gkjohnson/urdf-loaders page
(``sw2robot/editor/web/``) + this tiny stdlib server.

Routes
    /                     the viewer page (sw2robot/editor/web/index.html)
    /api/info             current module: {"name", "urdf"}
    /api/list             packages under --root: [{"name", "path"}, ...]
    /api/open?path=P      switch the served package (package dir, a dir with
                          urdf/*.urdf, or a .urdf file path) -> /api/info JSON
    /api/export/zip/start?log=1
                          start an export with a transient progress log.
                          Read /api/progress.result.log_download when done
                          and GET that URL once within five minutes.
    /pkg/<rel>            files from the CURRENT package dir
    /pkg/<rel>.3dxml?glb=1  the mesh converted to GLB (three.js cannot read
                          3DXML), cached next to the source as <rel>.3dxml.v2.glb

Single-user LOCAL tool by design: /api/open accepts arbitrary local paths on
purpose (that's the file picker). Only use --host outside loopback on a
trusted network.  No third-party server deps; mesh conversion reuses trimesh which
sw2robot.exporter already requires.
"""
import argparse
import contextlib
import errno
import http.server
import importlib
import ipaddress
import json
import logging
import os
import posixpath
import socket
import socketserver
import sys
import threading
import time
import urllib.parse
from pathlib import Path

from sw2robot._log import configure_cli_logging
from sw2robot._text_io import open_lf
from sw2robot.exporter.jointcfg import ConfigError
from sw2robot.exporter.jointcfg_text import yaml_config as _yaml_config
from sw2robot.exporter.package_file import PackageFileError
from sw2robot.exporter.package_paths import cad_mode as _cad_mode
from sw2robot.exporter.package_paths import graph_origin as _graph_origin
from sw2robot.exporter.sectioncfg import JOINTS, collision_section, joints_section

from . import vendor_fetch

# Compatibility imports for existing Python callers. Patch the consuming module in tests.
from .server.collision import (  # noqa: F401
    _build_collision,
    _collision_key,
    _run_coll_preview_job,
)
from .server.commit import (  # noqa: F401
    EditRefused,
    JointsYamlRefused,
    _commit_and_build,
    _commit_yaml,
    _hist,
    _history,
    _rebuild,
    _rebuild_cad,
    _urdf_joint_names,
    bring_up_to_date,
)
from .server.edit_front import BadRequest, check_request, plain_urdf_refusals
from .server.export import (  # noqa: F401
    _export_gate,
    _export_params,
    _export_snapshot,
    _export_target,
    _export_zip,
    _parse_export_query,
    _warn_dropped_geometry_on_export,
)
from .server.jobs import (  # noqa: F401
    _EXTRACT_STAGES,
    _cad_config_lock,
    _CancelExtract,
    _coll,
    _coll_preview_job,
    _coll_preview_lock,
    _configuration_lock,
    _job,
    _job_lock,
    _prog_extract_stage,
    _prog_finish,
    _prog_log,
    _prog_snapshot,
    _prog_start,
    _prog_update,
    _reset_coll_preview_job,
    _ros2_package_lock,
)
from .server.joint_rows import (  # noqa: F401
    _canonical_tree_payload,
    _flip_in_package_yaml,
    _flip_joint_in_yaml,
    _live_rows,
    _model_parts,
    _repoint_mimic_masters,
    _set_joint_limit,
    _set_joint_physics_yaml,
    _set_mimic_yaml,
    _zdir_to_rpy,
)
from .server.joint_values import (  # noqa: F401
    _physics_in_joint,
)
from .server.meshes import (  # noqa: F401
    _CTYPES,
    _convert_3dxml_to_glb,
    _preconvert_meshes,
    _to_single_mesh,
)
from .server.mirror import (  # noqa: F401
    _keep_mirror_planes,
    _reroot_rows,
)
from .server.package import (  # noqa: F401
    _build_missing_base_urdf,
    _clear_mesh_cache,
    _default_mass_links,
    _default_mass_names,
    _dir_is_package,
    _joint_drives_from_urdf,
    _joint_notes,
    _joint_notes_from_urdf,
    _link_names_inverse,
    _list_packages,
    _names_inverse,
    _parse_urdf,
    _read_colors,
    _read_frame_only,
    _rename_in_urdf,
    _resolve_package,
    _urdf_link_mesh_bytes,
    _urdf_root_link,
)
from .server.package_lock import (
    PACKAGE_HEADER,
    holding_open_package,
    package_id,
    package_lock,
    shown_package_refusal,
)
from .server.paths import (
    _DATA_DIR,
    WEB_DIR,
)
from .server.routes_collision import COLLISION_EDITS, CollisionRoutes
from .server.routes_export import ExportRoutes
from .server.routes_joints import JOINT_EDITS, JointRoutes
from .server.routes_links import LINK_EDITS, LinkRoutes
from .server.routes_robot import ROBOT_EDITS, RobotRoutes
from .server.solidworks import (  # noqa: F401
    _SW_PID_FILE,
    _SW_PID_FILE_LEGACY,
    _acquire_sw,
    _configurations_of,
    _keepalive_loop,
    _process_alive,
    _reap_orphaned_sw,
    _reap_spawned_sw,
    _record_spawned_pid,
    _shutdown_sw,
    _sldworks_pids,
    _sw,
    _warm_sw,
)
from .server.urdf_mode import (  # noqa: F401
    _rewrite_package_urls,
    _sw2urdf_status,
    _um,
    _um_close,
    _um_colors,
    _um_live_urdf,
    _um_load,
    _um_set_types,
)
from .server.variant_edits import (  # noqa: F401
    _VARIANT_BATCH_EDITS,
    VARIANT_POSTS,
    _apply_variant_body,
    _edit_link,
    _move_link_frame_settings,
    _tidy_spec,
)
from .server.variants import (  # noqa: F401
    _VARIANT_PREVIEW_CACHE,
    _VARIANT_PREVIEW_CACHE_LOCK,
    _VARIANT_PREVIEW_URDF,
    _collision_payload,
    _require_variant,
    _save_variant_yaml,
    _variant_preview,
    _variant_preview_cached,
)
from .server.yamldoc import (  # noqa: F401
    _parse_doc,
    _read_cfg,
)

logger = logging.getLogger(__name__)


POST_CHANGES = {
    "/api/configuration": "_post_configuration",
    "/api/set_limits": "_post_set_limits",
    "/api/set_physics": "_post_set_physics",
    "/api/set_axis": "_post_set_axis",
    "/api/set_types": "_post_set_types",
    "/api/set_mimic": "_post_set_mimic",
    "/api/redetect_couplings": "_post_redetect_couplings",
    "/api/set_base": "_post_set_base",
    "/api/set_root_pose": "_post_set_root_pose",
    "/api/root_cad_frame": "_post_root_cad_frame",
    "/api/set_exclude": "_post_set_exclude",
    "/api/set_sw2urdf_mode": "_post_set_sw2urdf_mode",
    "/api/set_material": "_post_set_material",
    "/api/set_masses": "_post_set_masses",
    "/api/set_link_inertial": "_post_set_link_inertial",
    "/api/set_mass_reviewed": "_post_set_mass_reviewed",
    "/api/set_joint_reviewed": "_post_set_joint_reviewed",
    "/api/set_mass_only": "_post_set_mass_only",
    "/api/set_collision": "_post_set_collision",
    "/api/set_frame_only": "_post_set_frame_only",
    "/api/set_mirror_limb": "_post_set_mirror_limb",
    "/api/set_color": "_post_set_color",
    "/api/set_inertial": "_post_set_inertial",
    "/api/rename": "_post_rename",
    "/api/add_port": "_post_add_port",
    "/api/remove_port": "_post_remove_port",
    "/api/clear_mesh_cache": "_post_clear_mesh_cache",
    "/api/reset_names": "_post_reset_names",
    "/api/undo": "_post_undo",
    "/api/redo": "_post_undo",
    **dict.fromkeys(sorted(VARIANT_POSTS), "_post_variant"),
}


POST_READS = {
    "/api/collision": "_post_collision",          # a live query, saves nothing
    "/api/collision/fit": "_post_collision_fit",  # returns primitives only
    "/api/client_log": "_post_client_log",        # writes the data folder
    "/api/mesh_versions": "_post_mesh_versions",
    "/api/update/apply": "_post_update_apply",    # the program, not a package
}





def _post_route(path):
    """``(handler name, changes the package)`` of the POST ``path``, or
    ``None`` when there is no such route."""
    if path in POST_CHANGES:
        return POST_CHANGES[path], True
    if path in POST_READS:
        return POST_READS[path], False
    return None


MAX_BODY = 256 * 1024 * 1024


REFUSED_BODY_WAIT = 2.0


def mesh_versions(pkg_dir, paths, resolve):
    """Say which file each ``/pkg/...`` mesh path is right now.

    The page keys its loaded meshes on ``(package, version)``: the same
    ``/pkg/meshes/<file>`` path names another file once another package is
    open or the file was rewritten (a new extract), so the path alone is no
    identity.  A version is the file's mtime and size; a path that names no
    file gets None.
    """
    versions = {}
    for path in paths:
        if not path.startswith("/pkg/"):
            versions[path] = None
            continue
        full = resolve(pkg_dir, path[len("/pkg/"):])
        try:
            st = os.stat(full) if full else None
        except OSError:
            st = None
        versions[path] = (f"{st.st_mtime_ns:x}-{st.st_size:x}"
                          if st is not None and os.path.isfile(full) else None)
    return {"package": os.path.realpath(pkg_dir), "versions": versions}


DEFAULT_HOST = "127.0.0.1"


DEFAULT_PORT = 8090


# The port the running server bound (set in serve()).  The self-update relaunch
# reads this (sw2robot.editor.update._current_bound_port) to reclaim the SAME
# port, so the page that reloads after an update reconnects at the same URL.
BOUND_PORT = None


# Modules the request handlers import lazily, imported once by serve()
# before the socket is bound.  Each request runs on its own thread, and
# the page's first calls arrive together: two threads that first import a
# package through two different submodules (one handler's
# ``skrobot.utils.convex_decomposition``, another's ``skrobot.utils.inertia``
# by way of urdf_writer) each take their submodule's import lock and then
# need the other's, because the package ``__init__`` imports both.  Python
# breaks that with ``_DeadlockError`` and the request answers 500.  With
# the packages imported up front, a handler's import is a dictionary
# lookup.  skrobot.planner (about a second to import) is left out: only
# the collision fit reaches it, through one submodule, so no second entry
# point races it.
_PRELOAD_MODULES = (
    "skrobot.coordinates",
    "skrobot.models",
    "skrobot.urdf",
    "skrobot.urdf.ros_config",     # a package skrobot.urdf does not import
    "skrobot.utils",
    "sw2robot.editor.autoinit",
    "sw2robot.editor.package_uri",
    "sw2robot.editor.update",
    "sw2robot.exporter.cad_motion",
    "sw2robot.exporter.cad_source",
    "sw2robot.exporter.collision",
    "sw2robot.exporter.collision_fit",
    "sw2robot.exporter.export",
    "sw2robot.exporter.geometry",
    "sw2robot.exporter.jointcfg",
    "sw2robot.exporter.jointsdoc",
    "sw2robot.exporter.limb_mirror",
    "sw2robot.exporter.mjcf_export",
    "sw2robot.exporter.model",
    "sw2robot.exporter.package_mounts",
    "sw2robot.exporter.package_revision",
    "sw2robot.exporter.ros2_package_state",
    "sw2robot.exporter.pipeline",
    "sw2robot.exporter.ros_export",
    "sw2robot.exporter.snapshots",
    "sw2robot.exporter.state",
    "sw2robot.exporter.swcom",
    "sw2robot.exporter.textures",
    "sw2robot.exporter.validate",
    "sw2robot.exporter.variant",
)


def _preload_modules():
    """Import :data:`_PRELOAD_MODULES` on the calling thread.

    :func:`serve` calls this before it binds the socket, so no request
    thread is the first to import one of them.
    """
    for name in _PRELOAD_MODULES:
        importlib.import_module(name)


def _default_root():
    """Default package root when the user gives no ``--root``: a double-clicked
    GUI exe has no useful CWD, so write under the Windows temp data dir; in a
    source checkout keep the historical ``output`` (relative to the CWD)."""
    if getattr(sys, "frozen", False):
        d = os.path.join(_DATA_DIR, "output")
        os.makedirs(d, exist_ok=True)
        return d
    return "output"


_LIVE_CAD_EDIT_PATHS = {
    "/api/configuration",
    "/api/set_limits", "/api/set_physics", "/api/set_axis",
    "/api/set_mimic", "/api/rename", "/api/set_color",
}


# The existing focused CAD controls edit shared settings. A covered override
# has to be edited in the layer editor, or the shared edit could be masked
# on rebuild (and an in-place URDF patch would disagree with the YAML).
_SHARED_CAD_EDITS = {
    **dict.fromkeys(("/api/set_limits", "/api/set_physics", "/api/set_axis",
                    "/api/set_mimic", "/api/redetect_couplings"), frozenset({"joints"})),
    "/api/set_types": {"joints", "mass_only"},
    "/api/set_base": {"joints", "base", "root_xyz", "root_rpy", "root_z_offset", "variants"},
    "/api/rename": {"link_names", "joint_names", "root_link_name"},
    "/api/reset_names": {"joints", "link_names", "joint_names", "root_link_name"},
    "/api/frame_links": {"coordinate_system_links"},
    "/api/cad_motion": {"solving", "lock_rotation"},
    "/api/subassembly_packages": {"packages"},
    "/api/root_cad_frame": {"world_link", "world_link_name"},
    "/api/set_root_pose": {"root_xyz", "root_rpy", "root_z_offset", "world_link"},
    "/api/set_exclude": {"exclude"},
    "/api/set_sw2urdf_mode": {"sw2urdf_config"},
    "/api/set_material": {"densities", "masses"},
    "/api/set_masses": {"masses", "densities"},
    "/api/set_mass_reviewed": {"mass_reviewed"},
    "/api/set_joint_reviewed": {"joint_reviewed"},
    "/api/set_mass_only": {"mass_only"},
    "/api/set_collision": {"collision"},
    "/api/set_frame_only": {"frame_only"},
    "/api/set_mirror_limb": {"mirror_limbs"},
    "/api/set_color": {"colors"},
    "/api/add_port": {"ports"},
    "/api/remove_port": {"ports"},
}


_LINK_MAP_EDITS = {"/api/set_material", "/api/set_masses", "/api/set_collision", "/api/set_color"}


def _run_extract(sldasm, configuration=None):
    """Background thread: SolidWorks extract + build -> module package.

    ``configuration`` -- extract THIS assembly configuration instead of the
    file's saved-active one.  Configurations can suppress whole components and
    swap a part for another length/variant, so the choice changes what comes
    out; None keeps the previous behaviour (whatever the file was saved on)."""
    def progress(msg):
        # cooperative cancel: the extract calls progress() between COM steps
        # (per phase, per mesh), so raising here aborts at the next checkpoint
        if _job.get("cancel"):
            raise _CancelExtract()
        msg = str(msg)
        _job["log"].append(msg)          # heartbeat + legacy /status still read this
        _prog_log(msg)
        _prog_extract_stage(msg)         # classify -> unified stage/frac
        print(f"[sw2robot.web] extract: {msg}")

    # COM calls (launch, first contact with an idle session, OpenDoc6
    # loading a big assembly) block with no events for tens of seconds to
    # minutes; whenever the log goes silent for 10 s, fill the silence with
    # elapsed time + the phase we are stuck in, for the WHOLE job
    hb_stop = threading.Event()

    def heartbeat():
        import subprocess
        t0 = time.time()
        real = lambda: [ln for ln in _job["log"]
                        if not ln.startswith("... still")]
        last_n, last_t = len(real()), time.time()
        while not hb_stop.wait(10.0):
            n = len(real())
            if n != last_n:               # progress flowed; stay quiet
                last_n, last_t = n, time.time()
                continue
            try:
                out = subprocess.run(
                    ["tasklist", "/FI", "IMAGENAME eq SLDWORKS.exe",
                     "/FO", "CSV", "/NH"],
                    capture_output=True, text=True, timeout=10).stdout
                detail = f"{out.count('SLDWORKS.exe')} SolidWorks " \
                         f"process(es) alive"
            except Exception:
                detail = "process count unavailable"
            phase = (real() or ["starting"])[-1]
            line = (f"... still waiting "
                    f"({int(time.time() - last_t)}s in this "
                    f"phase, {int(time.time() - t0)}s total, "
                    f"{detail}) -- phase: {phase[:70]}")
            _job["log"].append(line)
            _prog_log(line)
            _prog_update(sub=line)

    threading.Thread(target=heartbeat, daemon=True).start()
    try:
        from . import core
        progress(f"extracting {os.path.basename(sldasm)}"
                 + (f" @ configuration {configuration!r}" if configuration
                    else "")
                 + " -- this opens a throwaway COPY in a hidden SolidWorks "
                   "instance (the original is never modified)")
        from sw2robot.exporter.swcom import solidworks_job_lock

        def _cancel_check():
            if _job.get("cancel"):
                raise _CancelExtract()

        # one SolidWorks job at a time across editors / CLI runs: held from
        # BEFORE the session is acquired, so whether we spawned SolidWorks or
        # were handed another job's process is decided with nobody racing us
        # -- and that is also what makes the spawned-PID record trustworthy
        with solidworks_job_lock(progress=progress, check=_cancel_check), _ros2_package_lock:
            sw = _acquire_sw(progress)
            try:
                state = core.extract_and_import(
                    sldasm, out_dir=_Handler.root_dir, progress=progress,
                    sw=sw, configuration=configuration)
            except ValueError as e:
                # "no usable components" out of the USER's SolidWorks does not
                # mean the assembly is broken: a session busy with the user's
                # own documents can hand back a copy whose component tree is
                # empty.  A private instance opens it from scratch, so retry
                # there once rather than telling the user their CAD cannot be
                # read.
                if not (getattr(sw, "_attached", False)
                        and "no usable components" in str(e)):
                    raise
                progress("the running SolidWorks returned an empty assembly "
                         "(it is busy with your own documents); retrying in a "
                         "private instance ...")
                _sw["sess"] = None
                from sw2robot.exporter.swcom import SolidWorks
                before = _sldworks_pids()
                sw = SolidWorks(visible=False)
                for pid in _sldworks_pids() - before:
                    _record_spawned_pid(pid)
                _sw["sess"] = sw
                state = core.extract_and_import(
                    sldasm, out_dir=_Handler.root_dir, progress=progress,
                    sw=sw, configuration=configuration)
        _job["package"] = str(state.package_dir)
        _preconvert_meshes(str(state.package_dir))
        progress(f"done -> {state.package_dir} (SolidWorks kept warm for "
                 f"the next extraction)")
        _job["running"] = False          # clear BEFORE _prog_finish opens the
        _prog_finish(result={"package": str(state.package_dir)})   # busy-guard
    except _CancelExtract:
        # the COM sequence was aborted mid-flight, so the warm session may hold
        # a half-open doc -- tear it down so the next extraction starts clean
        _job["cancelled"] = True
        _job["log"].append("cancelled by user; resetting SolidWorks session ...")
        _prog_log("cancelled by user; resetting SolidWorks session ...")
        print("[sw2robot.web] extract CANCELLED by user")
        try:
            _shutdown_sw()
        except Exception:
            pass
        _job["log"].append("cancelled.")
        _job["running"] = False          # clear BEFORE _prog_finish (see above)
        _prog_finish(cancelled=True)
    except Exception as e:
        import traceback

        from sw2robot.exporter.swcom import SolidWorksUnavailable
        _job["error"] = f"{type(e).__name__}: {e}"
        _job["running"] = False          # clear BEFORE _prog_finish (see above)
        _prog_finish(error=f"{type(e).__name__}: {e}")
        print(f"[sw2robot.web] extract FAILED: {e!r}")
        traceback.print_exc()     # full traceback -> the exact failing line
        # Drop the cached session on anything that smells like a lost/failed
        # SolidWorks connection -- a couldn't-start/license error, a COM RPC
        # failure, or a dead instance -- so the NEXT extraction starts clean
        # and recovers the moment the license server is back (instead of
        # forever reusing a wedged session).
        if (isinstance(e, SolidWorksUnavailable)
                or "-2147417848" in repr(e) or "-2147417856" in repr(e)
                or "com_error" in type(e).__name__.lower()
                or "-21474" in repr(e)):
            _shutdown_sw()         # tear the wedged session down, then forget it
    finally:
        hb_stop.set()


GET_CHANGES = {"/api/open"}
# GET routes whose answer is the open package (an export): like every
# POST_CHANGES, refused when the page shows another one
GET_OF_PACKAGE = {"/api/export/zip", "/api/export/zip/start"}


class _Handler(JointRoutes, LinkRoutes, RobotRoutes, CollisionRoutes, ExportRoutes,
               http.server.BaseHTTPRequestHandler):
    pkg_dir = None      # current package; set by serve()/api_open
    urdf_rel = None
    robot_name = None
    root_dir = None
    default_variant = None  # build variant the editor opens with (--variant)
    # The live collision query is 33 ms of real work but cost ~250 ms per
    # drag step: a delayed-ACK / Nagle stall on the small POST exchange.
    # Three belts: HTTP/1.1 keep-alive (the browser reuses ONE connection
    # for the whole drag instead of reopening per query -- the big win),
    # TCP_NODELAY (no Nagle hold), and a buffered wfile (headers + body
    # leave in one send() instead of two).  Every response here sets a
    # Content-Length, which keep-alive requires.
    protocol_version = "HTTP/1.1"
    wbufsize = -1

    def setup(self):
        super().setup()
        try:
            self.connection.setsockopt(
                socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except OSError:
            pass

    # -- helpers ----------------------------------------------------------
    def _send_bytes(self, data, ctype, code=200):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()
        self.wfile.write(data)

    def _send_json(self, obj, code=200):
        self._send_bytes(json.dumps(obj).encode(), "application/json", code)

    def _send_file(self, path):
        ext = os.path.splitext(path)[1].lower()
        with open(path, "rb") as f:
            self._send_bytes(f.read(), _CTYPES.get(ext,
                                                   "application/octet-stream"))

    def _resolve(self, root, rel):
        """Join + normalise; return None on directory escape."""
        rel = posixpath.normpath(urllib.parse.unquote(rel)).lstrip("/")
        if rel.startswith(".."):
            return None
        root = os.path.normpath(root)
        full = os.path.normpath(os.path.join(root, *rel.split("/")))
        # commonpath (not startswith) so a sibling like <root>-evil can't pass
        # the containment check; matches package_uri._inside
        try:
            if os.path.commonpath([root, full]) != root:
                return None
        except ValueError:                 # different drives (Windows) -> outside
            return None
        return full

    def _cad_source_report(self, source_root=None, last=False):
        from sw2robot.exporter import cad_source

        cls = type(self)
        if not cls.urdf_rel:
            return {"status": "no_manifest", "changes": [], "mounts": {}}
        if source_root is not None:
            return cad_source.check_package(cls.pkg_dir, cls.robot_name, source_root=source_root)
        if last:
            report = cad_source.last_operation_report(cls.pkg_dir)
            if report is not None:
                return report
        return cad_source.operation_report(cls.pkg_dir, cls.robot_name)

    def _diagnostics(self):
        from sw2robot.exporter.export import read_export_diagnostics

        cls = type(self)
        data = (read_export_diagnostics(os.path.join(cls.pkg_dir, cls.urdf_rel))
                if cls.urdf_rel and _cad_mode(cls.pkg_dir) else {})
        return {"dropped_hidden_components": data.get("dropped_hidden_components", []),
                "default_actuator_limits": data.get("default_actuator_limits", [])}

    def _info(self, build_warning=None):
        cls = type(self)
        if not cls.urdf_rel:
            return {"name": None, "urdf": None, "mode": None}
        # 'cad' = joints.yaml + build() path; 'urdf' = direct overlay editing
        # (the frontend gates URDF-only controls such as inertial editing on this)
        from sw2robot.exporter import snapshots
        from sw2robot.exporter.ros_export import (
            owns_colcon_ignore,
            read_ros_package_destination,
        )

        src, cfg = _graph_origin(cls.pkg_dir)
        warning = None
        try:
            saved = snapshots.read(cls.pkg_dir) if _cad_mode(cls.pkg_dir) else {}
        except (ValueError, OSError) as exc:
            saved = {}
            warning = f"Offline switching disabled. Cannot read {snapshots.INDEX}: {exc}"
        cad = _cad_mode(cls.pkg_dir)
        # the edits a plain URDF refuses, with the reason: the page greys
        # their controls out with it instead of failing after the click
        refused = {} if cad else plain_urdf_refusals(
            {**ROBOT_EDITS, **LINK_EDITS, **JOINT_EDITS, **COLLISION_EDITS},
            cls.pkg_dir, cls.urdf_rel)
        return {"name": cls.robot_name, "urdf": "/pkg/" + cls.urdf_rel,
                "mode": "cad" if cad else "urdf",
                "refused_edits": refused,
                **self._diagnostics(),
                # what a re-extract would re-open, and on which configuration.
                # A null source disables the clear-mesh-cache control -- there
                # would be nothing to rebuild the meshes from.
                "source_assembly": src,
                "configuration": cfg,
                "offline_configurations": list(saved.get("snapshots", {})),
                "package": package_id(cls.pkg_dir, cls.urdf_rel),
                "configuration_warning": " ".join(w for w in (warning, build_warning) if w) or None,
                "build_warning": build_warning,
                "sw2urdf": _sw2urdf_status(cls.pkg_dir, cls.urdf_rel),
                "ros2_package": self._ros2_package_status(),
                "variant": cls.default_variant,
                "ros_pkg_dir": read_ros_package_destination(cls.pkg_dir),
                "colcon_ignore": Path(cls.pkg_dir, "COLCON_IGNORE").is_file(),
                "colcon_ignore_owned": owns_colcon_ignore(cls.pkg_dir),
                "cad_source": self._cad_source_report()}

    def _take_body(self):
        """Read the body into ``self._body``; ``False`` when it was refused
        (the refusal has been sent and the connection will close)."""
        self._body = b""
        if self.headers.get("Transfer-Encoding"):
            return self._refuse_body(411, "chunked bodies are not accepted; "
                                          "send a Content-Length")
        raw = self.headers.get("Content-Length")
        if raw is None:
            return True
        try:
            n = int(raw.strip())
        except ValueError:
            return self._refuse_body(400, f"bad Content-Length {raw!r}")
        if n < 0:
            return self._refuse_body(400, f"bad Content-Length {raw!r}")
        if n > MAX_BODY:
            return self._refuse_body(
                413, f"body of {n} bytes is over the {MAX_BODY} accepted")
        data = self.rfile.read(n)
        if len(data) < n:          # the client went away mid-body
            self.close_connection = True
            return False
        self._body = data
        return True

    def _refuse_body(self, code, message):
        self.close_connection = True
        data = json.dumps({"error": message}).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Connection", "close")
        self.end_headers()
        self.wfile.write(data)
        self.wfile.flush()
        # Closing a socket with unread data resets the connection, and the
        # client can lose the answer.  So say that the answer is complete,
        # then throw away what still arrives until the client closes too,
        # for a short time at most.
        until = time.monotonic() + REFUSED_BODY_WAIT
        try:
            self.connection.shutdown(socket.SHUT_WR)
            left = REFUSED_BODY_WAIT
            while left > 0:
                self.connection.settimeout(left)
                if not self.connection.recv(65536):
                    break
                left = until - time.monotonic()
        except OSError:
            pass  # the client has gone, or sends for longer than we wait
        return False

    def body_bytes(self):
        """The request's body, as read by ``_take_body``."""
        return self._body

    def json_body(self):
        """The request's JSON body (``{}`` when empty).

        Raises
        ------
        ValueError
            The body is not JSON.
        """
        return json.loads(self._body or b"{}")

    def _post_mesh_versions(self, parsed):
        """POST /api/mesh_versions  {"paths": ["/pkg/meshes/a.stl", ...]}"""
        cls = type(self)
        body = self.json_body()
        paths = body.get("paths") if isinstance(body, dict) else None
        if not isinstance(paths, list) \
                or not all(isinstance(p, str) for p in paths):
            return self._send_json({"error": "paths must be a list"}, 400)
        if not cls.pkg_dir:
            return self._send_json({"error": "no package open"}, 400)
        return self._send_json(mesh_versions(cls.pkg_dir, paths,
                                             self._resolve))

    def _post_variant(self, parsed):
        """POST one of VARIANT_POSTS"""
        return self._variant_post(parsed.path)

    def do_GET(self):
        if not self._take_body():
            return None
        parsed = urllib.parse.urlparse(self.path)
        path, query = parsed.path, urllib.parse.parse_qs(parsed.query)
        if path in ("/api/export/zip", "/api/export/zip/start"):
            # An explicit empty destination clears the saved location.
            layout = urllib.parse.parse_qs(parsed.query, keep_blank_values=True)
            if "ros_pkg_dir" in layout:
                query["ros_pkg_dir"] = layout["ros_pkg_dir"]
        cls = type(self)
        try:
            if path in ("/", "/index.html"):
                return self._send_file(os.path.join(WEB_DIR, "index.html"))
            if path == "/api/diagnostics":
                return self._send_json(self._diagnostics())
            if path == "/api/info":
                return self._get_info(path, query, cls)
            if path == "/api/ros2_package":
                return self._send_json(self._ros2_package_status())
            if path == "/api/cad_source":
                return self._get_cad_source(path, query, cls)
            if path == "/api/joint_config":
                return self._joint_config()
            if path == "/api/cad_motion":
                return self._cad_motion()
            if path == "/api/list":
                return self._send_json(_list_packages(cls.root_dir))
            if path == "/api/version":
                return self._get_version(path, query, cls)
            if path == "/api/update/status":
                return self._get_update_status(path, query, cls)
            if path == "/api/recent":
                return self._get_recent(path, query, cls)
            if path == "/api/frame_links":
                return self._frame_links()
            if path == "/api/collision_config":
                return self._get_collision_config(path, query, cls)
            if path == "/api/root_cad_frame":
                return self._get_root_cad_frame(path, query, cls)
            if path == "/api/root_pose":
                return self._get_root_pose(path, query, cls)
            if path == "/api/mirror_attach_suggest":
                return self._get_mirror_attach_suggest(path, query, cls)
            if path == "/api/components":
                return self._get_components(path, query, cls)
            if path == "/api/subassembly_packages":
                return self._subassembly_packages()
            if path in ("/api/subassemblies", "/api/canonical_tree",
                        "/api/collapse_preview",
                        "/api/collapsed_preview_urdf"):
                return self._get_subassemblies(path, query, cls)
            if path == "/api/fs":
                return self._get_fs(path, query, cls)
            if path == "/api/history":
                return self._get_history(path, query, cls)
            if path == "/api/swstatus":
                return self._get_swstatus(path, query, cls)
            if path == "/api/release_sw":
                return self._get_release_sw(path, query, cls)
            if path.startswith("/ros-pkg/"):
                return self._get_ros_pkg(path, query, cls)
            if path == "/api/collision/init":
                return self._get_collision_init(path, query, cls)
            if path == "/api/auto_limits":
                return self._get_auto_limits(path, query, cls)
            if path == "/api/auto_limits/cancel":
                return self._get_auto_limits_cancel(path, query, cls)
            if path == "/api/auto_limits/status":
                return self._get_auto_limits_status(path, query, cls)
            if path == "/api/configurations":
                return self._get_configurations(path, query, cls)
            if path == "/api/extract":
                return self._get_extract(path, query, cls)
            if path == "/api/progress":
                return self._get_progress(path, query, cls)
            if path == "/api/extract/status":
                return self._send_json(_job)
            if path == "/api/extract/cancel":
                return self._get_extract_cancel(path, query, cls)
            if path in GET_OF_PACKAGE and self._refuse_other_package():
                return None
            if path in GET_CHANGES:      # only /api/open
                with holding_open_package(lambda: cls.pkg_dir):
                    return self._get_open(path, query, cls)
            if (path in ("/api/export/zip", "/api/export/zip/start")
                    and ("ros_pkg_dir" in query or "colcon_ignore" in query)):
                # A normal ZIP link stays a plain GET. Opting into server-side
                # writes requires a header browsers cannot send cross-origin
                # without a CORS preflight, and a host served by this editor.
                host = urllib.parse.urlsplit("//" + self.headers.get("Host", "")).hostname
                # A port forward can preserve a loopback Host even when the
                # accepted socket has the container's network address.
                allowed_hosts = {"localhost", DEFAULT_HOST, socket.gethostname().lower(),
                                 self.connection.getsockname()[0]}
                if (self.headers.get("X-Sw2robot-Export-Layout") != "1"
                        or self.headers.get("Sec-Fetch-Site") not in (None, "same-origin", "none")
                        or host not in allowed_hosts):
                    return self._send_json({"error": "invalid local file export request"}, 403)
            if path == "/api/export/zip":
                return self._get_export_zip(path, query, cls)
            if path == "/api/export/zip/start":
                return self._get_export_zip_start(path, query, cls)
            if path == "/api/export/zip/cancel":
                return self._get_export_zip_cancel(path, query, cls)
            if path == "/api/export/log":
                return self._get_export_log(path, query, cls)
            if path == "/api/export/zip/download":
                return self._get_export_zip_download(path, query, cls)
            if path == "/api/launch_it.sh":
                return self._get_launch_it_sh(path, query, cls)
            if path == "/api/collision/preview/init":
                return self._get_collision_preview_init(path, query, cls)
            if path == "/api/collision/preview/cancel":
                return self._get_collision_preview_cancel(path, query, cls)
            if path == "/api/collision/preview/status":
                return self._get_collision_preview_status(path, query, cls)
            if path.startswith("/pkg/"):
                return self._get_pkg(path, query, cls)
            # other static assets from sw2robot/editor/web/
            full = self._resolve(WEB_DIR, path)
            if full and os.path.isfile(full):
                return self._send_file(full)
            if path.startswith("/vendor/"):
                # three.js / urdf-loader are not in this install: say why
                print(f"[sw2robot.web] ERROR: {path} not found -- the "
                      f"vendored web libraries are missing; "
                      f"{vendor_fetch.FETCH_HINT}", file=sys.stderr)
                return self.send_error(
                    404, "vendored web library missing; "
                         + vendor_fetch.FETCH_HINT)
            return self.send_error(404)
        except BrokenPipeError:
            pass
        except Exception as e:           # surface failures to the client
            self._send_failure(e)

    def _send_failure(self, exc):
        """Answer a request whose route raised ``exc``, for every route.

        The answer is ``{"error": message}`` in a JSON body: the message may
        span lines (a YAML parser's does), and a status line must hold one.
        A package file that cannot be read (joints.yaml, graph.json, the
        URDF, a sidecar) is the user's to repair, and the message names it:
        400.  Anything else is the server's failure: 500."""
        logger.error(f"[sw2robot.web] {self.path}: {exc!r}")
        code = 400 if isinstance(exc, (ConfigError, PackageFileError)) else 500
        try:
            self._send_json({"error": str(exc) or type(exc).__name__}, code)
        except OSError as e:
            # the client is gone, or the route had begun its answer
            logger.warning(f"[sw2robot.web] {self.path}: the error was not sent: {e!r}")

    def _switch_configuration(self, body):
        """Make saved configuration ``body["configuration"]`` the package's
        active one and rebuild from its snapshot; a failed rebuild puts the
        previous selection back."""
        from sw2robot.exporter import snapshots
        from sw2robot.exporter.ros_export import _atomic_write

        cls = type(self)
        pkg = cls.pkg_dir
        with _configuration_lock:
            index = snapshots.read(pkg) if pkg and _cad_mode(pkg) else {}
            name = body.get("configuration") if isinstance(body, dict) else None
            if (not isinstance(name, str) or name not in index.get("snapshots", {})
                    or set(body) != {"configuration"}):
                return self._send_json({"error": "unknown offline configuration"}, 400)
            path = os.path.join(pkg, snapshots.INDEX)
            with open(path, "rb") as f:
                previous = f.read()
            yml = os.path.join(pkg, cls.robot_name + ".joints.yaml")
            snapshots.write(pkg, {**index, "active": name})
            done = False
            try:
                _rebuild(pkg, yml)
                done = True
            finally:
                if not done:
                    _atomic_write(path, previous)
                    snapshots.activate(pkg, index)
                    _rebuild(pkg, yml)
        return self._send_json(self._info())

    def do_POST(self):
        if not self._take_body():
            return None
        path = urllib.parse.urlparse(self.path).path
        if path in POST_READS:
            return self._dispatch_post()
        with holding_open_package(lambda: type(self).pkg_dir):
            if self._refuse_other_package():
                return None
            return self._dispatch_post()

    def _dispatch_post(self):
        parsed = urllib.parse.urlparse(self.path)
        live = parsed.path in _LIVE_CAD_EDIT_PATHS
        if live and _job["running"] and _cad_mode(type(self).pkg_dir):
            return self._send_json({"error": "an extraction is running"}, 409)
        keys = _SHARED_CAD_EDITS.get(parsed.path, set())
        if parsed.path in VARIANT_POSTS:
            keys = keys | {"variants"}
        shared_keys = keys
        with contextlib.ExitStack() as locks:
            if live or keys or parsed.path in ("/api/undo", "/api/redo"):
                locks.enter_context(_cad_config_lock)
            if live:
                locks.enter_context(_ros2_package_lock)
            raw_body = None

            def read_json():
                nonlocal raw_body
                if raw_body is None:
                    raw_body = self.body_bytes()
                return json.loads(raw_body or b"{}")

            try:
                cls = type(self)
                if shared_keys and cls.pkg_dir and cls.urdf_rel and _cad_mode(cls.pkg_dir):
                    from sw2robot.exporter.jointcfg import configuration_layers

                    _, active = _graph_origin(cls.pkg_dir)
                    if active:
                        path = Path(cls.pkg_dir) / (Path(cls.urdf_rel).stem + ".joints.yaml")
                        if path.is_file():
                            txt = path.read_text(encoding="utf-8")
                            try:
                                shared, layers = configuration_layers(_yaml_config(txt))
                            except ValueError as e:
                                return self._send_json({"error": f"invalid joints.yaml: {e}"}, 400)
                            override = layers.get(active, {})
                            masked = shared_keys & override.keys()
                            # A new multi-configuration package inherits the CAD tree.
                            # Without joint rows a live URDF patch would not persist.
                            if (JOINTS in shared_keys and not joints_section(shared)
                                    and Path(cls.pkg_dir, "configurations.yaml").is_file()
                                    and parsed.path in ("/api/set_limits", "/api/set_types",
                                                        "/api/set_physics", "/api/set_axis")):
                                masked.add("joints")
                            if masked and parsed.path in _LINK_MAP_EDITS:
                                edit = read_json()
                                link = edit.get("link")
                                inverse = _link_names_inverse(txt, cls.pkg_dir)
                                keys = {inverse.get(link, link)} if isinstance(link, str) else set()
                                if parsed.path == "/api/set_material" and "links" in edit:
                                    links = edit["links"]
                                    keys = {inverse.get(n, n) for n in links if isinstance(n, str)} \
                                        if isinstance(links, list) else set()
                                if parsed.path == "/api/set_collision" and edit.get("key") in (
                                    collision_section(shared) or {}
                                ):
                                    keys = {edit["key"]}
                                masked = {name for name in masked if not isinstance(override[name], dict)
                                          or keys.intersection(override[name])}
                            elif masked and parsed.path == "/api/rename":
                                edit = read_json()
                                kind = edit.get("kind")
                                old = (edit.get("old") or "").strip()
                                if kind == "link" and old == _urdf_root_link(cls.pkg_dir, cls.urdf_rel):
                                    masked &= {"root_link_name"}
                                elif kind in ("link", "joint"):
                                    name = "link_names" if kind == "link" else "joint_names"
                                    key = _names_inverse(txt, name, cls.pkg_dir).get(old, old)
                                    masked = {name} if name in masked and (
                                        not isinstance(override[name], dict) or key in override[name]
                                    ) else set()
                            if masked:
                                return self._send_json({
                                    "error": f"{active} overrides {', '.join(sorted(masked))}. "
                                             "Edit those settings in Joint configuration."
                                }, 409)
                route = parsed.path.removeprefix("/api/")
                edit = (ROBOT_EDITS.get(route) or LINK_EDITS.get(route))
                if edit and edit.reads_body and _cad_mode(cls.pkg_dir) and route in {
                        "set_base", "set_root_pose", "add_port", "rename",
                        "set_exclude", "set_mirror_limb", "set_inertial", "set_link_inertial"}:
                    body = read_json()
                    try:
                        check_request(body, edit.fields)
                    except BadRequest as e:
                        return self._send_json({"error": str(e)}, 400)
                if parsed.path == "/api/mesh_versions":
                    return self._post_mesh_versions(parsed)
                if parsed.path == "/api/configuration":
                    return self._post_configuration(parsed, read_json)
                if parsed.path == "/api/joint_config":
                    return self._joint_config(write=True)
                if parsed.path == "/api/reset_overrides":
                    return self._reset_overrides(read_json())
                if parsed.path == "/api/ros2_package":
                    return self._regenerate_ros2_package()
                if parsed.path == "/api/frame_links":
                    return self._frame_links(save=True)
                if parsed.path == "/api/cad_motion":
                    return self._cad_motion(write=True)
                if parsed.path == "/api/collision":
                    return self._post_collision(parsed)
                if parsed.path == "/api/set_limits":
                    return self._post_set_limits(parsed)
                if parsed.path == "/api/set_physics":
                    return self._post_set_physics(parsed)
                if parsed.path == "/api/set_axis":
                    return self._post_set_axis(parsed)
                if parsed.path == "/api/set_types":
                    return self._post_set_types(parsed)
                if parsed.path == "/api/set_mimic":
                    return self._post_set_mimic(parsed)
                if parsed.path == "/api/redetect_couplings":
                    return self._post_redetect_couplings(parsed)
                if parsed.path == "/api/subassembly_packages":
                    return self._subassembly_packages(edit=True)
                if parsed.path in VARIANT_POSTS:
                    return self._variant_post(parsed.path)
                if parsed.path == "/api/set_base":
                    return self._post_set_base(parsed)
                if parsed.path == "/api/root_cad_frame":
                    return self._post_root_cad_frame(parsed)
                if parsed.path == "/api/set_root_pose":
                    return self._post_set_root_pose(parsed)
                if parsed.path == "/api/client_log":
                    return self._post_client_log(parsed)
                if parsed.path == "/api/set_exclude":
                    return self._post_set_exclude(parsed)
                if parsed.path == "/api/set_sw2urdf_mode":
                    return self._post_set_sw2urdf_mode(parsed)
                if parsed.path == "/api/set_material":
                    return self._post_set_material(parsed)
                if parsed.path == "/api/set_masses":
                    return self._post_set_masses(parsed)
                if parsed.path == "/api/set_mass_reviewed":
                    return self._post_set_mass_reviewed(parsed)
                if parsed.path == "/api/set_joint_reviewed":
                    return self._post_set_joint_reviewed(parsed)
                if parsed.path == "/api/set_mass_only":
                    return self._post_set_mass_only(parsed)
                if parsed.path == "/api/set_collision":
                    return self._post_set_collision(parsed)
                if parsed.path == "/api/collision/fit":
                    return self._post_collision_fit(parsed)
                if parsed.path == "/api/set_frame_only":
                    return self._post_set_frame_only(parsed)
                if parsed.path == "/api/set_mirror_limb":
                    return self._post_set_mirror_limb(parsed)
                if parsed.path == "/api/set_color":
                    return self._post_set_color(parsed)
                if parsed.path == "/api/set_link_inertial":
                    return self._post_set_link_inertial(parsed)
                if parsed.path == "/api/set_inertial":
                    return self._post_set_inertial(parsed)
                if parsed.path == "/api/rename":
                    return self._post_rename(parsed)
                if parsed.path == "/api/add_port":
                    return self._post_add_port(parsed)
                if parsed.path == "/api/remove_port":
                    return self._post_remove_port(parsed)
                if parsed.path == "/api/clear_mesh_cache":
                    return self._post_clear_mesh_cache(parsed)
                if parsed.path == "/api/reset_names":
                    return self._post_reset_names(parsed)
                if parsed.path in ("/api/undo", "/api/redo"):
                    return self._post_undo(parsed)
                if parsed.path == "/api/update/apply":
                    return self._post_update_apply(parsed)
                return self.send_error(404)
            except BrokenPipeError:
                pass
            except EditRefused as e:
                logger.error(f"[sw2robot.web] {self.path}: edit not kept: {e.reason}")
                return self._send_json(
                    {"error": f"the edit was not saved: {e.reason}",
                     "applied": e.applied, "missed": e.missed,
                     "not_saved": [e.reason],
                     "reasons": {str(k): v for k, v in e.reasons.items()}},
                    409)
            except JointsYamlRefused as e:
                print(f"[sw2robot.web] {self.path}: joints.yaml left unchanged, "
                      f"the edit would add: {e}")
                return self._send_json(
                    {"error": "the edit would leave joints.yaml broken, so it "
                              f"was not saved: {e}",
                     "problems": e.problems}, 409)
            except ConfigError as e:
                print(f"[sw2robot.web] {self.path}: joints.yaml not edited: {e}")
                return self._send_json(
                    {"error": f"joints.yaml cannot be edited: {e}"}, 400)
            except (json.JSONDecodeError, PackageFileError) as e:
                self._send_failure(e)
            except Exception as e:
                # HTTP boundary: rollback has unwound. Give the editor a JSON error
                # even for an unexpected exception instead of dropping the connection.
                logger.exception("POST %s failed", parsed.path)
                try:
                    self._send_json({"error": f"{type(e).__name__}: {e}"}, 500)
                except OSError:
                    pass

    def log_message(self, fmt, *args):   # quiet; errors print above
        pass

    def _get_cad_source(self, path, query, cls):
        """GET /api/cad_source"""
        return self._send_json(self._cad_source_report(
            (query.get("source_root") or [None])[0],
            last=query.get("last") == ["1"]))

    def _get_version(self, path, query, cls):
        """GET /api/version"""
        # current build vs the latest GitHub Release (cached; ?force=1
        # re-checks).  Drives the in-browser update banner / version chip.
        from . import update
        return self._send_json(
            update.check_for_update(force="force" in query))

    def _get_update_status(self, path, query, cls):
        """GET /api/update/status"""
        from . import update
        return self._send_json(update.update_status())

    def _get_recent(self, path, query, cls):
        """GET /api/recent"""
        from . import core
        return self._send_json(core.sw_recent_assemblies())

    def _get_fs(self, path, query, cls):
        """GET /api/fs"""
        # tiny server-side file browser: the OS file dialog cannot
        # hand a PATH to the page, so the page browses through us
        target = (query.get("path") or [""])[0]
        if not target:
            roots = []
            import string
            for d in string.ascii_uppercase:
                if os.path.exists(f"{d}:\\"):
                    roots.append(f"{d}:\\")
            if _Handler.root_dir and os.path.isdir(_Handler.root_dir) \
                    and _Handler.root_dir not in roots:
                roots.append(_Handler.root_dir)
            return self._send_json(
                {"path": "", "parent": None,
                 "dirs": [{"name": r, "path": r, "package": False}
                          for r in roots],
                 "files": []})
        p = os.path.abspath(target)
        if not os.path.isdir(p):
            return self._send_json({"error": f"not a dir: {p}"},
                                   400)
        dirs, files = [], []
        try:
            for e in sorted(os.listdir(p), key=str.lower):
                full = os.path.join(p, e)
                if e.startswith(("~$", ".")):
                    continue
                if os.path.isdir(full):
                    dirs.append({"name": e, "path": full,
                                 "package": _dir_is_package(full)})
                elif e.lower().endswith((".sldasm", ".sldprt", ".urdf")):
                    files.append({"name": e, "path": full})
        except OSError as e:
            return self._send_json({"error": str(e)}, 400)
        parent = os.path.dirname(p.rstrip("\\/"))
        return self._send_json(
            {"path": p,
             "parent": parent if parent != p else None,
             "dirs": dirs[:400], "files": files[:400]})

    def _get_swstatus(self, path, query, cls):
        """GET /api/swstatus"""
        from . import core
        return self._send_json(core.sw_session_status())

    def _get_release_sw(self, path, query, cls):
        """GET /api/release_sw"""
        # cleanly close the warm session (call BEFORE killing the
        # server process, which would orphan SolidWorks instead)
        had = _sw.get("sess") is not None
        _shutdown_sw()
        return self._send_json({"released": had})

    def _get_configurations(self, path, query, cls):
        """GET /api/configurations"""
        # what the assembly-configuration picker offers, before the
        # (multi-minute) extract commits to one
        target = (query.get("path") or [""])[0]
        target = os.path.abspath(os.path.expanduser(
            target.strip().strip('"')))
        if not (os.path.isfile(target)
                and target.lower().endswith((".sldasm", ".sldprt"))):
            return self._send_json(
                {"error": f"not a .sldasm/.sldprt file: {target}"}, 400)
        try:
            names, src = _configurations_of(target)
        except Exception as e:
            return self._send_json(
                {"configurations": [], "source": "error",
                 "error": f"{type(e).__name__}: {e}"})
        return self._send_json({"configurations": names,
                                "source": src})

    def _get_extract(self, path, query, cls):
        """GET /api/extract"""
        target = (query.get("path") or [""])[0]
        target = os.path.abspath(os.path.expanduser(
            target.strip().strip('"')))
        if not (os.path.isfile(target)
                and target.lower().endswith((".sldasm", ".sldprt"))):
            return self._send_json(
                {"error": f"not a .sldasm/.sldprt file: {target}"}, 400)
        # "" = keep the file's saved-active configuration
        cfg = (query.get("configuration") or [""])[0].strip() or None
        if not _prog_start("extract", _EXTRACT_STAGES):
            return self._send_json(
                {"error": "a job is already running"}, 409)
        with _job_lock:
            _job.update(running=True, log=[], error=None,
                        package=None, cancel=False, cancelled=False)
        try:
            threading.Thread(target=_run_extract, args=(target, cfg),
                             daemon=True).start()
        except (RuntimeError, OSError) as e:
            # release the guard the never-started worker can't (see the
            # export /start handler for why)
            with _job_lock:
                _job.update(running=False)
            _prog_finish(error=f"{type(e).__name__}: {e}")
            return self._send_json(
                {"error": f"failed to start extract: {e}"}, 500)
        return self._send_json({"started": True})

    def _get_progress(self, path, query, cls):
        """GET /api/progress"""
        # unified live view for extract / export / collision / limits
        return self._send_json(_prog_snapshot())

    def _get_extract_cancel(self, path, query, cls):
        """GET /api/extract/cancel"""
        # cooperative: the extract thread checks _job["cancel"] at its
        # next progress() checkpoint and aborts (see _run_extract)
        running = _job["running"]
        if running:
            _job["cancel"] = True
        return self._send_json({"cancelling": running})

    def _get_open(self, path, query, cls):
        """GET /api/open"""
        target = (query.get("path") or [""])[0]
        try:
            pkg, rel = _resolve_package(target)
        except ValueError as e:
            return self._send_json({"error": str(e)}, 400)
        with package_lock(pkg):
            return self._open_package(pkg, rel, cls)

    def _get_info(self, path, query, cls):
        """GET /api/info: the page's load, so the robot it is about to show
        is first made the build of the saved files (a hand edit of
        joints.yaml or configurations.yaml since the last build)."""
        with holding_open_package(lambda: cls.pkg_dir) as pkg:
            warning = bring_up_to_date(pkg, cls.urdf_rel) \
                if cls.urdf_rel and _cad_mode(pkg) else None
            return self._send_json(self._info(warning))

    def _open_package(self, pkg, rel, cls):
        try:
            _build_missing_base_urdf(pkg, rel)
        except ValueError as e:
            return self._send_json({"error": str(e)}, 400)
        warning = bring_up_to_date(pkg, rel) if _cad_mode(pkg) else None
        cls.pkg_dir, cls.urdf_rel = pkg, rel
        cls.default_variant = None
        cls.robot_name = os.path.splitext(os.path.basename(rel))[0]
        # drop the previous package's overlay + its hidden live URDF, then
        # load the new one (plain URDF -> in-memory overlay; a CAD package
        # uses the joints.yaml + build() path, no overlay)
        _um_close()
        _reset_coll_preview_job()        # drop the previous package's preview
        if not _cad_mode(pkg):
            _um_load(pkg, rel)
        print(f"[sw2robot.web] open: {cls.robot_name} ({pkg})"
              f"{'' if _cad_mode(pkg) else ' [urdf-input mode]'}")
        _preconvert_meshes(pkg)
        return self._send_json(self._info(warning))

    def _get_pkg(self, path, query, cls):
        """GET /pkg/"""
        if not cls.pkg_dir:
            return self.send_error(404, "no package open")
        rel = path[len("/pkg/"):]
        is_urdf = urllib.parse.unquote(rel) == cls.urdf_rel
        # ?merged=1 -> serve the fixed-joint-lumped URDF (the viewer's
        # "merge fixed" toggle uses this; mesh refs are unchanged so the
        # same meshes still resolve)
        merged = query.get("merged") == ["1"]

        def _maybe_merge(txt, mass_only=None):
            if not merged:
                return txt
            import xml.etree.ElementTree as _ET

            from sw2robot.exporter.ros_export import (
                _read_mass_only,
                fold_fixed_links,
            )
            # fold the mass-only links too, so the "merge fixed" preview
            # matches what the export produces (build_ros_description folds
            # them via the same sidecar; a variant's export folds the
            # variant's own, which its preview carries).  In URDF mode
            # there is no sidecar -> empty set -> a no-op (build_urdf
            # already folded them above).
            if mass_only is None:
                mass_only = _read_mass_only(cls.pkg_dir)
            root = _ET.fromstring(txt)
            fold_fixed_links(root, force_merge=mass_only)
            return _ET.tostring(root, encoding="unicode")
        # a build variant's preview, rendered in memory
        with _VARIANT_PREVIEW_CACHE_LOCK:
            preview_urdf = _VARIANT_PREVIEW_URDF.get(
                (cls.pkg_dir, urllib.parse.unquote(rel)))
        if preview_urdf is not None:
            text, preview_mass_only = preview_urdf
            return self._send_bytes(
                _maybe_merge(text, preview_mass_only).encode("utf-8"),
                "application/xml")
        # URDF-input mode: the URDF URL is the overlay-applied URDF,
        # computed on the fly so the on-disk file stays the pristine base
        # (decode first -- urdf_rel is decoded, but the URL may carry %20)
        if (is_urdf and _um["state"] is not None
                and not _cad_mode(cls.pkg_dir)):
            from . import core
            # keep mass-only links in the editor view (geometry stripped,
            # link + fixed joint preserved) so their joint row stays and
            # the user can toggle the flag back off; the merged view DOES
            # fold them, matching what the export produces
            served = _rewrite_package_urls(
                core.build_urdf(_um["state"], sanitize=False,
                                fold_mass_only=merged, cad_axis_markers=True),
                cls.urdf_rel, cls.pkg_dir)
            return self._send_bytes(_maybe_merge(served).encode("utf-8"),
                                    "application/xml")
        full = self._resolve(cls.pkg_dir, rel)
        if full is None or not os.path.isfile(full):
            return self.send_error(404)
        if is_urdf:
            from sw2robot.exporter.urdf_writer import with_cad_axis_markers

            with open(full, encoding="utf-8") as f:
                text = with_cad_axis_markers(f.read(), full)
            return self._send_bytes(
                _maybe_merge(text).encode("utf-8"), "application/xml")
        if full.lower().endswith(".3dxml") \
                and query.get("glb") == ["1"]:
            return self._send_file(_convert_3dxml_to_glb(full))
        return self._send_file(full)

    def _refuse_other_package(self):
        """Refuse (409, nothing done) a request from a page that shows
        another package than the open one; True when it was refused.  The
        one check of every request that changes or exports the package."""
        cls = type(self)
        msg = shown_package_refusal(self.headers.get(PACKAGE_HEADER),
                                    cls.pkg_dir, cls.urdf_rel)
        if msg is None:
            return False
        logger.error(f"[sw2robot.web] {self.path}: refused: {msg}")
        self._send_json({"error": msg, "package_changed": True,
                         "info": self._info()}, 409)
        return True

    def _post_configuration(self, parsed, read_json):
        """POST /api/configuration"""
        try:
            body = read_json()
        except ValueError as exc:
            return self._send_json({"error": f"Invalid JSON: {exc}"}, 400)
        try:
            return self._switch_configuration(body)
        except (ValueError, OSError) as exc:
            return self._send_json({"error": str(exc)}, 500)

    def _post_client_log(self, parsed):
        """POST /api/client_log"""
        body = json.loads(self.body_bytes() or b"{}")
        out = os.path.join(_DATA_DIR, "_client_report.json")
        with open_lf(out) as f:
            json.dump(body, f, ensure_ascii=False, indent=1)
        print(f"[sw2robot.web] CLIENT REPORT -> {out}")
        print(f"  controlsEnabled={body.get('controlsEnabled')} "
              f"dragging={body.get('dragManipulating')} "
              f"hover={body.get('dragHovered')} "
              f"cover={body.get('coverPresent')} "
              f"eaters={body.get('eventEaters')}")
        return self._send_json({"saved": out})

    def _post_clear_mesh_cache(self, parsed):
        """POST /api/clear_mesh_cache"""
        # wipe meshes/ so the next extract re-exports every mesh from
        # SolidWorks.  Normally unnecessary -- the cache invalidates
        # itself on a CAD edit (mtime) and on a configuration change
        # (meshes/cache_manifest.json) -- but it is the way to rule the
        # cache out when an export looks wrong.
        cls = type(self)
        if not cls.pkg_dir:
            return self._send_json({"error": "no package open"}, 400)
        if _job["running"]:
            return self._send_json(
                {"error": "an extraction is running"}, 409)
        src, cfg = _graph_origin(cls.pkg_dir)
        n, size = _clear_mesh_cache(cls.pkg_dir)
        print(f"[sw2robot.web] mesh cache invalidated: {n} mesh(es), "
              f"{size} B under {cls.pkg_dir} (files kept; the "
              f"re-extract rebuilds them)")
        return self._send_json({"ok": True, "removed": n,
                                "bytes": size,
                                "source_assembly": src,
                                "configuration": cfg})

    def _post_update_apply(self, parsed):
        """POST /api/update/apply"""
        # download the latest Release asset, swap the running binary and
        # relaunch (frozen build only).  Returns immediately; the UI
        # polls /api/update/status for progress.
        from . import update
        return self._send_json(update.start_update())


class _EditorServer(socketserver.ThreadingTCPServer):
    """The editor's HTTP server, with a listen backlog the page can fill.

    The editor page fetches about a hundred scripts at once.  socketserver's
    default backlog is 5; when it is full, Windows refuses the connection
    instead of leaving it to be retried, so on a busy machine (the accept
    thread short of CPU) a script such as i18n.js fails to load and the page
    comes up without it.
    """

    request_queue_size = 128
    allow_reuse_address = sys.platform != "win32"

    def server_bind(self):
        # Keep another Winsock listener from sharing the editor's address
        # and port, including overlapping wildcard and specific binds.
        if sys.platform == "win32":
            self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        super().server_bind()


def _listen(handler, host, port):
    try:
        return _EditorServer((host, port), handler), port
    except OSError as exc:
        # Changing ports cannot fix an address absent from this machine.
        if exc.errno == errno.EADDRNOTAVAIL or getattr(exc, "winerror", None) == 10049:
            raise ValueError(f"cannot bind host {host}: {exc}") from exc
        raise


def _bind_free_port(handler, port, tries=20, wait_first=0.0, *, host=DEFAULT_HOST):
    """Bind a ThreadingTCPServer on the first free port >= ``port``.

    A second editor instance (or a leftover one) would otherwise collide on the
    default port and the launch crashes with ``WinError 10048`` (address in
    use); walking forward to the next free port lets every instance just come
    up. Returns ``(httpd, bound_port)``.

    ``wait_first`` (seconds) makes a self-update relaunch RECLAIM the exact same
    port: the instance we are replacing is still mid-exit, so retry ``port`` for
    a moment before walking forward -- that way the browser tab that reloads
    after the update reconnects at the same URL instead of finding the new
    server on a drifted port."""
    last = None
    if wait_first > 0:
        deadline = time.time() + wait_first
        while time.time() < deadline:
            try:
                return _listen(handler, host, port)
            except OSError as e:
                last = e
                time.sleep(0.3)
    stop = min(port + tries, 65536)
    for p in range(port, stop):
        try:
            return _listen(handler, host, p)
        except OSError as e:
            last = e
    raise OSError(f"no free port in {port}..{stop - 1}: {last}")


class PortInUse(OSError):
    """An explicitly requested port was taken, so nothing was served."""


def _bind(handler, port, explicit, reclaim_port, wait_first=None, *, host=DEFAULT_HOST):
    """Bind the server socket.  Returns ``(httpd, bound_port)``.

    Drifting to the next free port is what lets a SECOND instance come up
    instead of dying on WinError 10048 -- but only when nobody named a port.
    If one was named, drifting hands the caller a server on an address it never
    asked for while whatever already owns the requested one keeps answering
    there; a script that then talks to the port it asked for reaches the wrong
    server and nothing says so.  So: named port, or PortInUse.

    A self-update relaunch names the port it is reclaiming and must still
    drift -- the instance it replaces is mid-exit, hence the wait."""
    if not 1 <= port <= 65535:
        raise ValueError(f"port must be between 1 and 65535, got {port}")
    if explicit and not reclaim_port:
        try:
            return _listen(handler, host, port)
        except OSError as e:
            raise PortInUse(
                f"port {port} is already in use ({e}); nothing was served. "
                f"Something else is answering there -- stop it, pick another "
                f"--port, or omit --port to take the next free one."
            ) from e
    if wait_first is None:
        wait_first = 8.0 if reclaim_port else 0.0
    return _bind_free_port(handler, port, wait_first=wait_first, host=host)


def _report_missing_vendor():
    """Print a loud error when the page's three.js / urdf-loader are absent.

    The API keeps working without them, so the server still starts; the page
    shows the same hint when its import fails.  There is no CDN fallback.

    Returns
    -------
    list of str
        The missing files, relative to ``web/vendor/`` (empty when complete).
    """
    missing = vendor_fetch.missing_files(
        os.path.join(WEB_DIR, "vendor.json"), os.path.join(WEB_DIR, "vendor"))
    if missing:
        print(f"[sw2robot.web] ERROR: {len(missing)} vendored web library "
              f"file(s) missing under {os.path.join(WEB_DIR, 'vendor')} "
              f"(first: {missing[0]}); the editor page cannot load three.js / "
              f"urdf-loader.  Fix: {vendor_fetch.FETCH_HINT}", file=sys.stderr)
    return missing


def serve(package_dir=None, root_dir=None, port=None, open_browser=True,
          reclaim_port=False, variant=None, *, host=DEFAULT_HOST):
    """Serve the editor.  ``port=None`` means "pick one": DEFAULT_PORT, walking
    forward if it is busy.  A number means THAT port, or PortInUse.

    ``variant`` opens ``package_dir`` with that build variant selected; a
    name the package's joint config does not define raises ValueError
    before anything is served."""
    global BOUND_PORT
    if host.lower() == "localhost":
        host = DEFAULT_HOST
    try:
        address = ipaddress.IPv4Address(host)
    except ipaddress.AddressValueError:
        raise ValueError(f"invalid host {host!r}: use an IPv4 address or localhost") from None
    if address.is_multicast or host == "255.255.255.255":
        raise ValueError(f"invalid host {host!r}: use a local IPv4 address or 0.0.0.0")
    _report_missing_vendor()
    if variant:
        if not package_dir:
            raise ValueError("--variant needs a package_dir to open")
        pkg, rel = _resolve_package(package_dir)
        _require_variant(pkg, rel, variant)
    if package_dir:
        # before anything else starts: a failed build is reported, not served
        pkg, rel = _resolve_package(package_dir)
        _build_missing_base_urdf(pkg, rel)
        if _cad_mode(pkg):
            # a hand edit since the last build; one that does not build is
            # said here and again by the page, which shows the last robot
            bring_up_to_date(pkg, rel)
    explicit_port = port is not None
    if not explicit_port:
        port = DEFAULT_PORT
    import atexit
    import signal
    # before any other thread starts: a request thread that is the first to
    # import a package can deadlock against another one (_PRELOAD_MODULES)
    _preload_modules()
    # reap any private SolidWorks instance a PREVIOUS run spawned and leaked
    # (hard-killed before atexit could run) -- by recorded PID, never the user's,
    # and never one that another still-running editor owns
    _reap_orphaned_sw()
    # and reap the <exe>.old image a previous self-update left behind (it could
    # not delete itself while it was the running process)
    from . import update
    update.reap_leftovers()
    atexit.register(_shutdown_sw)     # close the warm session on exit
    # also catch Ctrl+C / termination so the spawned instance is torn down
    # rather than orphaned (atexit does not run on a signal default-kill)
    for _sig in (getattr(signal, "SIGINT", None), getattr(signal, "SIGTERM", None)):
        if _sig is not None:
            try:
                signal.signal(_sig, lambda *_a: (_shutdown_sw(), os._exit(0)))
            except (ValueError, OSError):
                pass            # not in main thread / unsupported -- atexit covers it
    threading.Thread(target=_keepalive_loop, daemon=True).start()
    _Handler.root_dir = os.path.abspath(root_dir or _default_root())
    if package_dir:
        pkg, rel = _resolve_package(package_dir)
        _Handler.pkg_dir, _Handler.urdf_rel = pkg, rel
        _Handler.robot_name = os.path.splitext(os.path.basename(rel))[0]
        _Handler.default_variant = variant or None
        if not _cad_mode(pkg):           # plain URDF -> overlay editing mode
            _um_load(pkg, rel)
        print(f"[sw2robot.web] serving '{_Handler.robot_name}' from {pkg}"
              f"{'' if _cad_mode(pkg) else ' [urdf-input mode]'}")
    else:
        print(f"[sw2robot.web] no package yet -- pick one in the browser "
              f"(root: {_Handler.root_dir})")
    httpd, bound = _bind(_Handler, port, explicit_port, reclaim_port, host=host)
    if bound != port:
        print(f"[sw2robot.web] port {port} busy -> using {bound}")
    port = bound
    BOUND_PORT = bound
    httpd.daemon_threads = True
    if address.is_unspecified:
        print(f"[sw2robot.web] listening on {host}:{port} (all interfaces)")
    url = f"http://{DEFAULT_HOST if address.is_unspecified else host}:{port}"
    print(f"[sw2robot.web] open {url}")
    # the socket is already bound+listening here, so the page can load the
    # moment the default browser reaches it
    if open_browser:
        import webbrowser
        threading.Thread(target=webbrowser.open, args=(url,),
                         daemon=True).start()
    httpd.serve_forever()


def _sync_roots():
    """Cloud-sync root dirs (OneDrive/Dropbox/Google Drive) a self-updating exe
    must not live in.  Best-effort; empty off Windows."""
    if sys.platform != "win32":
        return []
    roots, home = [], os.path.expanduser("~")
    for var in ("OneDrive", "OneDriveConsumer", "OneDriveCommercial"):
        v = os.environ.get(var)
        if v:
            roots.append(v)
    try:
        for n in os.listdir(home):
            low = n.lower()
            if low.startswith("onedrive") or low in ("dropbox", "google drive",
                                                      "my drive"):
                roots.append(os.path.join(home, n))
    except OSError:
        pass
    out, seen = [], set()
    for r in roots:
        nr = os.path.normcase(os.path.normpath(r))
        if nr not in seen:
            seen.add(nr)
            out.append(nr)
    return out


def _under_any(path, roots):
    p = os.path.normcase(os.path.normpath(os.path.realpath(path)))
    for r in roots:
        try:
            if os.path.commonpath([p, r]) == r:
                return True
        except ValueError:
            pass                              # different drive -> not under it
    return False


def _install_dir():
    base = os.environ.get("LOCALAPPDATA") or os.path.join(
        os.path.expanduser("~"), "AppData", "Local")
    return os.path.join(base, "sw2robot", "bin")


def _make_start_menu_shortcut(target):
    """Best-effort Start-menu .lnk to the installed exe, so there's a fast launch
    path that doesn't go through the synced stub.  win32com is bundled on the
    Windows build (it's the SolidWorks COM glue); absent -> just skip."""
    try:
        import win32com.client
        programs = os.path.join(os.environ["APPDATA"], "Microsoft", "Windows",
                                "Start Menu", "Programs")
        os.makedirs(programs, exist_ok=True)
        sc = win32com.client.Dispatch("WScript.Shell").CreateShortcut(
            os.path.join(programs, "sw2robot-web.lnk"))
        sc.TargetPath = target
        sc.WorkingDirectory = os.path.dirname(target)
        sc.Description = "sw2robot web editor"
        sc.save()
    except Exception as e:
        print(f"[sw2robot.web] start-menu shortcut skipped: {e!r}")


def _relocate_to_install_dir():
    """If we're a frozen exe running from a cloud-synced folder, install a copy
    to %LOCALAPPDATA%\\sw2robot\\bin and relaunch it.  Returns True if it
    relaunched (caller must exit), False to keep running in place.  No-op in a
    source checkout, off Windows, when already the installed copy, or when run
    from a normal local folder (stays portable)."""
    if not getattr(sys, "frozen", False) or sys.platform != "win32":
        return False
    if "--no-relocate" in sys.argv:           # we ARE the relaunched install
        return False
    try:
        me = os.path.normcase(os.path.realpath(sys.executable))
        canonical = os.path.join(_install_dir(), "sw2robot-web.exe")
        if me == os.path.normcase(os.path.realpath(canonical)):
            return False                      # already running from the install
        if not _under_any(sys.executable, _sync_roots()):
            return False                      # local/portable run -> leave as-is
        from . import update  # reuse the detached launcher + ver parse
        bindir = os.path.dirname(canonical)
        os.makedirs(bindir, exist_ok=True)
        verfile = os.path.join(bindir, "installed-version.txt")
        old = canonical + ".old"
        try:
            if os.path.exists(old):
                os.remove(old)                # reap a prior upgrade's leftover
        except OSError:
            pass
        try:
            with open(verfile, encoding="utf-8") as f:
                installed = f.read().strip()
        except OSError:
            installed = ""
        from .. import __version__
        fresh = (not os.path.exists(canonical)
                 or update._parse_version(__version__)
                 > update._parse_version(installed))
        if fresh:
            import shutil
            tmp = canonical + ".new"
            shutil.copyfile(sys.executable, tmp)
            try:
                os.replace(tmp, canonical)
            except OSError:                   # an installed instance is running
                os.replace(canonical, old)    # rename it aside (allowed)
                os.replace(tmp, canonical)
            try:
                with open_lf(verfile) as f:
                    f.write(__version__)
            except OSError:
                pass
            _make_start_menu_shortcut(canonical)
            print(f"[sw2robot.web] installed v{__version__} -> {canonical}")
        # relaunch the install copy with the same args, flagged so it won't loop
        update._popen_detached([canonical, *sys.argv[1:], "--no-relocate"])
        print(f"[sw2robot.web] relaunching from {canonical} "
              f"(was running from a synced folder)")
        return True
    except Exception as e:
        print(f"[sw2robot.web] relocate skipped: {e!r}")
        return False


def main():
    configure_cli_logging()
    # self-dispatch: the auto-limit sweep re-invokes this exe as a subprocess
    # (a frozen .exe has no `python -m` to call) with a sentinel first arg.
    if len(sys.argv) > 1 and sys.argv[1] == "__autolimits__":
        from ._autolimits_cli import main as _autolimits_main
        del sys.argv[1]                       # _autolimits_cli reads argv[1:]
        return _autolimits_main()

    # before anything else, move out of a OneDrive/Dropbox-synced folder so the
    # self-update never rewrites a binary the sync client is watching
    if _relocate_to_install_dir():
        return 0

    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("package_dir", nargs="?", default=None)
    ap.add_argument("--root", default=None,
                    help="directory scanned for /api/list and where new "
                         "extractions are written (default: ./output in a "
                         "source checkout, %%TEMP%%\\sw2robot\\output for the "
                         "frozen .exe)")
    ap.add_argument("--host", default=DEFAULT_HOST,
                    help="IPv4 listen address (default: %(default)s). "
                         "Use 0.0.0.0 only on trusted networks: clients can read and write files.")
    ap.add_argument("--port", type=int, default=None,
                    help=f"port to serve on.  Omitted, the server takes "
                         f"{DEFAULT_PORT} or the next free port after it, so a "
                         f"second instance still comes up.  Given, THAT port is "
                         f"used or the server exits -- it never moves to one "
                         f"you did not ask for")
    ap.add_argument("--no-browser", action="store_true",
                    help="do not open the editor in the default browser on "
                         "startup")
    ap.add_argument("--reclaim-port", action="store_true",
                    help=argparse.SUPPRESS)   # internal: set by the self-update
                    # relaunch so the new instance waits for the exact port the
                    # exiting old instance is about to free (see _bind_free_port)
    ap.add_argument("--no-relocate", action="store_true",
                    help=argparse.SUPPRESS)   # internal: set on the relaunch from
                    # the %LOCALAPPDATA% install copy so it doesn't re-relocate
    ap.add_argument("--variant", default=None, metavar="NAME",
                    help="open package_dir with the build variant NAME of "
                         "its joint config selected (sub-assembly panels, "
                         "variant tree and export)")
    args = ap.parse_args()
    try:
        serve(args.package_dir, root_dir=args.root, port=args.port, host=args.host,
              open_browser=not args.no_browser, reclaim_port=args.reclaim_port,
              variant=args.variant)
    except (PortInUse, ValueError) as e:
        raise SystemExit(f"[sw2robot.web] {e}") from None


if __name__ == "__main__":
    main()
