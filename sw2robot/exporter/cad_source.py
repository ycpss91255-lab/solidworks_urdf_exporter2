"""Saved CAD fingerprints and checks that do not require SolidWorks."""

from __future__ import annotations

import hashlib
import json
import os
import sys
from datetime import UTC, datetime
from pathlib import Path, PureWindowsPath
from tempfile import NamedTemporaryFile

from yaml import YAMLError

MANIFEST_FILE = "sw2robot_cad_source.json"
_CAD_SUFFIXES = {".sldasm", ".sldprt"}
_last_operation = (None, None)


def _fingerprint(path):
    try:
        with path.open("rb") as stream:
            before = os.fstat(stream.fileno())
            digest = hashlib.file_digest(stream, "sha256").hexdigest()
            after = os.fstat(stream.fileno())
    except FileNotFoundError:
        return {"status": "missing"}
    except OSError:
        return {"status": "unreadable"}
    if (before.st_size, before.st_mtime_ns) != (after.st_size, after.st_mtime_ns):
        return {"status": "unreadable"}
    return {"sha256": digest, "size": after.st_size, "mtime_ns": after.st_mtime_ns}


def _relative(path, root):
    try:
        return Path(os.path.relpath(path, root)).as_posix()
    except ValueError:  # different Windows drives
        return str(path)


def _cad_names(directory):
    return sorted(file.name for file in directory.iterdir()
                  if file.suffix.lower() in _CAD_SUFFIXES
                  and not file.name.startswith("~$") and file.is_file())


def make_manifest(work_dir, assembly, configuration, references, cad_version,
                  extractor_version, *, snapshots=None):
    """Fingerprint the loaded files, optionally from the copies CAD opened."""
    work_dir = Path(work_dir).resolve()
    assembly = Path(assembly).resolve()
    root = assembly.parent
    snapshots = snapshots or {}
    configurations = {}
    for source, config in [(assembly, configuration), *references]:
        configurations.setdefault(Path(source).resolve(), set()).add(config)
    files = []
    directories = {}
    external_directories = {}
    for source, configs in configurations.items():
        external = not source.is_relative_to(root)
        entry = {
            "path": source.name if external else source.relative_to(root).as_posix(),
            "configurations": sorted(configs, key=lambda value: value or ""),
            **_fingerprint(Path(snapshots.get(source, source))),
        }
        if external:
            entry["external"] = True
            entry["location"] = _relative(source, work_dir)
        if source == assembly:
            entry["root_document"] = True
        files.append(entry)
        if not external:
            relative_dir = source.parent.relative_to(root).as_posix()
            if relative_dir not in directories:
                try:
                    directories[relative_dir] = _cad_names(source.parent)
                except OSError:
                    pass
        elif source.suffix.lower() == ".sldasm":
            location = _relative(source.parent, work_dir)
            if location not in external_directories:
                try:
                    external_directories[location] = _cad_names(source.parent)
                except OSError:
                    pass
    files.sort(key=lambda item: (item["path"], item.get("location", "")))
    manifest = {
        "version": 1,
        "header": {
            "cad_version": cad_version,
            "extractor_version": extractor_version,
            "extracted_at": datetime.now(UTC).isoformat(),
        },
        "source_root": _relative(root, work_dir),
        "files": files,
        "directories": directories,
    }
    if external_directories:
        manifest["external_directories"] = external_directories
    return manifest


def public_manifest(manifest):
    # The local root, external locators and directory inventories are private.
    header = manifest["header"]
    for item in manifest["files"]:
        _relative_parts(item["path"])
    return {
        "version": manifest["version"],
        "header": {key: header[key] for key in ("cad_version", "extractor_version")},
        "files": [
            {key: item[key] for key in (
                "path", "configurations", "sha256", "external", "root_document"
            ) if key in item} for item in manifest["files"]
        ],
    }


def manifest_bytes(manifest):
    return (json.dumps(manifest, ensure_ascii=False, indent=2, sort_keys=True) + "\n").encode()


def save_manifest(work_dir, manifest):
    target = Path(work_dir, MANIFEST_FILE)
    with NamedTemporaryFile(dir=target.parent, delete=False) as stream:
        temp = Path(stream.name)
        try:
            stream.write(manifest_bytes(manifest))
            stream.close()
            temp.replace(target)
        finally:
            temp.unlink(missing_ok=True)


def load_manifest(path):
    with Path(path).open(encoding="utf-8") as stream:
        manifest = json.load(stream)
    if (not isinstance(manifest, dict) or manifest.get("version") != 1
            or not isinstance(manifest.get("files"), list) or not manifest["files"]):
        raise ValueError("unsupported CAD source manifest")
    return manifest


def _relative_parts(relative):
    windows = PureWindowsPath(relative)
    if windows.drive or windows.root or ".." in windows.parts:
        raise ValueError("invalid CAD source path")
    return windows.parts


def _inside(root, relative):
    path = root.joinpath(*_relative_parts(relative)).resolve()
    if not path.is_relative_to(root):
        raise ValueError("invalid CAD source path")
    return path


def check_manifest(manifest, work_dir, *, source_root=None, _changed_paths=None):
    work_dir = Path(work_dir).resolve()
    changes = []
    fingerprints = {}

    def record(path, change):
        if change not in changes:
            changes.append(change)
        if _changed_paths is not None and path is not None:
            _changed_paths.setdefault(path.resolve(), []).append(change)

    if source_root is None and "source_root" not in manifest:
        return {"status": "source_unavailable", "changes": []}
    root = (Path(source_root) if source_root is not None
            else work_dir / manifest["source_root"]).resolve()
    for entry in manifest["files"]:
        relative = entry["path"]
        if entry.get("external"):
            location = entry.get("location")
            path = work_dir / location if location is not None else None
        else:
            path = _inside(root, relative)
        if path not in fingerprints:
            fingerprints[path] = (_fingerprint(path) if path is not None
                                  else {"status": "source_unavailable"})
        current = fingerprints[path]
        status = current.get("status")
        if status is None and current["sha256"] != entry.get("sha256"):
            status = "changed" if entry.get("sha256") else "unverified"
        if status:
            change = {"path": relative, "status": status,
                      "configurations": entry["configurations"]}
            record(path, change)
    for relative, baseline in manifest.get("directories", {}).items():
        try:
            directory = _inside(root, relative)
            names = _cad_names(directory)
        except OSError:
            continue
        for name in sorted(set(names) - set(baseline)):
            record(directory / name, {"path": (Path(relative) / name).as_posix(),
                                      "status": "new", "configurations": []})
    statuses = {item["status"] for item in changes}
    status = ("changed" if statuses & {"changed", "missing", "new"} else
              "source_unavailable" if statuses else "unchanged")
    return {"status": status, "changes": changes}


def _check_file(path, work_dir, source_root=None, changed_paths=None, *,
                fallback_directories=None):
    try:
        paths = {} if changed_paths is not None else None
        manifest = load_manifest(path)
        if fallback_directories and source_root is not None and "directories" not in manifest:
            source_root = Path(source_root).resolve()
            directories = {}
            for entry in manifest["files"]:
                if not entry.get("external"):
                    source = _inside(source_root, entry["path"])
                    directory = source.parent
                    if directory in fallback_directories:
                        relative = directory.relative_to(source_root).as_posix()
                        baseline = directories.setdefault(relative, set())
                        baseline.add(source.name)
            for relative, baseline in directories.items():
                baseline.update(fallback_directories[_inside(source_root, relative)])
            manifest["directories"] = directories
        report = check_manifest(manifest, work_dir, source_root=source_root,
                                _changed_paths=paths)
        if changed_paths is not None:
            changed_paths.update(paths)
        return report
    except FileNotFoundError:
        return {"status": "no_manifest", "changes": []}
    except (OSError, TypeError, KeyError, ValueError, RuntimeError):
        return {"status": "invalid_manifest", "changes": []}


def check_package(pkg_dir, robot_name=None, *, source_root=None, config=None):
    """Check the working or installed package and its explicitly mounted children."""
    from .package_mounts import read_package_config
    from .package_revision import (
        PACKAGE_NAME,
        _ament_shares,
        _installed_urdf_dir,
        _local_package_urdf_dir,
        child_metadata_path,
        child_work_dir,
    )

    pkg_dir = Path(pkg_dir)
    working = pkg_dir / MANIFEST_FILE
    path = working if working.is_file() else pkg_dir / "urdf" / MANIFEST_FILE
    if not path.is_file():
        path = pkg_dir / MANIFEST_FILE
    if source_root is None and path != working and path.is_file():
        # A portable description can be installed beside its CAD source tree.
        try:
            root_entry = next(item for item in load_manifest(path)["files"]
                              if item.get("root_document"))
            if _inside(pkg_dir.resolve(), root_entry["path"]).is_file():
                source_root = pkg_dir
        except (OSError, ValueError, KeyError, TypeError, StopIteration):
            pass
    parent_changes = {}
    report = _check_file(path, pkg_dir, source_root, parent_changes)
    graph_path = pkg_dir / "graph.json"
    if config is None:
        try:
            if robot_name is None and graph_path.is_file():
                with graph_path.open(encoding="utf-8") as stream:
                    robot_name = json.load(stream).get("robot_name")
            config = read_package_config(pkg_dir, robot_name or pkg_dir.name)
        except (OSError, ValueError, YAMLError):
            config = {}
    mounts = config.get("packages") if isinstance(config, dict) else None
    report["mounts"] = {}
    if not isinstance(mounts, dict) or not mounts:
        return report
    # The parent graph identifies the exact source directory for each occurrence.
    from .package_mounts import package_instances
    from .state import GraphState

    try:
        instances = package_instances(GraphState.load(graph_path)) if graph_path.is_file() else {}
    except (OSError, ValueError):
        instances = {}
    parent_root = Path(source_root).resolve() if source_root is not None else None
    source_files = []
    parent_directories = {}
    if working.is_file():
        try:
            manifest = load_manifest(working)
            parent_root = parent_root or (pkg_dir / manifest["source_root"]).resolve()
            source_files = [
                (pkg_dir / item["location"]).resolve() if item.get("external")
                else _inside(parent_root, item["path"])
                for item in manifest["files"]
            ]
            parent_directories = {
                _inside(parent_root, relative): names
                for relative, names in manifest.get("directories", {}).items()
            }
            external = manifest.get("external_directories")
            if isinstance(external, dict):
                parent_directories.update({
                    (pkg_dir / location).resolve(): names
                    for location, names in external.items()
                })
        except (OSError, ValueError, KeyError, TypeError):
            pass
    mounted_changes = {}
    for instance, spec in mounts.items():
        package = spec.get("package") if isinstance(spec, dict) else spec
        if not isinstance(package, str) or not PACKAGE_NAME.fullmatch(package):
            continue
        try:
            work_dir = child_work_dir(pkg_dir, spec)
        except ValueError:
            work_dir = None
        urdf_dir = _installed_urdf_dir(package)
        searched = []
        if urdf_dir is None and not (work_dir and (work_dir / MANIFEST_FILE).is_file()):
            urdf_dir, searched = _local_package_urdf_dir(package, pkg_dir)
        manifest_path = child_metadata_path(work_dir, urdf_dir, MANIFEST_FILE)
        if manifest_path is None:
            if work_dir is not None:
                searched.insert(0, str((work_dir / MANIFEST_FILE).resolve()))
            searched.extend(str(share / "ament_index/resource_index/packages" / package)
                            for share in _ament_shares())
            result = {"status": "package_unavailable", "changes": [], "searched": searched}
        else:
            child_changes = {}
            source = instances.get(instance)
            child_root = parent_root
            if source:
                original = Path(source)
                matching = [path for path in source_files
                            if path.name.casefold() == PureWindowsPath(source).name.casefold()]
                if original in matching or (original.is_absolute() and original.is_file()
                                            and source_root is None):
                    child_root = original.parent
                elif len(matching) == 1:
                    child_root = matching[0].parent
                else:
                    child_root = None
            if manifest_path.parent == urdf_dir:
                result = _check_file(manifest_path, urdf_dir, child_root, child_changes,
                                     fallback_directories=parent_directories)
            elif source_root is not None and child_root is None:
                result = {"status": "source_unavailable", "changes": []}
            else:
                result = _check_file(manifest_path, work_dir,
                                     child_root if source_root is not None else None, child_changes)
            # Parent and child reports express paths relative to different CAD roots.
            for path, changes in child_changes.items():
                parent_paths = sorted({change["path"] for change in parent_changes.get(path, [])})
                for change in changes:
                    if parent_paths:
                        change["parent_paths"] = parent_paths
                    sources = mounted_changes.setdefault((package, change["path"]), {})
                    sources.setdefault(path, []).append(change)
        report["mounts"][instance] = {"package": package, **result}
    # Separate distinct sources that happen to share a package-relative path.
    for sources in mounted_changes.values():
        if len(sources) > 1:
            for index, changes in enumerate(sources.values()):
                for change in changes:
                    change["source_index"] = index
    return report


def format_report(report):
    def file_line(item):
        configs = ", ".join(config for config in item["configurations"] if config)
        suffix = f" ({configs})" if configs else ""
        return f"{item['status']}: {item['path']}{suffix}"

    lines = [f"CAD source: {report['status']}"]
    lines.extend(f"  {file_line(item)}" for item in report["changes"])
    for instance, mounted in report["mounts"].items():
        lines.append(f"  {instance} ({mounted['package']}): {mounted['status']}")
        if "searched" in mounted:
            lines.append("    Searched workspace, configured work_dir and AMENT_PREFIX_PATH: "
                         + ", ".join(mounted["searched"]))
            lines.append("    Export the child beside the parent, set work_dir to its CAD "
                         "working folder, or source its ROS workspace.")
        lines.extend(f"    {file_line(item)}" for item in mounted["changes"])
    return "\n".join(lines)


def print_report(text):
    encoding = sys.stdout.encoding or "utf-8"
    print(text.encode(encoding, errors="backslashreplace").decode(encoding))


def last_operation_report(pkg_dir):
    path, report = _last_operation
    return report if path == Path(pkg_dir).resolve() else None


def operation_report(pkg_dir, robot_name, config=None):
    global _last_operation
    report = check_package(pkg_dir, robot_name, config=config)
    _last_operation = (Path(pkg_dir).resolve(), report)
    return report


def warn_before_build(pkg_dir, robot_name, config=None):
    report = operation_report(pkg_dir, robot_name, config)
    results = [report, *report["mounts"].values()]
    if any(result["status"] not in {"unchanged", "no_manifest"} for result in results):
        print_report(format_report(report))
