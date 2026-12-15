"""Offline assembly selection. CAD identifiers are data, never path components."""
import json
import shutil
import tempfile
import time
from contextlib import contextmanager
from pathlib import Path

import yaml

from .ros_export import _atomic_write

INDEX = "configurations.yaml"
STORE = ".sw2robot-configurations"


def validate(names):
    seen = set()
    for name in names:
        if not isinstance(name, str) or not name.strip() or name.casefold() in seen:
            raise ValueError(f"empty or duplicate SolidWorks configuration: {name!r}")
        seen.add(name.casefold())


def read(pkg):
    path = Path(pkg, INDEX)
    if not path.is_file():
        return {}
    try:
        index = yaml.safe_load(path.read_text(encoding="utf-8"))
    except yaml.YAMLError as exc:
        raise ValueError(f"invalid {INDEX}: {exc}") from exc
    paths = index.get("snapshots") if isinstance(index, dict) else None
    if not isinstance(paths, dict) or not paths:
        raise ValueError(f"missing snapshots in {INDEX}")
    validate(paths)
    if not isinstance(index.get("active"), str) or index["active"] not in paths:
        raise ValueError(f"unknown active configuration in {INDEX}")
    if sorted(str(p) for p in paths.values()) != sorted(f"{STORE}/{i}" for i in range(len(paths))):
        raise ValueError(f"invalid snapshot paths in {INDEX}")
    return index


def write(pkg, index):
    _atomic_write(Path(pkg, INDEX), yaml.safe_dump(
        index, allow_unicode=True, sort_keys=False).encode("utf-8"))


@contextmanager
def publication(pkg, source):
    """Restore overwritten products if any step of publication fails."""
    with tempfile.TemporaryDirectory(dir=pkg) as tmp:
        backup = Path(tmp)
        touched = []
        for path in source.rglob("*"):
            if path.is_file():
                rel = path.relative_to(source)
                dest = pkg / rel
                if dest.is_file():
                    (backup / rel).parent.mkdir(parents=True, exist_ok=True)
                    shutil.copy2(dest, backup / rel)
                touched.append(rel)
        committed = False
        try:
            yield
            committed = True
        finally:
            if not committed:
                for rel in touched:
                    if (backup / rel).is_file():
                        shutil.copy2(backup / rel, pkg / rel)
                    else:
                        (pkg / rel).unlink(missing_ok=True)


def activate(pkg, index):
    """Materialize the selected input for all existing graph and mesh readers."""
    pkg = Path(pkg)
    name = index["active"]
    source = pkg / index["snapshots"][name]
    try:
        graph = json.loads((source / "graph.json").read_bytes())
    except (ValueError, OSError) as exc:
        raise ValueError(f"Cannot read graph.json for {name!r}: {exc}") from exc
    if (not isinstance(graph, dict) or graph.get("configuration") != name
            or not (source / "meshes").is_dir()):
        raise ValueError(f"incomplete or mismatched snapshot for {name!r} (graph.json or meshes)")
    if not isinstance(graph.get("robot_name"), str) or not graph["robot_name"]:
        raise ValueError(f"invalid robot_name in graph.json for {name!r}")
    components = graph.get("components", [])
    if not isinstance(components, list) or not all(isinstance(c, dict) for c in components):
        raise ValueError(f"invalid components in graph.json for {name!r}")
    for component in components:
        mesh = component.get("mesh_file")
        if mesh is not None and not isinstance(mesh, str):
            raise ValueError(f"invalid mesh_file in graph.json for {name!r}")
        if mesh and not (source / mesh).is_file():
            raise ValueError(f"missing mesh {mesh!r} for configuration {name!r}")
    # Only publish extraction products. Never copy settings or generated URDFs.
    for path in source.iterdir():
        if path.name == "meshes":
            for mesh in path.rglob("*.3dxml"):
                (pkg / mesh.relative_to(source)).with_suffix(".3dxml.glb").unlink(missing_ok=True)
            shutil.copytree(path, pkg / "meshes", dirs_exist_ok=True)
        elif path.name in ("part_frames_cache.json", "sw2robot_cad_source.json") or (
                path.name == graph["robot_name"] + "_assembly.3dxml"):
            _atomic_write(pkg / path.name, path.read_bytes())
    _atomic_write(pkg / "graph.json", (source / "graph.json").read_bytes())


def capture(pkg, names, selected, extract_one, say):
    """Stage all configurations before replacing any working snapshot."""
    pkg = Path(pkg)
    validate(names)
    if selected is not None and selected not in names:
        raise ValueError(f"unknown SolidWorks configuration {selected!r}")
    paths = {name: f"{STORE}/{i}" for i, name in enumerate(names)}
    with tempfile.TemporaryDirectory(dir=pkg) as tmp:
        stage = Path(tmp)
        remaining = list(names)
        active = None
        while remaining:
            requested = remaining[0] if active is not None else selected
            start = time.monotonic()
            work = stage / "capture"
            (work / "meshes").mkdir(parents=True)
            cache = pkg / "part_frames_cache.json"
            if cache.is_file():
                shutil.copy2(cache, work / cache.name)
            extract_one(work, requested)
            graph = json.loads((work / "graph.json").read_bytes())
            actual = graph["configuration"]
            if set(graph.get("configurations", [])) != set(names):
                raise ValueError("SolidWorks configuration list changed during extraction")
            if actual not in remaining or (requested is not None and requested != actual):
                raise ValueError(f"requested {requested!r}, extracted {actual!r}")
            remaining.remove(actual)
            active = active or actual
            target = stage / paths[actual]
            target.parent.mkdir(exist_ok=True)
            work.rename(target)
            say(f"configuration {actual!r} extracted in {time.monotonic() - start:.3f} s")
        index = {"active": active, "snapshots": paths}
        store = pkg / STORE
        old = stage / "old"
        with publication(pkg, stage / paths[active]):
            if store.exists():
                store.rename(old)
            committed = False
            try:
                (stage / STORE).rename(store)
                activate(pkg, index)
                write(pkg, index)
                committed = True
            finally:
                if not committed:
                    if store.exists():
                        store.rename(stage / "failed")
                    if old.exists():
                        old.rename(store)
