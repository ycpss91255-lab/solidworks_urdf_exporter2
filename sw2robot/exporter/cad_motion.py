"""Per-occurrence CAD motion settings stored in the joint config."""

import json
from collections import defaultdict

from .instance_tree import subgraph_key_of

KINDS = ("solving", "lock_rotation")
TOP_LEVEL = ""


def validate_value(kind, value):
    if kind == "solving" and value in ("rigid", "flexible"):
        return
    if kind == "lock_rotation" and isinstance(value, bool):
        return
    raise ValueError(f"invalid {kind} value: {value!r}")


def read_overrides(config):
    result = {}
    for kind in KINDS:
        block = config.get(kind, {})
        if not isinstance(block, dict):
            raise ValueError(f"{kind} must be a mapping")
        for key, value in block.items():
            if not isinstance(key, str) or (not key and kind != "solving"):
                raise ValueError(f"invalid {kind} key: {key!r}")
            validate_value(kind, value)
        result[kind] = block
    return result


def concentric_mates(edge, instance):
    """Yield a key and duplicate record indices for each concentric mate."""
    groups = {}
    for index, mate in enumerate(edge.mates or ()):
        if mate.type != "CONCENTRIC":
            continue
        # The extractor visits the same mate from both participating parts.
        # Use the classifier's geometry identity to group those records.
        signature = (bool(mate.lock_rotation), tuple(sorted(
            tuple(round(v, 9) for v in (*p, *d))
            for p, d in zip(mate.points, mate.dirs)
        )))
        groups.setdefault(signature, []).append(index)
    for ordinal, indices in enumerate(groups.values(), 1):
        key = json.dumps([instance, *sorted((edge.a, edge.b)), ordinal],
                         ensure_ascii=False, separators=(",", ":"))
        yield key, ordinal, indices


def locks_by_instance(overrides):
    result = defaultdict(dict)
    for key, value in overrides.items():
        try:
            identity = json.loads(key)
        except ValueError:
            continue
        if isinstance(identity, list) and len(identity) == 4 and isinstance(identity[0], str):
            result[identity[0]][key] = value
    return result


def apply_locks(level, instance, overrides):
    if not overrides:
        return level
    edges = []
    for edge in level.edges:
        mates = None
        for key, _, indices in concentric_mates(edge, instance):
            if key in overrides:
                if mates is None:
                    mates = list(edge.mates)
                for i in indices:
                    mates[i] = mates[i].model_copy()
                    mates[i]._rotation_override = overrides[key]
        edges.append(edge if mates is None else edge.model_copy(update={"mates": mates}))
    return level.model_copy(update={"edges": edges})


def inventory(graph, overrides, config=None):
    """List settings and overrides with no target in the extracted configuration."""
    from .jointcfg import HONOR_LOCK_ROTATION, HONOR_SOLVE_AS_RIGID, honors

    enabled = {"solving": honors(config, HONOR_SOLVE_AS_RIGID),
               "lock_rotation": honors(config, HONOR_LOCK_ROTATION)}
    result = {kind: [] for kind in KINDS}
    solving = overrides["solving"]
    result["top_level"] = {
        "key": TOP_LEVEL, "cad": "flexible",
        "effective": solving.get(TOP_LEVEL, "flexible"),
        "source": "override" if TOP_LEVEL in solving else "cad",
    }

    def add(kind, key, cad, **fields):
        block = overrides[kind]
        default = "flexible" if kind == "solving" else False
        effective = cad if enabled[kind] and cad is not None else default
        result[kind].append({
            "key": key, "cad": cad, "effective": block.get(key, effective),
            "honor_cad": enabled[kind],
            "source": "override" if key in block else "cad", **fields,
        })

    def walk(level, instance, ancestors):
        for edge in level.edges:
            for key, ordinal, indices in concentric_mates(edge, instance):
                add("lock_rotation", key, edge.mates[indices[0]].lock_rotation,
                    instance=instance, a=edge.a, b=edge.b, ordinal=ordinal)
        for component in level.components:
            if not component.is_subassembly:
                continue
            path = f"{instance}/{component.name}" if instance else component.name
            cad = graph.deep_solving.get(path, component.solving) if instance else component.solving
            add("solving", path, cad)
            part = subgraph_key_of(graph.subassemblies, component)
            if part in graph.subassemblies and part not in ancestors:
                walk(graph.subassemblies[part], path, ancestors | {part})

    walk(graph, "", set())
    known = {kind: {row["key"] for row in result[kind]} for kind in KINDS}
    known["solving"].add(TOP_LEVEL)
    result["stale_overrides"] = {
        kind: {key: value for key, value in overrides[kind].items() if key not in known[kind]}
        for kind in KINDS
    }
    return result


def warn_stale_overrides(graph, config):
    overrides = read_overrides(config)
    if not any(overrides.values()):
        return
    for kind, entries in inventory(graph, overrides)["stale_overrides"].items():
        for key in sorted(entries):
            print(f"      WARN: stale CAD motion override {kind} {key!r} has no target "
                  "in the current CAD configuration. Review the entry in joints.yaml.")
