import os
import re

from sw2robot.exporter import namecfg, sectioncfg

from .package_paths import graph_origin


def yaml_config(txt, graph=None):
    """The joint config mapping of ``txt``; ValueError when it is not one."""
    import yaml as _yaml

    from .jointcfg import loads

    try:
        cfg = loads(txt or "")
    except _yaml.YAMLError as e:
        raise ValueError(f"invalid joints.yaml: {e}") from e
    if not isinstance(cfg, dict):
        raise ValueError("invalid joints.yaml: document root must be a mapping")
    if graph is not None:
        from sw2robot.exporter.jointcfg import for_graph

        return for_graph(cfg, graph)
    return cfg


def effective_joint_config(txt, pkg_dir):
    from sw2robot.exporter.jointcfg import for_configuration

    config = yaml_config(txt)
    if pkg_dir and "configurations" in config:
        _, active = graph_origin(pkg_dir)
        return for_configuration(config, active)
    return config


def link_names_inverse(yml_txt, pkg_dir=None, *, joint_entries=False):
    try:
        cfg = effective_joint_config(yml_txt, pkg_dir)
    except ValueError:
        return {}
    explicit = namecfg.names_section(cfg, "link_names") or {}
    inv = {display: key for key, display in explicit.items() if display}
    base = sectioncfg.base_part(cfg)
    root_name = (namecfg.root_link_name(cfg) if namecfg.has_root_link_name(cfg) else "base_link")
    if base and root_name:
        inv[root_name] = base
    if not pkg_dir:
        return inv

    from sw2robot.exporter.model import legacy_link_aliases
    from sw2robot.exporter.state import GraphState

    try:
        graph = GraphState.load(os.path.join(pkg_dir, "graph.json"))
    except (OSError, ValueError):
        return inv
    aliases = {old: comp.link_name
               for old, comp in legacy_link_aliases(graph.components).items()}
    current = {name: c.link_name for c in graph.components
               for name in (c.name, c.link_name)}
    current.update(aliases)
    inv = {display: current.get(key, key) for display, key in inv.items()
           if key not in aliases or aliases[key] not in explicit
           or display == root_name}
    for old, key in aliases.items():
        inv.setdefault(old, key)

    if joint_entries:
        # Line-based joint edits need the spelling already used by the entry.
        stored = {}
        for entry in sectioncfg.joint_rows_as_written(cfg):
            between = entry.get("between") or []
            child = entry.get("child") or (between[1] if len(between) == 2 else None)
            if child in current:
                stored[current[child]] = child
        inv = {display: stored.get(key, key) for display, key in inv.items()}
        for key, child in stored.items():
            inv.setdefault(key, child)
    return inv


def yaml_key_re(key):
    """Regex for ``key`` as a mapping key spelled plain, single- or
    double-quoted, so an entry is found however it was written."""
    key = str(key)
    forms = (key, "'" + key.replace("'", "''") + "'",
             '"' + key.replace("\\", "\\\\").replace('"', '\\"') + '"')
    return "(?:" + "|".join(re.escape(f) for f in forms) + ")"


def top_level_block_span(txt, key):
    """``(start, end)`` of the top-level ``key:`` block in YAML text (the key
    line plus its indented / list continuation lines), or None.

    A column-0 comment (a commented-out entry) inside the block is part of
    it when the block goes on after it; comments before the next key are
    left to that key."""
    m = re.search(r"(?m)^" + yaml_key_re(key) + r":[^\n]*(?:\n|$)", txt)
    if not m:
        return None
    end = m.end()
    tail = []
    for line in txt[end:].splitlines(keepends=True):
        if (not line.strip() or line[0] in " \t#"
                or line.startswith("-")):
            tail.append(line)
            continue
        break
    while tail and (not tail[-1].strip() or tail[-1].startswith("#")):
        tail.pop()
    return m.start(), end + sum(len(x) for x in tail)


def set_top_level_block(txt, key, block):
    """Replace (or append, or with ``block`` None remove) the top-level
    ``key:`` block of YAML text."""
    span = top_level_block_span(txt, key)
    if span is None:
        if block is None:
            return txt
        sep = "" if not txt or txt.endswith("\n") else "\n"
        return txt + sep + block
    start, end = span
    rest = txt[end:]
    if block is None:
        return txt[:start] + rest.lstrip("\n")
    if rest and not block.endswith("\n"):
        block += "\n"
    return txt[:start] + block + rest


def collision_block_yaml(raw):
    """The top-level ``collision:`` block for the mapping ``raw`` (None when
    it is empty), number lists (xyz / rpy / size) in flow style."""
    import yaml as _yaml

    from sw2robot.exporter.collision import COLLISION_KEY

    if not raw:
        return None

    class _Dumper(_yaml.SafeDumper):
        pass

    def _list(dumper, data):
        flow = all(isinstance(v, (int, float)) and not isinstance(v, bool)
                   for v in data)
        return dumper.represent_sequence("tag:yaml.org,2002:seq", data,
                                         flow_style=flow)

    _Dumper.add_representer(list, _list)
    return _yaml.dump({COLLISION_KEY: raw}, Dumper=_Dumper, sort_keys=False,
                      default_flow_style=False, allow_unicode=True)
