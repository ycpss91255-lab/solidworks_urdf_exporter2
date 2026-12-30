"""Read joints.yaml as a document that keeps its comments."""
import json
import os
import re
from pathlib import Path

from sw2robot.exporter import sectioncfg
from sw2robot.exporter.jointcfg_text import (
    effective_joint_config as _effective_joint_config,
)
from sw2robot.exporter.jointcfg_text import set_top_level_block as _set_top_level_block
from sw2robot.exporter.jointcfg_text import (
    top_level_block_span as _top_level_block_span,
)
from sw2robot.exporter.jointcfg_text import yaml_config as _yaml_config
from sw2robot.exporter.jointcfg_text import yaml_key_re as _yaml_key_re
from sw2robot.exporter.package_paths import graph_origin as _graph_origin


def _cad_inertial_aliases(graph):
    from sw2robot.exporter.model import legacy_link_aliases

    aliases = {c.name: c.link_name for c in graph.components}
    aliases.update({c.link_name: c.link_name for c in graph.components})
    aliases.update({name: c.link_name for name, c in legacy_link_aliases(graph.components).items()})
    return aliases


# --- joints.yaml edits ---------------------------------------------------------
# Every write goes through sw2robot.exporter.jointsdoc.JointsDoc: an edit
# splices the text inside the spans the YAML parser reports, so comments,
# alignment and every line the edit does not touch stay as they were.  The
# helpers below hold the editor's own rules on top of it; a handler parses
# the file once, applies its edits and hands ``doc.text`` to commit.edit_package.

def _parse_doc(txt):
    """The joints.yaml text ``txt`` as a
    :class:`sw2robot.exporter.jointsdoc.JointsDoc`.

    Raises
    ------
    sw2robot.exporter.jointcfg.ConfigError
        The text is not a joint config the editor can edit (not YAML, a
        repeated key, a root that is not a block mapping).
    """
    from sw2robot.exporter.jointsdoc import JointsDoc

    return JointsDoc.parse(txt)


def _read_cfg(txt, pkg_dir=None):
    """The joint config of ``txt`` for a read-only panel, ``{}`` when it
    does not load (as the other ``_read_*`` helpers here do: a panel shows
    nothing for a file the editor cannot read, and an edit of that file is
    refused with the reason)."""
    try:
        return _effective_joint_config(txt, pkg_dir)
    except ValueError:
        return {}


def _replace_cad_inertial_block(txt, config, overrides):
    import yaml

    block = yaml.safe_dump({"inertial": overrides}, sort_keys=False,
                           allow_unicode=True) if overrides else None
    new_txt = _set_top_level_block(txt, "inertial", block)
    expected = {key: value for key, value in config.items() if key != "inertial"}
    if overrides:
        expected["inertial"] = overrides
    if _yaml_config(new_txt) != expected:
        raise ValueError("could not update the inertial block in joints.yaml")
    return new_txt


def _release_cad_inertial_mass(txt, pkg_dir, link):
    """Selecting a different mass source releases the explicit inertial mass."""
    config = _yaml_config(txt)
    overrides = sectioncfg.link_map(config, "inertial")
    if not overrides:
        return txt

    from sw2robot.exporter.state import GraphState

    graph = GraphState.load(os.path.join(pkg_dir, "graph.json"))
    aliases = _cad_inertial_aliases(graph)
    link = aliases.get(link, link)
    for key in list(overrides):
        if aliases.get(key, key) == link:
            overrides[key].pop("mass", None)
            if not overrides[key]:
                del overrides[key]
    return _replace_cad_inertial_block(txt, config, overrides)


def _set_number_override(doc, mapkey, key, value):
    """Set or remove ``mapkey: {key: value}``, the shape ``densities:`` and
    ``masses:`` share.

    Parameters
    ----------
    doc : sw2robot.exporter.jointsdoc.JointsDoc
        The joints.yaml, edited in place.
    mapkey : str
        The top-level mapping; a new one goes at the top of the file, and
        one left empty is removed.
    key : str
        The component.
    value : float or None
        The number; None (or 0) removes the entry.  Written with ``.10g``:
        the ``:g`` default of 6 significant figures silently rounded
        precise target masses.
    """
    from sw2robot.exporter.jointsdoc import format_number

    if value:
        doc.set_map_entry(mapkey, key, format_number(value, ".10g"),
                          at="start")
    else:
        doc.remove_map_entry(mapkey, key)


def _package_joint_settings(path, pkg_dir):
    return _effective_joint_config(Path(path).read_text(encoding="utf-8"), pkg_dir)


def _effective_joint_text(txt, pkg_dir):
    """Text for older read-only panels that still use the template's layout."""
    import yaml

    from sw2robot.exporter.jointcfg import configuration_layers, merge_settings

    if _top_level_block_span(txt, "configurations") is None:
        return txt
    shared, sections = configuration_layers(_yaml_config(txt))
    _, active = _graph_origin(pkg_dir)
    if active not in sections:
        return _split_configuration_block(txt)[0]
    return yaml.safe_dump(merge_settings(shared, sections[active]),
                          sort_keys=False, allow_unicode=True)


def _edit_package_mount(body, instances, installed, packages):
    from sw2robot.exporter.package_revision import (
        _installed_urdf_dir,
        package_xacro_entry,
    )

    if not isinstance(body, dict):
        raise ValueError("body must be a JSON object")
    name, package = body.get("name"), body.get("package")
    if not isinstance(name, str) or (
        name not in instances and (package != "" or name not in packages)
    ):
        raise ValueError("name must be a CAD subassembly instance")
    if not isinstance(package, str):
        raise ValueError("package must be a string (empty to clear)")
    if set(body) - {"name", "package", "prefix"}:
        raise ValueError("expected name, package and optional prefix")
    mounts = dict(packages)
    if not package:
        if "prefix" in body:
            raise ValueError("prefix requires a package")
        mounts.pop(name, None)
        return mounts
    previous = mounts.get(name)
    previous_package = previous.get("package") if isinstance(previous, dict) else previous
    if package not in installed and package != previous_package:
        raise ValueError("choose an installed ROS 2 module package")
    spec = {"package": package}
    if package == previous_package and isinstance(previous, dict):
        spec.update({key: previous[key] for key in ("urdf_stem", "macro", "work_dir")
                     if key in previous})
    directory = _installed_urdf_dir(package)
    stem = spec.get("urdf_stem")
    if directory is not None and (stem is None or not (directory / f"{stem}.urdf.xacro").is_file()):
        entry = package_xacro_entry(directory, package)
        if entry is not None:
            file, macro = entry
            spec.pop("urdf_stem", None)
            spec.pop("macro", None)
            if macro is not None:
                stem, macro_name = file.name.removesuffix(".urdf.xacro"), macro.get("name", "")
                if ((stem, macro_name) != (package, package)
                        and re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.-]*", stem)
                        and re.fullmatch(r"[A-Za-z0-9_]+", macro_name)):
                    spec.update(urdf_stem=stem, macro=macro_name)
    if "prefix" in body:
        spec["prefix"] = body["prefix"]
    mounts[name] = spec if len(spec) > 1 else package
    return mounts


_ROOT_CAD_FRAME_KEYS = ("world_link", "world_link_name")


_RESET_OVERRIDE_SECTIONS = {
    "collision": ("collision",),
    "frame_links": ("coordinate_system_links",),
    "inertial": ("inertial", "masses", "densities"),
    "joints": ("joints", "mass_only"),
    "root_pose": ("root_xyz", "root_rpy", "root_z_offset"),
    "ros_destination": (),
}


def _update_root_cad_frame(graph, txt, body):
    import yaml

    from sw2robot.exporter.export import world_link_kwargs

    if not isinstance(body, dict) or not body or body.keys() - set(_ROOT_CAD_FRAME_KEYS):
        raise ValueError("expected world_link and/or world_link_name")
    cfg = _yaml_config(txt)
    cfg.update(body)
    ref = sectioncfg.world_link(cfg)
    name = cfg.get("world_link_name")
    if ref is not None and not isinstance(ref, (str, bool)):
        raise ValueError("world_link must be a coordinate system reference, boolean or null")
    if name is not None and (not isinstance(name, str) or not name.strip()):
        raise ValueError("world_link_name must be a nonempty string or null")
    if ref == "":
        raise ValueError("world_link must name a coordinate system")
    if not ref and body.get("world_link_name") is not None:
        raise ValueError("world_link_name requires a world link")
    world_link_kwargs(graph, cfg)

    # Keep comments and formatting in ordinary block-style configs.
    settings = {}
    for key in _ROOT_CAD_FRAME_KEYS:
        value = cfg.pop(key, None)
        if ref and value is not None:
            settings[key] = value
        txt = re.sub(r"(?m)^" + _yaml_key_re(key) + r"[ \t]*:.*\n?", "", txt)
    updated = yaml.safe_dump(settings, allow_unicode=True) + txt if settings else txt
    expected = cfg | settings
    try:
        if _yaml_config(updated) == expected:
            return updated
    except ValueError:
        pass
    # Flow mappings and multiline scalars can require reserializing the mapping.
    return yaml.safe_dump(expected, sort_keys=False, allow_unicode=True)


def _split_configuration_block(txt):
    """Give line-based shared editors a view without the named layers."""
    span = _top_level_block_span(txt, "configurations")
    if span is None:
        return txt, ""
    start, end = span
    return _set_top_level_block(txt, "configurations", None), txt[start:end].rstrip() + "\n"


def _yaml_layout(txt):
    import yaml

    class LayoutLoader(yaml.SafeLoader):
        def compose_node(self, parent, index):
            if self.check_event(yaml.AliasEvent):
                event = self.get_event()
                return yaml.ScalarNode("!alias", event.anchor,
                                       event.start_mark, event.end_mark)
            return super().compose_node(parent, index)

    # This reader only uses source locations. Aliases may refer to an anchor
    # outside the configurations block, where the full YAML parser resolves it.
    return yaml.compose(txt, Loader=LayoutLoader)


def _configuration_nodes(section):
    return _yaml_layout(section).value[0][1]


def _configuration_entry(section, name):
    """Locate one block entry, leaving peer comments and blank lines in place."""
    nodes = _configuration_nodes(section).value
    for index, (key, value) in enumerate(nodes):
        if key.value != name:
            continue
        start = key.start_mark.index - key.start_mark.column
        stop = len(section)
        if index + 1 < len(nodes):
            following = nodes[index + 1][0].start_mark
            stop = following.index - following.column
        tail = section[start:stop].splitlines(keepends=True)
        while len(tail) > 1 and (
            not tail[-1].strip() or (tail[-1].lstrip().startswith("#")
                                    and len(tail[-1]) - len(tail[-1].lstrip()) <= key.start_mark.column)
        ):
            stop -= len(tail.pop())
        return start, stop, key, value
    return None


def _configuration_yaml(section, name):
    """Return the editable YAML for a layer, including the layer's comments."""
    from textwrap import dedent

    if not section:
        return ""
    node = _configuration_nodes(section)
    if node.flow_style:
        for key, value in node.value:
            if key.value == name:
                return dedent(section[value.start_mark.index:value.end_mark.index]) + "\n"
        return ""
    entry = _configuration_entry(section, name)
    if entry is None:
        return ""
    _, stop, key, _ = entry
    tail = section[key.end_mark.index:stop].partition(":")[2]
    first, _, rest = tail.partition("\n")
    if first.strip() == "{}" and rest.strip():
        return dedent(rest)
    return (first.strip() + "\n" if first.strip() else "") + dedent(rest)


def _edit_configuration_yaml(section, name, content, *, rename=None, empty=False):
    from textwrap import indent

    if rename is not None:
        key = next(key for key, _ in _configuration_nodes(section).value if key.value == name)
        return (section[:key.start_mark.index] + json.dumps(rename, ensure_ascii=False)
                + section[key.end_mark.index:])

    if not section:
        section = "configurations: {}\n"
    node = _configuration_nodes(section)
    if node.flow_style:
        # A block layer can contain arbitrary YAML and comments. Convert the
        # flow wrapper by retaining each entry's complete value and comments.
        import yaml

        start, stop = node.start_mark.index, node.end_mark.index
        separators = {token.start_mark.index for token in yaml.scan(section)
                      if isinstance(token, yaml.tokens.FlowEntryToken)}
        trailing, _, rest = section[stop:].partition("\n")
        lines = [section[:start].rstrip() + trailing + "\n"]
        cursor = start + 1
        for index, (key, value) in enumerate(node.value):
            key_start = key.start_mark.index
            if index:
                comma = next(i for i in sorted(separators)
                             if cursor <= i < key_start)
                gap = section[cursor:comma] + section[comma + 1:key_start]
            else:
                gap = section[cursor:key_start]
            cursor = value.end_mark.index
            if gap.strip():
                lines.append(indent(gap.lstrip() + "\n", "  "))
            lines.append("  " + section[key_start:cursor] + "\n")
        tail = section[cursor:stop - 1].lstrip(" ,\t")
        if tail.strip():
            lines.append(indent(tail.lstrip() + "\n", "  "))
        section = "".join(lines) + rest

    entry = _configuration_entry(section, name)
    nodes = _configuration_nodes(section).value
    col = nodes[0][0].start_mark.column if nodes else 2
    replacement = ""
    if content:
        header = ": {}\n" if empty else ":\n"
        replacement = (" " * col + json.dumps(name, ensure_ascii=False) + header
                       + indent(content.rstrip() + "\n", " " * (col + 2)))
    if entry is None:
        return section.rstrip() + "\n" + replacement
    start, stop, _, _ = entry
    return section[:start] + replacement + section[stop:]
