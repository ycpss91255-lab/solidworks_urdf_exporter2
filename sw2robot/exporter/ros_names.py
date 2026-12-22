"""Rename only the finished ROS 2 tree, after resolving CAD keys and geometry."""
import logging

_LOG = logging.getLogger(__name__)


def _names(kind, names, *, reserved=()):
    # Reserve literal lowercase spellings (including existing suffixes) first.
    originals = set(names)
    used = set(reserved) - originals
    reserved = used | {name.lower() for name in originals}
    result = {}
    for old in sorted(originals, key=lambda n: (n != n.lower(), n)):
        base = name = old.lower()
        if name in used:
            i = 2
            while f"{base}_{i}" in reserved:
                i += 1
            name = f"{base}_{i}"
            reserved.add(name)
            _LOG.warning("ROS 2 %s %r collides after lowercasing; using %r", kind, old, name)
        used.add(name)
        result[old] = name
    return result


def lowercase_tree(root, mounts, world_link):
    """Update definitions and references together. Leave provenance and source paths alone."""
    links = _names("link", (node.attrib["name"] for node in root.findall("link")),
                   reserved=(world_link,))
    joints = _names("joint", (node.attrib["name"] for node in root.findall("joint")))
    materials = _names("material", (m.get("name") for m in root.iter("material") if m.get("name")))
    definitions = {"link": links, "joint": joints, "material": materials}
    for node in root.iter():
        names = definitions.get(node.tag)
        if names and node.get("name") in names:
            node.set("name", names[node.get("name")])
        for attr, mapping in (("link", links), ("joint", joints), ("reference", links)):
            value = node.get(attr)
            if value in mapping:
                node.set(attr, mapping[value])

    prefixes = _names("mount prefix", (m.prefix for m in mounts))
    for mount in mounts:
        prefix = prefixes[mount.prefix]
        references = {}
        for kind, members, mapping in (("link", mount.links, links), ("joint", mount.joints, joints)):
            targets = {key: value.removeprefix(mount.prefix)
                       for key, value in mount.references.items() if key in members}
            local = _names("mounted " + kind, targets.values())
            for key, target in targets.items():
                references[mapping[key]] = prefix + local[target]
        mount.references = references
        mount.prefix = prefix
        mount.boundary = joints[mount.boundary]
        mount.links = {links[key] for key in mount.links}
        mount.joints = {joints[key] for key in mount.joints}
        mount.outgoing = {joints[key]: value for key, value in mount.outgoing.items()}
    return links, joints


def lowercase_closures(config, links, joints):
    if not config or not config.get("closures"):
        return config
    out = dict(config)
    if "frame" in out:
        out["frame"] = links.get(out["frame"], out["frame"])
    for key in ("dependent", "independent"):
        if key in out:
            out[key] = [joints.get(name, name) for name in out[key]]
    out["closures"] = [dict(item) for item in config["closures"]]
    for item in out["closures"]:
        for key in ("link_a", "link_b"):
            if key in item:
                item[key] = links.get(item[key], item[key])
    return out
