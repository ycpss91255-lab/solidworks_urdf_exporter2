"""ROS 2 xacro comments on the official fingertip assembly."""
import json
import shutil
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from sw2robot.exporter.export import build
from sw2robot.exporter.linkref import link_key
from sw2robot.exporter.pbr import provenance
from sw2robot.exporter.ros_export import build_ros_description


def _package(tmp_path, material, appearance):
    source = tmp_path / "source"
    shutil.copytree("examples/fingertip", source)
    graph = source / "graph.json"
    data = json.loads(graph.read_text(encoding="utf-8"))
    data["components"][0].update(material=material, appearance=appearance)
    graph.write_text(json.dumps(data), encoding="utf-8")
    path = Path(build(str(source)))
    files = dict(build_ros_description(str(source), path.stem, ros_version=2,
                                       urdf_name="finger", zero_origins=False))
    return path.read_bytes(), files


def _stamp(xml):
    parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
    robot = ET.fromstring(xml, parser=parser)
    return next(provenance(link) for link in robot.iter("link")
                if link_key(link) == "fingertip_back_1")


@pytest.mark.parametrize(("material", "appearance", "clean"), [
    ("純碳鋼", "metal/steel", "純碳鋼"),
    ("ABS", "塑膠", "ABS"),
    ("Steel", "metal/steel", "Steel"),
    ("鋼-->A--B", "metal", "鋼->A-B"),
    ("", "metal", None),
], ids=["positive-material", "positive-appearance", "negative-ascii",
        "abnormal-delimiters", "abnormal-empty"])
def test_xacro_provenance(tmp_path, material, appearance, clean):
    built, files = _package(tmp_path, material, appearance)
    stamp = _stamp(built)
    assert stamp.get("material") == clean
    assert stamp["appearance"] == appearance
    assert _stamp(next(v for k, v in files.items() if k.endswith(".urdf"))) == stamp
    for name, content in files.items():
        if name.endswith(".xacro"):
            assert content.isascii(), name
    macro = files["fingertip_description/urdf/finger.urdf.xacro"]
    assert _stamp(macro) == {k: v for k, v in stamp.items() if v.isascii()}


def test_fingertip_xacro_cp950(tmp_path, monkeypatch):
    xacro = pytest.importorskip("xacro")
    substitutions = pytest.importorskip("xacro.substitution_args")
    _, files = _package(tmp_path, "純碳鋼", "金屬")
    for name, content in files.items():
        if name.endswith(".xacro"):
            path = tmp_path / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(content)
    monkeypatch.setattr(xacro, "open", lambda f: open(f, encoding="cp950"), raising=False)
    monkeypatch.setattr(substitutions, "_eval_find", lambda pkg: str(tmp_path / pkg))
    entry = tmp_path / "fingertip_description/urdf/finger_control.urdf.xacro"
    robot = ET.fromstring(xacro.process_file(str(entry)).toxml())
    assert robot.find("link[@name='base_link']") is not None
