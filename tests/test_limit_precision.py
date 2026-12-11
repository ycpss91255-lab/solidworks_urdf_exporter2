"""Joint limits and physics attributes keep their configured precision.

``<limit>``, ``<dynamics>``, ``<safety_controller>`` and ``<calibration>``
use ``fmt_urdf_num`` (``%.10g``) like positions do.
"""

import xml.etree.ElementTree as ET
from types import SimpleNamespace


def _joint(**kw):
    from sw2robot.exporter.model import Joint
    base = {"name": "base__slide", "parent": "base", "child": "slide",
            "jtype": "prismatic", "axis": [1, 0, 0],
            "lower": 0.0, "upper": 2.123456789}
    base.update(kw)
    return Joint(**base)


def _xml(joint):
    from sw2robot.exporter import urdf_writer as uw
    return ET.fromstring("<robot>" + uw._joint_xml(joint) + "</robot>")[0]


def test_limit_keeps_ten_significant_digits():
    frag = _xml(_joint(upper=12.345678, effort=123.456789,
                       velocity=0.123456789))
    lim = frag.find("limit")
    assert lim.get("lower") == "0"
    assert lim.get("upper") == "12.345678"
    assert lim.get("effort") == "123.456789"
    assert lim.get("velocity") == "0.123456789"


def test_limit_round_trips_width_mate_travel():
    lim = _xml(_joint()).find("limit")
    assert float(lim.get("upper")) == 2.123456789


def test_joint_config_template_round_trips_limits(tmp_path):
    from sw2robot.exporter import jointcfg

    joint = _joint(lower=-1e-7, mate_types=[], geo_note=None)
    model = SimpleNamespace(base_link="base", joints=[joint], detected_edges=[])
    path = tmp_path / "robot.joints.yaml"
    jointcfg.write_template(model, path)
    entry = jointcfg.load(path)["joints"][0]
    assert entry["lower"] == -1e-7
    assert entry["upper"] == 2.123456789


def test_continuous_limit_keeps_precision():
    frag = _xml(_joint(jtype="continuous", lower=None, upper=None,
                       effort=7.1234567, velocity=1.0000001))
    lim = frag.find("limit")
    assert lim.get("effort") == "7.1234567"
    assert lim.get("velocity") == "1.0000001"


def test_physics_attributes_keep_precision():
    frag = _xml(_joint(dynamics={"damping": 0.12345678},
                       safety={"soft_upper_limit": 2.123456789},
                       calibration={"rising": 1.23456789}))
    assert frag.find("dynamics").get("damping") == "0.12345678"
    assert frag.find("safety_controller").get(
        "soft_upper_limit") == "2.123456789"
    assert frag.find("calibration").get("rising") == "1.23456789"
