"""Joint limits and physics attributes keep the configured value (#65).

``<limit>``, ``<dynamics>``, ``<safety_controller>`` and ``<calibration>``
used to be written with ``:.6g``, so a 1.234567891 m travel came out as
``1.23457``.  They now use ``fmt_urdf_num`` (``%.10g``) like positions do.
"""

import xml.etree.ElementTree as ET


def _joint(**kw):
    from sw2robot.exporter.model import Joint
    base = {"name": "frame__slider", "parent": "frame", "child": "slider",
            "jtype": "prismatic", "axis": [1, 0, 0],
            "lower": 0.0, "upper": 1.234567891}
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
    assert float(lim.get("upper")) == 1.234567891


def test_continuous_limit_keeps_precision():
    frag = _xml(_joint(jtype="continuous", lower=None, upper=None,
                       effort=7.1234567, velocity=1.0000001))
    lim = frag.find("limit")
    assert lim.get("effort") == "7.1234567"
    assert lim.get("velocity") == "1.0000001"


_URDF = """<?xml version="1.0"?>
<robot name="t">
  <link name="frame"/>
  <link name="slider"/>
  <joint name="j1" type="prismatic">
    <origin xyz="0 0 0" rpy="0 0 0"/>
    <parent link="frame"/><child link="slider"/>
    <axis xyz="1 0 0"/>
    <limit lower="0" upper="1" effort="10" velocity="3.14"/>
  </joint>
</robot>"""


def test_editor_overlay_keeps_limit_precision(tmp_path):
    from sw2robot.editor import core
    from sw2robot.editor.state import RobotCompilerState
    p = tmp_path / "t.urdf"
    p.write_text(_URDF, encoding="utf-8")
    st = RobotCompilerState(
        robot_name="t", urdf_path=str(p), package_dir=str(tmp_path),
        joints=[{"name": "j1", "type": "prismatic"}],
        links=[{"name": "frame"}, {"name": "slider"}], root_link="frame")
    core.set_limits(st, "j1", -0.001234567, 1.234567891)
    core.set_actuator(st, "j1", effort=123.456789, velocity=0.123456789)
    core.set_joint_physics(st, "j1", damping=0.12345678)
    j = ET.fromstring(core.build_urdf(st, sanitize=False)).find("joint")
    lim = j.find("limit")
    assert lim.get("lower") == "-0.001234567"
    assert lim.get("upper") == "1.234567891"
    assert lim.get("effort") == "123.456789"
    assert lim.get("velocity") == "0.123456789"
    assert j.find("dynamics").get("damping") == "0.12345678"


def test_joint_config_template_round_trips_limits(tmp_path):
    import types

    import yaml

    from sw2robot.exporter import jointcfg
    j = _joint(lower=-0.001234567, mate_types=[], geo_note=None)
    model = types.SimpleNamespace(base_link="frame", joints=[j],
                                  detected_edges=[])
    p = tmp_path / "r.joints.yaml"
    jointcfg.write_template(model, str(p))
    entry = yaml.safe_load(p.read_text(encoding="utf-8"))["joints"][0]
    assert entry["lower"] == -0.001234567
    assert entry["upper"] == 1.234567891


def test_physics_attributes_keep_precision():
    frag = _xml(_joint(dynamics={"damping": 0.12345678},
                       safety={"soft_upper_limit": 1.234567891},
                       calibration={"rising": 1.23456789}))
    assert frag.find("dynamics").get("damping") == "0.12345678"
    assert frag.find("safety_controller").get(
        "soft_upper_limit") == "1.234567891"
    assert frag.find("calibration").get("rising") == "1.23456789"
