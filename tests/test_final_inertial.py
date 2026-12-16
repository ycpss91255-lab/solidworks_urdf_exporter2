"""Measured inertials on the public quadruped and fingertip."""
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml
from test_config_invariants import ROOT, _build, _copy_example, _get, _ok, _serve
from test_make_root_sensor_pose import MOVED, POSE, _config, _make_root, _package

from sw2robot.exporter.inertia import INERTIA_KEYS, InertialOverrideError
from sw2robot.exporter.ros_export import build_ros_description

FRONT = "fingertip_front_2"
TENSOR = dict(zip(INERTIA_KEYS, [0.002, 0.0001, -0.0002, 0.003, 0.0003, 0.004]))


def _item(root, name):
    return root.find(f"link[@name='{name}']/inertial")


def _check(item, com):
    for key, expected in (("xyz", com), ("rpy", POSE[3:])):
        np.testing.assert_allclose(np.fromstring(item.find("origin").get(key), sep=" "),
                                   expected, rtol=0, atol=1e-9)
    for key, expected in TENSOR.items():
        assert float(item.find("inertia").get(key)) == pytest.approx(expected, abs=1e-9)


@pytest.mark.parametrize("key", ["base_link", "body_1"])
def test_positive_root_inertial(tmp_path, key):
    fields = dict(TENSOR, com=POSE[:3], rpy=POSE[3:])
    pkg = _package(tmp_path, yaml.safe_dump({"inertial": {key: fields}}))
    _make_root(pkg)
    saved = _config(pkg)["inertial"]["body_1"]
    np.testing.assert_allclose(saved["com"], MOVED[:3], rtol=0, atol=1e-9)
    _check(_item(ET.parse(pkg / "urdf/quadruped.urdf"), "body_1"), MOVED[:3])


def _finger(tmp_path, **settings):
    pkg = tmp_path / "fingertip"
    _copy_example(ROOT / "examples/fingertip", pkg)
    with (pkg / "fingertip.joints.yaml").open("a", encoding="utf-8") as stream:
        stream.write("\n" + yaml.safe_dump(settings))
    return pkg


def test_final_mirror(tmp_path):
    overrides = {name: dict(TENSOR, com=com, rpy=POSE[3:]) for name, com in
                 [(FRONT, POSE[:3]), ("copy_" + FRONT, [-0.04, 0.05, -0.06])]}
    pkg = _finger(tmp_path, mirror_limbs=[{"root": FRONT, "plane": "xz", "prefix": "copy_"}],
                  inertial=overrides)
    _build(pkg)
    plain = ET.parse(pkg / "urdf/fingertip.urdf")
    files = build_ros_description(str(pkg), pkg.name, ros_version=2)
    ros = ET.fromstring(next(data for path, data in files if path.endswith(".urdf")))
    for name, fields in overrides.items():
        _check(_item(plain, name), fields["com"])
        _check(_item(ros, name), fields["com"])


@pytest.mark.parametrize("extra", [{}, {"mass": 0.42}])
def test_ignore_mass(tmp_path, extra):
    pkg = _finger(tmp_path, inertial={FRONT: dict(extra, com=POSE[:3])})
    _build(pkg)
    path = pkg / "urdf/fingertip.urdf"
    before = path.read_bytes()
    with (pkg / "fingertip.joints.yaml").open("a", encoding="utf-8") as stream:
        stream.write(f"masses: {{{FRONT}: 0.99}}\n")
    log = _build(pkg)
    assert path.read_bytes() == before
    assert sum("masses:" in line and FRONT in line and "ignored" in line
               for line in log.splitlines()) == 1


@pytest.mark.parametrize("bad", [{"mass": 0}, {"com": [0, np.nan, 0]},
                                 {"ixx": -1}, {"rpy": [1]}])
def test_abnormal_invalid(tmp_path, bad):
    with pytest.raises(InertialOverrideError):
        _build(_finger(tmp_path, inertial={FRONT: bad}))


def test_negative_no_override(tmp_path):
    pkg = _finger(tmp_path, masses={FRONT: 0.81})
    path = pkg / "urdf/fingertip.urdf"
    _build(pkg)
    before = path.read_bytes()
    with (pkg / "fingertip.joints.yaml").open("a", encoding="utf-8") as stream:
        stream.write(f"inertial: {{{FRONT}: {{}}}}\n")
    assert "ignored because" not in _build(pkg)
    assert path.read_bytes() == before
    assert float(_item(ET.parse(path), FRONT).find("mass").get("value")) == 0.81


def test_weight_edit_preserves_measurements(tmp_path):
    pkg = _finger(tmp_path, link_names={FRONT: "front"}, inertial={"front": {"com": POSE[:3]}},
                  masses={FRONT: 0.81})
    log = _build(pkg)
    assert "ignored because" in log
    path = pkg / "urdf/fingertip.urdf"
    old = _item(ET.parse(path), "front")
    other = ET.tostring(_item(ET.parse(path), "fingertip_back_1"))
    with _serve(pkg) as base:
        assert _get(base, "/api/components")["links"]["front"]["inertial"] == {"com": POSE[:3]}
        _ok(base, "/api/set_masses", {"link": "front", "mass": 0.42})
        assert _config(pkg)["inertial"]["front"] == {"com": POSE[:3], "mass": 0.42}
        _ok(base, "/api/set_inertial", {"link": "front", "rpy": POSE[3:]})
    assert _config(pkg)["inertial"] == {FRONT: {"com": POSE[:3], "mass": 0.42, "rpy": POSE[3:]}}
    updated = _item(ET.parse(path), "front")
    assert float(updated.find("mass").get("value")) == 0.42
    assert updated.find("inertia").attrib == old.find("inertia").attrib
    assert ET.tostring(_item(ET.parse(path), "fingertip_back_1")) == other


@pytest.mark.parametrize("angle", [-0.72, 0.72])
@pytest.mark.parametrize("rpy", [POSE[3:], None])
def test_rotated_body(tmp_path, angle, rpy):
    from sw2robot.exporter.geometry import urdf_origin_matrix
    from sw2robot.exporter.variant import _pose_matrix

    fields = dict(TENSOR, com=POSE[:3])
    if rpy:
        fields["rpy"] = rpy
    rotation = [angle, -0.3, 0.4]
    pkg = _package(tmp_path, yaml.safe_dump({"root_rpy": rotation, "inertial": {
        "body_1": fields, "shin_1": {"mass": 0.42}}}))
    _make_root(pkg)
    saved = _config(pkg)["inertial"]
    moved = saved["body_1"]
    change = _pose_matrix([-0.085, -0.06, 0], rotation)
    expected = change @ _pose_matrix(POSE[:3], rpy or [0, 0, 0])
    item = _item(ET.parse(pkg / "urdf/quadruped.urdf"), "body_1")
    for pose in (_pose_matrix(moved["com"], moved["rpy"]), urdf_origin_matrix(item.find("origin"))):
        np.testing.assert_allclose(pose, expected, rtol=0, atol=1e-9)
    assert all(moved[k] == v for k, v in TENSOR.items())
    assert saved["shin_1"] == {"mass": 0.42}
