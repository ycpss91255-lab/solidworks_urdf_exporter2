"""Which ``URDF Export Configuration*`` feature the SW2URDF config is read from.

The official example assemblies of ros/solidworks_urdf_exporter carry two
attributes: ``URDF Export Configuration`` (legacy ``SerialNode`` XML) first
and ``URDF Export Configuration (v1.4)`` (DataContract) after it.  Once the
add-in stores per-configuration settings, a feature-tree folder named
``URDF Export Configuration`` comes first as well.
"""
from sw2robot.exporter import model
from sw2robot.exporter.model import (
    _pick_sw2urdf_attribute,
    _sw2urdf_attribute_rank,
    extract_reference_geometry,
    extract_sw2urdf_attribute,
)

LEGACY = '<?xml version="1.0" encoding="utf-16"?><SerialNode/>'
V13 = '<Link xmlns="http://schemas.datacontract.org/2004/07/SW2URDF">v13</Link>'
V14 = '<Link xmlns="http://schemas.datacontract.org/2004/07/SW2URDF">v14</Link>'


class _Feature:
    def __init__(self, name, kind="Attribute", payload=None):
        self.Name = name
        self._kind = kind
        self.payload = payload

    def GetTypeName2(self):
        return self._kind


class _FeatureManager:
    def __init__(self, features):
        self._features = features

    def GetFeatures(self, _top_only):
        return self._features


class _Document:
    def __init__(self, features):
        self.FeatureManager = _FeatureManager(features)
        self.Extension = None


def _fake_payload(monkeypatch):
    monkeypatch.setattr(model, "as_iface", lambda obj, _name: obj)
    monkeypatch.setattr(model, "_sw2urdf_attribute_payload_xml",
                        lambda feature: feature.payload)


def test_rank_prefers_newest_versioned_entry():
    assert (_sw2urdf_attribute_rank("URDF Export Configuration (v1.4)")
            > _sw2urdf_attribute_rank("URDF Export Configuration (v1.3)")
            > _sw2urdf_attribute_rank("URDF Export Configuration")
            == _sw2urdf_attribute_rank("URDF Export Configuration (legacy)"))


def test_versioned_entry_wins_over_earlier_legacy_entry(monkeypatch):
    _fake_payload(monkeypatch)
    features = [
        _Feature("URDF Export Configuration", payload=LEGACY),
        _Feature("URDF Reference", kind="3DProfileFeature"),
        _Feature("URDF Export Configuration (v1.4)", payload=V14),
    ]
    assert _pick_sw2urdf_attribute(features) == (
        "URDF Export Configuration (v1.4)", V14)


def test_folder_is_skipped_and_newest_version_wins(monkeypatch):
    _fake_payload(monkeypatch)
    features = [
        _Feature("URDF Export Configuration", kind="FtrFolder"),
        _Feature("URDF Export Configuration (legacy)", payload=LEGACY),
        _Feature("URDF Export Configuration (v1.3)", payload=V13),
        _Feature("URDF Export Configuration (v1.4)", payload=V14),
    ]
    assert _pick_sw2urdf_attribute(features) == (
        "URDF Export Configuration (v1.4)", V14)


def test_legacy_entry_alone_is_still_read(monkeypatch):
    _fake_payload(monkeypatch)
    features = [_Feature("URDF Export Configuration", payload=LEGACY)]
    assert _pick_sw2urdf_attribute(features) == (
        "URDF Export Configuration", LEGACY)


def test_empty_versioned_entry_falls_back_to_legacy(monkeypatch):
    _fake_payload(monkeypatch)
    features = [
        _Feature("URDF Export Configuration", payload=LEGACY),
        _Feature("URDF Export Configuration (v1.4)", payload=""),
    ]
    assert _pick_sw2urdf_attribute(features) == (
        "URDF Export Configuration", LEGACY)


def test_marker_without_payload_is_reported(monkeypatch, capsys):
    _fake_payload(monkeypatch)
    features = [_Feature("URDF Export Configuration", kind="FtrFolder")]
    assert _pick_sw2urdf_attribute(features) == (
        "URDF Export Configuration", None)
    assert "payload could not be read" in capsys.readouterr().out


def test_no_sw2urdf_feature(monkeypatch):
    _fake_payload(monkeypatch)
    assert _pick_sw2urdf_attribute([_Feature("Origin_global", "CoordSys")]) \
        == (None, None)


def test_both_readers_pick_the_same_entry(monkeypatch):
    _fake_payload(monkeypatch)
    doc = _Document([
        _Feature("URDF Export Configuration", payload=LEGACY),
        _Feature("URDF Export Configuration (v1.4)", payload=V14),
    ])
    _frames, _axes, marker, payload = extract_reference_geometry(doc)
    assert (marker, payload) == ("URDF Export Configuration (v1.4)", V14)
    assert extract_sw2urdf_attribute(doc) == (marker, payload)
