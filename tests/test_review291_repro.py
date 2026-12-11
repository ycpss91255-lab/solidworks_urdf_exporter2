"""Review reproductions for the merge (run from a checkout's tests/ folder)."""
import pytest
import yaml
from test_cad_mode_webserver import (  # noqa: F401
    TIP_LINK,
    _built_cad,
    _get_json,
    _joints_yaml,
    _link,
    _post,
    _served_urdf,
    server,
)


def _mass(base, name):
    return float(_link(_served_urdf(base), name).find("inertial/mass").get("value"))


@pytest.mark.parametrize(("route", "clear"), [
    ("set_material", {"density": None}),
    ("set_masses", {"mass": None}),
])
def test_clearing_an_override_keeps_the_cad_inertial_mass(server, route, clear):
    base, pkg = server
    assert _post(base, "/api/set_inertial", {"link": TIP_LINK, "mass": 0.42})[0] == 200
    assert _mass(base, TIP_LINK) == pytest.approx(0.42)
    assert _post(base, f"/api/{route}", {"link": TIP_LINK, **clear})[0] == 200
    cfg = yaml.safe_load(_joints_yaml(pkg))
    print("inertial block after clear:", cfg.get("inertial"))
    assert _mass(base, TIP_LINK) == pytest.approx(0.42)


def test_editor_limits_keep_full_precision_in_yaml_and_after_rebuild(server):
    base, pkg = server
    limits = [{"child": TIP_LINK, "lower": -0.001234567, "upper": 1.234567891}]
    assert _post(base, "/api/set_limits", {"limits": limits})[0] == 200
    row = next(r for r in yaml.safe_load(_joints_yaml(pkg))["joints"] if r["child"] == TIP_LINK)
    print("yaml row:", row["lower"], row["upper"])
    # any rebuilding edit regenerates the URDF from joints.yaml
    assert _post(base, "/api/set_masses", {"link": TIP_LINK, "mass": 0.42})[0] == 200
    lim = next(j for j in _served_urdf(base).findall("joint")
               if j.find("child").get("link") == TIP_LINK).find("limit")
    print("urdf after rebuild:", lim.get("lower"), lim.get("upper"))
    assert (row["lower"], row["upper"]) == (-0.001234567, 1.234567891)
    assert float(lim.get("upper")) == 1.234567891
