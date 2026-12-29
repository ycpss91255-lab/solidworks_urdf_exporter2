"""The editor's link tree groups rows by CAD sub-assembly (issue #596).

The side panel used to nest rows only by kinematic parent.  On a model whose
parts are mostly fixed to the base, nearly every row then sits flat under the
root and there is nothing to fold.  The "cad" tree mode shows one
collapsible header row per sub-assembly instance, nested as in the
FeatureManager tree, with the link rows inside.  It changes only the view.

The fixture is the bundled ``examples/jefy`` package, which has nested
sub-assemblies (``body_servo_krs-1/KRS3300-1/...``, ``leg_left_krs-1/
foot_left_krs-1/...``).  It is built into a temporary copy, opened in the real
web editor and driven in headless Chromium.

The test needs a Chromium build (CHROME_PATH, or Chrome/Edge/Chromium found on
the machine) and the ``websockets`` package; it is skipped without either.
"""

# Exercise the same browser operations and selectors as the fork's saved CAD mode.
import test_tree_cad_groups_fork as fork

tree = fork.tree


def test_components_carry_the_cad_path(tree):
    paths = tree["cad_paths"]
    assert paths, "no links in /api/components"
    nested = {k: v for k, v in paths.items() if v and len(v) >= 3}
    assert nested, f"no link reports a nested CAD path: {paths}"
    assert any(v[:2] == ["body_servo_krs-1", "KRS3300-1"] for v in nested.values())


def test_the_tree_opens_in_cad_mode(tree):
    assert tree["initial_mode"] == "cad"
    assert any(r["group"] for r in tree["initial"])


def test_rows_of_a_group_can_be_told_apart(tree):
    labels = {}
    for r in tree["expanded"]:
        if r["in"]:
            labels.setdefault(r["in"], []).append(r["link"])
    assert labels
    for key, names in labels.items():
        assert len(set(names)) == len(names), (key, names)
    assert any(name.endswith("small_diameter_hornB_1")
               for name in labels["body_servo_krs-1/KRS3300-1"])


def test_a_large_model_starts_with_its_groups_folded(tree):
    assert len(tree["cad_paths"]) > 50
    groups = [r for r in tree["initial"] if r["group"]]
    assert groups and all(not r["open"] and r["depth"] == 0 for r in groups), groups


def test_group_rows_are_present_and_nested(tree):
    assert tree["mode_ok"], "the tree mode select has no 'cad' option"
    groups = [r for r in tree["expanded"] if r["group"]]
    keys = {r["key"] for r in groups}
    assert {"body_servo_krs-1", "leg_left_krs-1", "leg_right_krs-1"} <= keys, keys
    assert "body_servo_krs-1/KRS3300-1" in keys, keys
    assert any(r["depth"] == 1 for r in groups), groups
    # link rows keep their controls and say which group holds them
    links = [r for r in tree["expanded"] if not r["group"] and not r["root"]]
    assert links and all(r["in"] is not None for r in links)
    assert any(r["in"] == "body_servo_krs-1/KRS3300-1" for r in links)


def test_collapse_all_leaves_only_top_level_rows(tree):
    rows = tree["collapsed"]
    assert rows, "the panel is empty after collapse all"
    assert all(r["depth"] in (None, 0) for r in rows if r["group"]), rows
    assert all(not r["open"] for r in rows if r["group"]), rows
    assert all(r["in"] in (None, "") for r in rows if not r["group"]), rows
    assert len(rows) < len(tree["expanded"])


def test_fold_state_survives_a_reload(tree):
    assert tree["opened_key"] == "leg_left_krs-1"
    assert tree["after_reload_mode"] == "cad"
    rows = tree["after_reload"]
    state = {r["key"]: r["open"] for r in rows if r["group"]}
    assert state.get("leg_left_krs-1") is True, state
    assert state.get("body_servo_krs-1") is False, state
    assert any(r["in"] == "leg_left_krs-1" for r in rows if not r["group"])


def test_selecting_a_link_reveals_its_row(tree):
    assert tree["deep_link"], "no link three levels deep under body_servo_krs-1"
    assert tree["reveal"] == {"shown": True, "inView": True, "selected": True}


def test_group_header_selects_its_links(tree):
    inside = sorted(k for k, v in tree["cad_paths"].items()
                    if v and v[0] == "leg_right_krs-1")
    assert inside
    assert tree["group_pick"] == inside


def test_filter_expands_the_groups_with_matches(tree):
    rows = tree["filtered"]
    hits = [r for r in rows if not r["group"] and r["link"]
            and "small_diameter_hornB" in r["link"]]
    assert hits, rows
    for r in hits:
        assert r["in"], r
    assert all(r["open"] for r in rows if r["group"]), rows


def test_expand_all_opens_every_group(tree):
    rows = tree["expanded_again"]
    assert all(r["open"] for r in rows if r["group"])
    assert len(rows) == len(tree["expanded"])


def test_grouping_changes_only_the_view(tree):
    assert tree["urdf_after"] == tree["urdf_before"]
    assert tree["mode_back"]
    assert not any(r["group"] for r in tree["kinematic"])
