"""Static checks on .github/workflows/ci.yml for the merge queue.

The ruleset requires a single "ci-summary" check, and pull requests land
through the merge queue.  For that to work the workflow must:

* run on ``merge_group`` events (otherwise the queue waits forever),
* have a ``ci-summary`` job that waits for every other job, runs for non-draft events,
  and fails when any of them failed or was cancelled (skipped is fine),
* never cancel a merge-queue run because a newer one started,
* run no macOS job: the fork does not require (or run) macOS CI (see #40).
"""

import re
import tomllib
from pathlib import Path

import pytest
from packaging.requirements import Requirement

yaml = pytest.importorskip("yaml")

CI_YML = Path(__file__).resolve().parents[1] / ".github" / "workflows" / "ci.yml"
SUMMARY = "ci-summary"


@pytest.fixture(scope="module")
def wf():
    with CI_YML.open(encoding="utf-8") as fh:
        return yaml.safe_load(fh)


def _triggers(wf):
    # PyYAML (YAML 1.1) loads the bare key ``on`` as the boolean True.
    trig = wf.get("on", wf.get(True))
    if isinstance(trig, str):
        return {trig}
    if isinstance(trig, list):
        return set(trig)
    return set(trig or {})


def _summary(wf):
    jobs = wf.get("jobs") or {}
    assert SUMMARY in jobs, f"no {SUMMARY!r} job in ci.yml; jobs: {sorted(jobs)}"
    return jobs[SUMMARY]


def _strip_expr(value):
    text = str(value).strip()
    if text.startswith("${{") and text.endswith("}}"):
        text = text[3:-2]
    return "".join(text.split())


def test_triggers_include_merge_group(wf):
    trig = _triggers(wf)
    assert "merge_group" in trig, f"merge_group missing from triggers: {sorted(trig)}"
    assert "pull_request" in trig
    assert "workflow_dispatch" in trig


def test_ci_summary_job_exists(wf):
    job = _summary(wf)
    # the ruleset requires the check name "ci-summary"; without a name the
    # check name falls back to the job id
    assert job.get("name", SUMMARY) == SUMMARY


def test_ci_summary_needs_every_other_job(wf):
    jobs = wf.get("jobs") or {}
    job = _summary(wf)
    needs = job.get("needs") or []
    if isinstance(needs, str):
        needs = [needs]
    expected = set(jobs) - {SUMMARY}
    assert expected, "ci.yml has no jobs besides ci-summary"
    assert set(needs) == expected, (
        f"ci-summary needs {sorted(needs)}, expected every other job "
        f"{sorted(expected)}"
    )


def test_scikit_robot_minimum_job_tracks_packaging(wf):
    jobs = wf["jobs"]
    assert "test-skrobot-minimum" in jobs
    assert jobs["test"]["name"] == "pytest"
    assert "strategy" not in jobs["test"]
    project = tomllib.loads((CI_YML.parents[2] / "pyproject.toml").read_text("utf-8"))
    dependencies = map(Requirement, project["project"]["dependencies"])
    scikit_robot = next(dep for dep in dependencies if dep.name == "scikit-robot")
    minimum, = (bound.version for bound in scikit_robot.specifier if bound.operator == ">=")
    job = jobs["test-skrobot-minimum"]
    assert job["env"]["SCIKIT_ROBOT_MINIMUM"] == minimum
    commands = "\n".join(step.get("run", "") for step in job["steps"])
    assert '"scikit-robot==$SCIKIT_ROBOT_MINIMUM"' in commands
    assert re.search(r"(?m)^pytest\s", commands)


def test_gazebo_install_caches_only_debs_and_leaves_time_for_simulation(wf):
    job = wf["jobs"]["ros2-gz-sim"]
    steps = job["steps"]
    install = next(step for step in steps if step.get("id") == "gz-install")
    restore = next(step for step in steps if step.get("id") == "gz-apt-cache")
    save = next(step for step in steps if step.get("uses", "").startswith("actions/cache/save@"))
    assert steps.index(restore) < steps.index(install) < steps.index(save)
    assert restore["uses"].startswith("actions/cache/restore@")
    assert restore["with"]["path"] == save["with"]["path"] == "/var/cache/apt/archives/*.deb"
    assert "hashFiles('.github/scripts/gz-apt-packages.txt')" in restore["with"]["key"]
    assert save["with"]["key"] == "${{ steps.gz-apt-cache.outputs.cache-primary-key }}"
    assert install["timeout-minutes"] <= 7 < job["timeout-minutes"]


def _runs_on_values(job):
    """Every runner label a job can use: plain runs-on plus matrix values."""
    values = []

    def add(value):
        if isinstance(value, (list, tuple)):
            for item in value:
                add(item)
        elif isinstance(value, dict):
            for item in value.values():
                add(item)
        elif value is not None:
            values.append(str(value))

    add(job.get("runs-on"))
    matrix = (job.get("strategy") or {}).get("matrix")
    if isinstance(matrix, dict):
        for key, value in matrix.items():
            if key == "exclude":
                continue
            add(value)
    elif matrix is not None:
        add(matrix)
    return values


def _is_macos(job):
    return any("macos" in value.lower() for value in _runs_on_values(job))


def test_no_job_runs_on_macos(wf):
    jobs = wf.get("jobs") or {}
    offenders = {
        name: _runs_on_values(job)
        for name, job in jobs.items()
        if isinstance(job, dict) and _is_macos(job)
    }
    assert not offenders, f"jobs still run on macOS (see #40): {offenders}"


def test_ci_summary_does_not_need_macos(wf):
    jobs = wf.get("jobs") or {}
    needs = _summary(wf).get("needs") or []
    if isinstance(needs, str):
        needs = [needs]
    assert "test-macos" not in needs, f"ci-summary still needs test-macos: {needs}"
    macos_needs = [
        name for name in needs
        if isinstance(jobs.get(name), dict) and _is_macos(jobs[name])
    ]
    assert not macos_needs, f"ci-summary requires macOS jobs: {macos_needs}"


def test_pull_request_activities_and_no_push_trigger(wf):
    triggers = wf.get("on", wf.get(True))
    pull_request = triggers["pull_request"] or {}
    assert set(pull_request.get("types", ())) == {
        "opened", "synchronize", "reopened", "ready_for_review",
    }
    assert "push" not in triggers


def test_reported_focused_editor_checks_run_in_ci(wf):
    commands = {
        r"sh tests/e2e/verify_fixture\.sh \S+ \d+": {
            "verify_mesh_material.mjs",
            "verify_multi_box.mjs",
            "verify_obj_materials.mjs",
            "verify_shiftclick.mjs",
            "verify_type_optimistic.mjs",
        },
        "node --test": {"wait-for-editor.test.mjs"},
        "sh": {"verify_cad_frames.sh"},
    }
    runs = "\n".join(
        step.get("run", "")
        for job in ("e2e", "e2e-focused", "e2e-urdf")
        for step in wf["jobs"][job]["steps"]
    )
    missing = sorted(
        script
        for command, scripts in commands.items()
        for script in scripts
        if not re.search(
            rf"(?m)^\s*(?:E2E_PORT=\d+ )?{command}\s+(?:tests/e2e/)?{re.escape(script)}\b",
            runs,
        )
    )
    assert not missing, f"Missing focused editor checks: {', '.join(missing)}"


@pytest.mark.parametrize("event,draft,expected", [
    ("pull_request", True, False),
    ("pull_request", False, True),
    ("merge_group", None, True),
    ("workflow_dispatch", None, True),
])
def test_ci_job_conditions(wf, event, draft, expected):
    for name, job in wf["jobs"].items():
        condition = _strip_expr(job.get("if", "true"))
        prefix = "always()&&(" if name == SUMMARY else ""
        suffix = ")" if name == SUMMARY else ""
        guard = "github.event_name!='pull_request'||github.event.pull_request.draft==false"
        # Evaluate the supported conditions against synthetic event contexts.
        decisions = {
            "true": True,
            "always()": True,
            prefix + guard + suffix: event != "pull_request" or draft is False,
        }
        assert condition in decisions, f"{name}: unexpected condition {condition!r}"
        assert decisions[condition] is expected, f"{name}: {event}, draft={draft}"
        if name == SUMMARY and expected:
            assert condition.startswith("always()"), "summary must run after failed jobs"


def test_ci_summary_fails_on_failure_or_cancelled(wf):
    job = _summary(wf)
    steps = job.get("steps") or []
    run = "\n".join(str(s.get("run", "")) for s in steps if isinstance(s, dict))
    assert run.strip(), "ci-summary has no run step"
    assert "failure" in run, "ci-summary does not check for failed jobs"
    assert "cancelled" in run, "ci-summary does not check for cancelled jobs"
    assert "toJSON(needs)" in run or "needs." in run, (
        "ci-summary does not read the results of its needs"
    )
    # a skipped job (e.g. a path-filtered one) must not fail the summary
    failing_lines = [
        line for line in run.splitlines() if "failure" in line or "cancelled" in line
    ]
    for line in failing_lines:
        assert "skipped" not in line, f"ci-summary treats skipped as failure: {line!r}"


def test_queue_runs_are_not_cancelled(wf):
    conc = wf.get("concurrency")
    if conc is None or isinstance(conc, str):
        return  # no cancel-in-progress at all
    cancel = conc.get("cancel-in-progress")
    if cancel is None:
        return
    assert cancel is not True, (
        "concurrency.cancel-in-progress is literally true, so a newer run "
        "cancels a running merge-queue run"
    )
    if isinstance(cancel, str):  # literal false is fine as well
        assert "pull_request" in cancel, (
            f"cancel-in-progress {cancel!r} is not limited to pull_request events"
        )
