"""Static checks on .github/workflows/ci.yml for the merge queue.

The ruleset requires a single "ci-summary" check, and pull requests land
through the merge queue.  For that to work the workflow must:

* run on ``merge_group`` events (otherwise the queue waits forever),
* have a ``ci-summary`` job that waits for every other job, runs for non-draft events,
  and fails when any of them failed or was cancelled (skipped is fine),
* never cancel a merge-queue run because a newer one started,
* run no macOS job: the fork does not require (or run) macOS CI (see #40).
"""

import os
import re
import shutil
import subprocess
import sys
import time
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


def test_runs_on_merge_group(wf):
    trig = _triggers(wf)
    assert "merge_group" in trig, f"merge_group missing from triggers: {sorted(trig)}"
    assert "pull_request" in trig
    assert "workflow_dispatch" in trig


def test_ci_summary_job_exists(wf):
    job = _summary(wf)
    # the ruleset requires the check name "ci-summary"; without a name the
    # check name falls back to the job id
    assert job.get("name", SUMMARY) == SUMMARY


def test_linux_pytest_partitions_keep_every_default_case(wf):
    jobs = wf["jobs"]
    regular, generated = jobs["test"], jobs["test-generated"]
    assert regular["steps"] == generated["steps"]
    assert regular["if"] == generated["if"]
    assert regular["env"]["PYTEST_SELECTION"] == "not slow and not generated"
    assert generated["env"]["PYTEST_SELECTION"] == "not slow and generated"
    command = regular["steps"][-1]["run"]
    assert '-m "$PYTEST_SELECTION"' in command
    assert "--durations=25" in command
    assert {arg for arg in command.split() if arg.startswith("--ignore")} == {
        "--ignore=tests/test_export_consumers.py", "--ignore=tests/test_export_consistency.py"}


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


def test_gazebo_install_restores_main_cache_and_leaves_time_for_simulation(wf):
    job = wf["jobs"]["ros2-gz-sim"]
    steps = job["steps"]
    install = next(step for step in steps if step.get("id") == "gz-install")
    restore = next(step for step in steps if step.get("id") == "gz-apt-cache")
    assert steps.index(restore) < steps.index(install)
    assert restore["uses"].startswith("actions/cache/restore@")
    assert [step for step in steps if step.get("uses", "").startswith("actions/cache")] == [restore]
    assert install["timeout-minutes"] <= 9 < job["timeout-minutes"]

    warmer = yaml.safe_load(CI_YML.with_name("gz-apt-cache.yml").read_text("utf-8"))
    triggers = warmer.get("on", warmer.get(True))
    assert set(triggers) == {"push", "schedule", "workflow_dispatch"}
    assert triggers["push"]["branches"] == ["main"]
    assert set(triggers["push"]["paths"]) == {
        ".github/scripts/gz-apt-packages.txt", ".github/scripts/gz-apt-install.sh",
    }
    assert re.fullmatch(r"\d+ \d+ \* \* [0-6]", triggers["schedule"][0]["cron"])
    warm_job = warmer["jobs"]["warm"]
    assert warm_job["if"] == "github.ref == 'refs/heads/main'"
    assert warm_job["runs-on"] == job["runs-on"]
    assert warm_job["container"] == job["container"]
    warm_steps = warm_job["steps"]
    warm_restore = next(step for step in warm_steps if step.get("id") == "gz-apt-cache")
    warm_install = next(step for step in warm_steps if step.get("id") == "gz-install")
    save = next(step for step in warm_steps if step.get("uses", "").startswith("actions/cache/save@"))
    assert warm_steps.index(warm_restore) < warm_steps.index(warm_install) < warm_steps.index(save)
    assert warm_restore["uses"] == restore["uses"]
    assert warm_restore["with"] == restore["with"]
    assert warm_install["run"] == install["run"]
    assert warm_install["if"] == save["if"] == "steps.gz-apt-cache.outputs.cache-hit != 'true'"
    cache = restore["with"]
    assert cache["path"] == save["with"]["path"] == "/var/cache/apt/archives/*.deb"
    prefix = (
        "gz-apt-v2-jazzy-${{ runner.arch }}-"
        "${{ hashFiles('.github/scripts/gz-apt-packages.txt', '.github/scripts/gz-apt-install.sh') }}-"
    )
    assert cache["restore-keys"] == prefix
    assert cache["key"] == prefix + "${{ steps.gz-cache-week.outputs.week }}"
    assert save["with"]["key"] == "${{ steps.gz-apt-cache.outputs.cache-primary-key }}"


@pytest.fixture
def fake_gazebo_apt(tmp_path):
    if sys.platform != "linux" or not shutil.which("bash") or not shutil.which("timeout"):
        pytest.skip("requires Linux Bash and GNU timeout")
    scripts = CI_YML.parents[1] / "scripts"
    script = tmp_path / "gz-apt-install.sh"
    # Redirect system paths into the fixture before running the installer as-is.
    contents = (scripts / script.name).read_text("utf-8")
    for system_path in ("/etc/apt", "/var/cache/apt/archives"):
        contents = contents.replace(system_path, str(tmp_path / system_path.lstrip("/")))
    script.write_text(contents, encoding="utf-8")
    shutil.copyfile(scripts / "gz-apt-packages.txt", tmp_path / "gz-apt-packages.txt")
    sources = tmp_path / "etc/apt/sources.list"
    sources.parent.mkdir(parents=True)
    sources.write_text("deb http://archive.ubuntu.com/ubuntu noble main\n", encoding="utf-8")
    archives = tmp_path / "var/cache/apt/archives"
    archives.mkdir(parents=True)
    log = tmp_path / "apt.log"
    env = {
        **os.environ,
        "PATH": f"{tmp_path}:{os.environ['PATH']}",
        "APT_LOG": str(log),
        "APT_SOURCES": str(sources),
        "APT_ARCHIVES": str(archives),
    }
    # Run real GNU timeout with deadlines scaled 100x for a fast wall-clock test.
    timeout = tmp_path / "timeout"
    timeout.write_text(
        f"#!{sys.executable}\n"
        "import os, sys\n"
        "kill_after, limit, *command = sys.argv[1:]\n"
        "kill_seconds = float(kill_after.split('=')[1].removesuffix('s')) / 100\n"
        "seconds = float(limit.removesuffix('s')) / 100\n"
        f"os.execv({shutil.which('timeout')!r}, "
        "['timeout', f'--kill-after={kill_seconds}s', str(seconds), *command])\n",
        encoding="utf-8",
    )
    timeout.chmod(0o755)
    return tmp_path, script, env, log


@pytest.mark.parametrize("stall_on", ["update", "--download-only"])
def test_gazebo_apt_stall_switches_mirror_and_stops(fake_gazebo_apt, stall_on):
    directory, script, env, log = fake_gazebo_apt
    apt = directory / "apt-get"
    apt.write_text(
        '#!/bin/bash\n'
        'printf "%s %s\\n" "$(cut -d/ -f3 "$APT_SOURCES")" "$*" >> "$APT_LOG"\n'
        '[[ " $* " != *" $STALL_ON "* ]] || exec sleep 6\n',
        encoding="utf-8",
    )
    apt.chmod(0o755)
    started = time.monotonic()
    result = subprocess.run(
        ["bash", str(script)], env={**env, "STALL_ON": stall_on},
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=5, check=False,
    )
    elapsed = time.monotonic() - started
    print(f"{stall_on}: two-mirror failure after {elapsed:.2f} s (100x scaled deadlines)")
    assert result.returncode == 1
    assert elapsed < 5
    calls = log.read_text("utf-8").splitlines()
    expected = [
        (mirror, operation)
        for mirror in ("azure.archive.ubuntu.com", "archive.ubuntu.com")
        for operation in (("update",) if stall_on == "update" else ("update", "--download-only"))
    ]
    assert len(calls) == len(expected)
    for call, (mirror, operation) in zip(calls, expected, strict=True):
        assert call.split()[0] == mirror
        assert operation in call.split()[1:]


@pytest.mark.parametrize("install_exit", [0, 100])
@pytest.mark.parametrize("corrupt_member", ["control", "data"])
def test_gazebo_apt_replaces_only_corrupt_archives_before_install(
    fake_gazebo_apt, install_exit, corrupt_member,
):
    directory, script, env, log = fake_gazebo_apt
    archives = Path(env["APT_ARCHIVES"])
    package = archives / "gazebo.deb"
    package.write_text(corrupt_member, encoding="utf-8")
    retained = archives / "retained.deb"
    retained.write_bytes(b"good")
    (archives / "lock").touch()
    dpkg_deb = directory / "dpkg-deb"
    dpkg_deb.write_text(
        '#!/bin/bash\n'
        'case "$1" in\n'
        '  --ctrl-tarfile) member=control ;;\n'
        '  --fsys-tarfile) member=data ;;\n'
        '  *) exit 99 ;;\n'
        'esac\n'
        'contents=$(cat "$2")\n'
        'if [[ "$1" == --fsys-tarfile || "$contents" == "$member" ]]; then\n'
        '  echo "check ${2##*/}" >> "$APT_LOG"\n'
        'fi\n'
        '[[ "$contents" != "$member" ]]\n',
        encoding="utf-8",
    )
    dpkg_deb.chmod(0o755)
    apt = directory / "apt-get"
    apt.write_text(
        """#!/bin/bash
set -eu
package="$APT_ARCHIVES/gazebo.deb"
case " $* " in
  *" update "*) echo update >> "$APT_LOG" ;;
  *" --download-only "*)
    [[ $(cat "$APT_ARCHIVES/retained.deb") == good ]] || exit 99
    if [[ -f "$package" ]]; then
      echo cached >> "$APT_LOG"
    else
      echo download >> "$APT_LOG"
      printf good > "$package"
    fi
    ;;
  *" --no-download "*)
    echo install >> "$APT_LOG"
    [[ $(cat "$package") == good ]] || exit 100
    exit "$INSTALL_EXIT"
    ;;
  *" autoclean "*) echo autoclean >> "$APT_LOG" ;;
  *) exit 99 ;;
esac
""",
        encoding="utf-8",
    )
    apt.chmod(0o755)
    result = subprocess.run(
        ["bash", str(script)], env={**env, "INSTALL_EXIT": str(install_exit)},
        timeout=5, check=False,
    )
    assert result.returncode == install_exit
    expected = ["update", "cached", "check gazebo.deb", "check retained.deb", "download", "install"]
    if install_exit == 0:
        expected.append("autoclean")
    assert log.read_text("utf-8").splitlines() == expected
    assert package.read_bytes() == retained.read_bytes() == b"good"
    assert (archives / "lock").is_file()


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


def _editor_ports(run):
    # Count launches, not URLs used by clients of an already running editor.
    for line in run.replace("\\\n", " ").replace("`\n", " ").splitlines():
        if line.lstrip().startswith("#"):
            continue
        direct = re.search(r"""--port['",\s=]+(\d+)""", line)
        if direct and ("sw2robot.editor.webserver" in line or "sw2robot-web-ci.exe" in line):
            yield int(direct[1])
        # Both helpers pass their second argument to --port.
        args = re.search(r"(?:run_joint_endpoints|sh tests/e2e/verify_fixture\.sh)\s+\S+\s+(\d+)", line)
        if args:
            yield int(args[1])
        wrapper = re.search(r"\bsh (tests/e2e/verify_\w+\.sh)", line)
        if wrapper and not args:
            script = (CI_YML.parents[2] / wrapper[1]).read_text(encoding="utf-8")
            if "--port" in script:
                port = re.search(r"E2E_PORT=(\d+)", line) or re.search(r"\$\{E2E_PORT:-(\d+)\}", script)
                assert port, f"unrecognized editor port in {line}"
                yield int(port[1])


def test_fixed_editor_ports_are_unique_per_job(wf):
    for name, job in wf["jobs"].items():
        launches = {}
        for step in job["steps"]:
            for port in _editor_ports(step.get("run", "")):
                label = step.get("name", step["run"])
                assert port not in launches, f"{name} starts port {port} twice: {launches[port]} and {label}"
                launches[port] = label


def test_reported_focused_editor_checks_run_in_ci(wf):
    commands = {
        r"sh tests/e2e/verify_fixture\.sh \S+ \d+": {
            "verify_multi_box.mjs",
            "verify_obj_materials.mjs",
            "verify_shiftclick.mjs",
            "verify_type_optimistic.mjs",
        },
        "node": {"verify_mesh_material.mjs"},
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


def test_ci_summary_always_runs_and_fails_on_failure_or_cancel(wf):
    job = _summary(wf)
    # Fork drafts skip all jobs. Other events still summarize failed dependencies.
    assert _strip_expr(job["if"]) == (
        "always()&&(github.event_name!='pull_request'||github.event.pull_request.draft==false)"
    )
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


def test_merge_queue_runs_are_not_cancelled(wf):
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


def test_review_is_required(wf):
    assert "review" in _summary(wf)["needs"]
    steps = wf["jobs"]["review"]["steps"]
    assert not any(step.get("continue-on-error") for step in steps)
    gate = next(step for step in steps if "scripts/pr_gate.py" in step.get("run", ""))
    assert gate["if"] == "github.event_name != 'workflow_dispatch'"
    assert all(arg in gate["run"] for arg in ("--base", "--body", "$BUG"))


def test_review_metadata(monkeypatch):
    import runpy

    metadata = runpy.run_path(str(CI_YML.parents[1] / "scripts/review_event.py"))["metadata"]
    pr = {"body": "sample"}

    def api(args):
        assert args == ["gh", "api", "repos/owner/repo/pulls/23"]
        return b'{"body":"sample"}'

    monkeypatch.setattr(subprocess, "check_output", api)
    assert metadata({"pull_request": {"body": "old"}, "number": 23}, "owner/repo") == pr
    queue = {"head_ref": "refs/heads/gh-readonly-queue/main/pr-23-abc123"}
    assert metadata({"merge_group": queue}, "owner/repo") == pr
    with pytest.raises(ValueError, match="queued PR"):
        metadata({"merge_group": {"head_ref": "unknown"}}, "owner/repo")
