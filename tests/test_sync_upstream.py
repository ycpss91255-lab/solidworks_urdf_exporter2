import os
import subprocess
import sys
from pathlib import Path

import pytest
import yaml

from scripts import sync_upstream

UPSTREAM = "example/project"
WORKFLOWS = Path(__file__).resolve().parents[1] / ".github" / "workflows"


@pytest.fixture
def repos(tmp_path, monkeypatch):
    def git(*args):
        return subprocess.check_output(["git", *args], text=True).strip()

    upstream = tmp_path / "upstream"
    upstream.mkdir()
    monkeypatch.chdir(upstream)
    git("init", "-b", "main")
    git("config", "user.name", "Test")
    git("config", "user.email", "test@example.com")
    Path("shared").write_text("base\n")
    git("add", ".")
    git("commit", "-m", "base")
    fork = tmp_path / "fork"
    git("clone", str(upstream), str(fork))
    Path("shared").write_text("upstream\n")
    git("commit", "-am", "upstream")
    git("tag", "v0.5.13")
    git("tag", "release/2026.12")
    remote = tmp_path / "remote"
    git("clone", "--bare", str(fork), str(remote))
    monkeypatch.chdir(fork)
    git("remote", "set-url", "origin", str(remote))
    git("config", "user.name", "Test")
    git("config", "user.email", "test@example.com")
    git("config", f"url.{upstream}.insteadOf", f"https://github.com/{UPSTREAM}.git")
    return git


TAG = "v0.5.13"
BRANCH = f"sync/upstream-{TAG}"


def test_already_up_to_date(repos, capsys):
    repos("pull", "--ff-only", f"https://github.com/{UPSTREAM}.git", "main")
    sync_upstream.sync(TAG, upstream_repo=UPSTREAM, base_branch="main", dry_run=True)
    assert "already contains" in capsys.readouterr().out


def test_existing_branch(repos, capsys):
    repos("push", "origin", f"HEAD:refs/heads/{BRANCH}")
    sync_upstream.sync(TAG, upstream_repo=UPSTREAM, base_branch="main", dry_run=True)
    assert "already exists" in capsys.readouterr().out


def test_open_pr(repos, monkeypatch, capsys):
    monkeypatch.setattr(sync_upstream, "github", lambda *args: "[{\"number\":1}]")
    sync_upstream.sync(TAG, upstream_repo=UPSTREAM, base_branch="main")
    assert "PR already open" in capsys.readouterr().out
    assert not repos("ls-remote", "origin", f"refs/heads/{BRANCH}")


def test_clean_merge_dry_run(repos, capsys):
    base = repos("rev-parse", "HEAD")
    sync_upstream.sync(TAG, upstream_repo=UPSTREAM, base_branch="main", dry_run=True)
    assert "clean merge" in capsys.readouterr().out
    parents = repos("show", "-s", "--format=%P", "HEAD").split()
    assert parents == [base, repos("rev-parse", "FETCH_HEAD")]
    assert not repos("ls-remote", "origin", f"refs/heads/{BRANCH}")


def test_conflict_pr(repos, monkeypatch):
    Path("shared").write_text("fork\n")
    repos("commit", "-am", "fork")
    calls = []

    def github(*args):
        calls.append(args)
        return "[]" if args[1] == "list" else "https://example.com/pull/1"

    monkeypatch.setattr(sync_upstream, "github", github)
    sync_upstream.sync(TAG, upstream_repo=UPSTREAM, base_branch="main")
    assert calls[-1][:2] == ("pr", "create")
    assert "shared" in calls[-1][-1]
    assert "merge commit" in calls[-1][-1]
    assert "--label" not in calls[-1]
    assert repos("ls-remote", "origin", f"refs/heads/{BRANCH}").split()[0] == repos(
        "rev-parse", "FETCH_HEAD"
    )
    assert not repos("status", "--porcelain")


def test_cli_syncs_configured_upstream_to_configured_base(repos, monkeypatch):
    repos("branch", "-m", "develop")
    calls = []

    def github(*args):
        calls.append(args)
        return {"api": "release/2026.12", "list": "[]", "create": "https://example.com/pull/1"}[
            args[0] if args[0] == "api" else args[1]
        ]

    monkeypatch.setattr(sync_upstream, "github", github)
    monkeypatch.setattr(
        "sys.argv",
        ["sync_upstream.py", "--upstream-repo", "example/project", "--base-branch", "develop"],
    )
    sync_upstream.main()
    assert calls[0] == ("api", "repos/example/project/releases/latest", "--jq", ".tag_name")
    for call in calls[1:]:
        assert call[call.index("--base") + 1] == "develop"
    assert "https://github.com/example/project/releases/tag/release%2F2026.12" in calls[-1][-1]


def test_reusable_workflow_wires_caller_credentials_and_checkouts():
    caller = yaml.load((WORKFLOWS / "sync-upstream.yml").read_text(), Loader=yaml.BaseLoader)
    job = caller["jobs"]["sync"]
    assert "environment" not in job
    assert job["secrets"] == {
        "SYNC_APP_ID": "${{ secrets.SYNC_APP_ID }}",
        "SYNC_APP_PRIVATE_KEY": "${{ secrets.SYNC_APP_PRIVATE_KEY }}",
    }
    reusable_path = WORKFLOWS / Path(job["uses"]).name
    reusable = yaml.load(reusable_path.read_text(), Loader=yaml.BaseLoader)
    interface = reusable["on"]["workflow_call"]
    assert interface["inputs"].keys() == job["with"].keys()
    assert interface["secrets"].keys() == job["secrets"].keys()
    sync = reusable["jobs"]["sync"]
    assert sync["environment"] == "upstream-sync"
    steps = sync["steps"]
    token = next(step for step in steps if step.get("id") == "sync-token")
    assert token["with"]["app-id"] == job["secrets"]["SYNC_APP_ID"]
    assert token["with"]["private-key"] == job["secrets"]["SYNC_APP_PRIVATE_KEY"]
    assert token["with"]["owner"] == "${{ github.repository_owner }}"
    assert token["with"]["repositories"] == "${{ github.repository }}"
    assert {key: value for key, value in token["with"].items() if key.startswith("permission-")} == {
        "permission-contents": "write",
        "permission-pull-requests": "write",
        "permission-workflows": "write",
    }
    source, target = [step["with"] for step in steps if "actions/checkout@" in step.get("uses", "")]
    assert source["repository"] == "${{ job.workflow_repository }}"
    assert source["ref"] == "${{ job.workflow_sha }}"
    assert source["path"] != target["path"]
    assert target["ref"] == "refs/heads/${{ inputs.base_branch }}"
    assert target["token"] == steps[-1]["env"]["GH_TOKEN"] == "${{ steps.sync-token.outputs.token }}"


@pytest.mark.skipif(sys.platform != "linux", reason="Credential check runs on Ubuntu")
@pytest.mark.parametrize(("app_id", "private_key"), [("", "key"), ("id", ""), ("id", "key")])
def test_sync_credential_check(app_id, private_key):
    workflow = yaml.load(
        (WORKFLOWS / "reusable-upstream-sync.yml").read_text(), Loader=yaml.BaseLoader
    )
    check = workflow["jobs"]["sync"]["steps"][0]["run"]
    result = subprocess.run(
        ["bash", "-e", "-c", check],
        env={**os.environ, "APP_ID": app_id, "APP_PRIVATE_KEY": private_key},
        capture_output=True,
        text=True,
    )
    if app_id and private_key:
        assert result.returncode == 0
    else:
        assert result.returncode == 1
        assert "SYNC_APP_ID and SYNC_APP_PRIVATE_KEY" in result.stdout
