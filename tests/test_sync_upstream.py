import subprocess
from pathlib import Path

import pytest

from scripts import sync_upstream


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
    remote = tmp_path / "remote"
    git("clone", "--bare", str(fork), str(remote))
    monkeypatch.chdir(fork)
    git("remote", "set-url", "origin", str(remote))
    git("config", "user.name", "Test")
    git("config", "user.email", "test@example.com")
    monkeypatch.setattr(sync_upstream, "UPSTREAM_URL", str(upstream))
    return git


TAG = "v0.5.13"
BRANCH = f"sync/upstream-{TAG}"


def test_already_up_to_date(repos, capsys):
    repos("pull", "--ff-only", sync_upstream.UPSTREAM_URL, "main")
    sync_upstream.sync(TAG, dry_run=True)
    assert "already contains" in capsys.readouterr().out


def test_existing_branch(repos, capsys):
    repos("push", "origin", f"HEAD:refs/heads/{BRANCH}")
    sync_upstream.sync(TAG, dry_run=True)
    assert "already exists" in capsys.readouterr().out


def test_open_pr(repos, monkeypatch, capsys):
    monkeypatch.setattr(sync_upstream, "github", lambda *args: "[{\"number\":1}]")
    sync_upstream.sync(TAG)
    assert "PR already open" in capsys.readouterr().out
    assert not repos("ls-remote", "origin", f"refs/heads/{BRANCH}")


def test_clean_merge_dry_run(repos, capsys):
    base = repos("rev-parse", "HEAD")
    sync_upstream.sync(TAG, dry_run=True)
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
    sync_upstream.sync(TAG)
    assert calls[-1][:2] == ("pr", "create")
    assert "shared" in calls[-1][-1]
    assert "merge commit" in calls[-1][-1]
    assert "--label" not in calls[-1]
    assert repos("ls-remote", "origin", f"refs/heads/{BRANCH}").split()[0] == repos(
        "rev-parse", "FETCH_HEAD"
    )
    assert not repos("status", "--porcelain")
