"""Prepare and optionally publish a PR for an upstream release."""

import argparse
import json
import re
import subprocess
from urllib.parse import quote


def git(*args, check=True):
    return subprocess.run(["git", *args], check=check, capture_output=True, text=True)


def github(*args):
    return subprocess.check_output(["gh", *args], text=True).strip()


def sync(tag, *, upstream_repo, base_branch, dry_run=False):
    if not tag or git("check-ref-format", f"refs/tags/{tag}", check=False).returncode:
        raise ValueError(f"Unexpected upstream release tag: {tag!r}")

    branch = f"sync/upstream-{tag}"
    ref = f"refs/heads/{branch}"
    git("fetch", "--no-tags", f"https://github.com/{upstream_repo}.git", f"refs/tags/{tag}")
    base = git("rev-parse", "HEAD").stdout.strip()
    release = git("rev-parse", "FETCH_HEAD^{commit}").stdout.strip()
    print(f"Upstream {tag}: {release}; fork base: {base}", flush=True)
    ancestry = git("merge-base", "--is-ancestor", release, base, check=False)
    if ancestry.returncode == 0:
        print(f"Fork branch {base_branch} already contains {tag}.")
        return
    if ancestry.returncode != 1:
        ancestry.check_returncode()

    if not dry_run and json.loads(
        github("pr", "list", "--base", base_branch, "--head", branch, "--json", "number")
    ):
        print(f"Sync PR already open for {tag}.")
        return
    if git("ls-remote", "--heads", "origin", ref).stdout:
        print(f"Remote branch {branch} already exists.")
        return

    title = f"Sync with upstream {tag}"
    body = (
        f"This PR follows the [{tag} release]"
        f"(https://github.com/{upstream_repo}/releases/tag/{quote(tag, safe='')}).\n\n"
        "Preserve upstream history with a merge commit.\n"
    )
    merge = git("merge", "--no-ff", "--no-edit", "-m", title, release, check=False)
    if merge.returncode == 0:
        head = git("rev-parse", "HEAD").stdout.strip()
        print(f"Prepared clean merge {head} for {branch}.")
    else:
        conflicts = git("diff", "--name-only", "--diff-filter=U").stdout
        if not conflicts:
            merge.check_returncode()
        git("merge", "--abort")
        # A branch at the upstream commit lets GitHub show the unmerged changes.
        head = release
        body += (
            f"\nMerging the release into `{base_branch}` reported conflicts in these paths. "
            f"Merge `{base_branch}` into this branch locally and resolve the conflicts for review.\n\n"
            + "".join(f"    {path}\n" for path in conflicts.splitlines())
        )
        print(f"Merge conflicts for {branch}:\n{conflicts}", end="")

    if dry_run:
        print("Dry run: skipped push and PR creation.")
        return

    git("push", "origin", f"{head}:{ref}")
    print(github("pr", "create", "--base", base_branch, "--head", branch,
                 "--title", title, "--body", body))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--upstream-repo", required=True, help="GitHub upstream owner/name")
    parser.add_argument("--base-branch", required=True, help="Target branch checked out locally")
    parser.add_argument("--tag", help="Use a specific upstream release tag")
    parser.add_argument("--dry-run", action="store_true", help="Only attempt the local merge")
    args = parser.parse_args()
    if not re.fullmatch(r"[\w-]+/[\w.-]+", args.upstream_repo, re.ASCII):
        parser.error("--upstream-repo must be a GitHub owner/name")
    try:
        tag = args.tag or github(
            "api", f"repos/{args.upstream_repo}/releases/latest", "--jq", ".tag_name"
        )
        sync(tag, upstream_repo=args.upstream_repo, base_branch=args.base_branch, dry_run=args.dry_run)
    except ValueError as error:
        parser.error(str(error))
    except subprocess.CalledProcessError as error:
        parser.exit(1, error.stderr or str(error) + "\n")


if __name__ == "__main__":
    main()
