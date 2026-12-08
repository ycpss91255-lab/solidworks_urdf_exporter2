"""Prepare and optionally publish a PR for an upstream release."""

import argparse
import json
import re
import subprocess

UPSTREAM = "jsk-ros-pkg/solidworks_urdf_exporter2"
UPSTREAM_URL = f"https://github.com/{UPSTREAM}.git"


def git(*args, check=True):
    return subprocess.run(["git", *args], check=check, capture_output=True, text=True)


def github(*args):
    return subprocess.check_output(["gh", *args], text=True).strip()


def sync(tag, *, dry_run=False):
    if not re.fullmatch(r"v[0-9]+\.[0-9]+\.[0-9]+", tag):
        raise ValueError(f"Unexpected upstream release tag: {tag!r}")

    branch = f"sync/upstream-{tag}"
    ref = f"refs/heads/{branch}"
    git("fetch", "--no-tags", UPSTREAM_URL, f"refs/tags/{tag}")
    base = git("rev-parse", "HEAD").stdout.strip()
    release = git("rev-parse", "FETCH_HEAD^{commit}").stdout.strip()
    print(f"Upstream {tag}: {release}; fork base: {base}", flush=True)
    ancestry = git("merge-base", "--is-ancestor", release, base, check=False)
    if ancestry.returncode == 0:
        print(f"Fork main already contains {tag}.")
        return
    if ancestry.returncode != 1:
        ancestry.check_returncode()

    if not dry_run and json.loads(
        github("pr", "list", "--base", "main", "--head", branch, "--json", "number")
    ):
        print(f"Sync PR already open for {tag}.")
        return
    if git("ls-remote", "--heads", "origin", ref).stdout:
        print(f"Remote branch {branch} already exists.")
        return

    title = f"Sync with upstream {tag}"
    body = (
        f"This PR follows the [{tag} release]"
        f"(https://github.com/{UPSTREAM}/releases/tag/{tag}).\n\n"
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
            "\nMerging the release into fork main reported conflicts in these paths. "
            "Merge main into this branch locally and resolve the conflicts for review.\n\n"
            + "".join(f"    {path}\n" for path in conflicts.splitlines())
        )
        print(f"Merge conflicts for {branch}:\n{conflicts}", end="")

    if dry_run:
        print("Dry run: skipped push and PR creation.")
        return

    git("push", "origin", f"{head}:{ref}")
    print(github("pr", "create", "--base", "main", "--head", branch,
                 "--title", title, "--body", body))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tag", help="Use a specific upstream release tag")
    parser.add_argument("--dry-run", action="store_true", help="Only attempt the local merge")
    args = parser.parse_args()
    tag = args.tag or github("api", f"repos/{UPSTREAM}/releases/latest", "--jq", ".tag_name")
    try:
        sync(tag, dry_run=args.dry_run)
    except subprocess.CalledProcessError as error:
        parser.exit(1, error.stderr or str(error) + "\n")


if __name__ == "__main__":
    main()
