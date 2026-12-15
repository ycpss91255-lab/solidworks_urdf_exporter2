"""Resolve the PR represented by a pull_request or ALLGREEN queue check."""
import json
import os
import re
import subprocess
from pathlib import Path


def metadata(event, repo):
    # ALLGREEN creates a check for each entry. Earlier entries in a speculative
    # group have their own checks and must not contribute tests to this PR.
    if "pull_request" in event:
        number = event["number"]
    else:
        ref = event["merge_group"]["head_ref"]
        match = re.search(r"/pr-(\d+)-", ref)
        if not match:
            raise ValueError(f"cannot identify queued PR from {ref}")
        number = match[1]
    # Re-runs replay the original payload. Always read current labels and body.
    return json.loads(subprocess.check_output(
        ["gh", "api", f"repos/{repo}/pulls/{number}"]
    ))


if __name__ == "__main__":
    event = json.loads(Path(os.environ["GITHUB_EVENT_PATH"]).read_bytes())
    pr = metadata(event, os.environ["GITHUB_REPOSITORY"])
    head = pr["head"]["sha"]
    base = pr["base"]["sha"]
    subprocess.run(["git", "merge-base", "--is-ancestor", head, "HEAD"], check=True)
    bug = any(label["name"].casefold() == "bug" for label in pr["labels"])
    (Path(os.environ["RUNNER_TEMP"]) / "body.md").write_text(pr["body"] or "", encoding="utf-8")
    with open(os.environ["GITHUB_OUTPUT"], "a", encoding="utf-8") as output:
        print(f"head={head}\nbase={base}\nflag={'--bug' if bug else ''}", file=output)
