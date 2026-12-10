"""Copy the official fingertip example and simulate assembly configurations."""

import json
import shutil
import sys
from pathlib import Path

import yaml

from sw2robot.exporter.export import build

if __name__ == "__main__":
    pkg = Path(sys.argv[1])
    shutil.copytree(Path(__file__).resolve().parents[2] / "examples" / "fingertip", pkg)
    graph = pkg / "graph.json"
    data = json.loads(graph.read_text(encoding="utf-8"))
    data.update(configuration="Closed", configurations=["Open", "Closed"])
    graph.write_text(json.dumps(data), encoding="utf-8")
    path = pkg / "fingertip.joints.yaml"
    cfg = yaml.safe_load(path.read_text(encoding="utf-8"))
    cfg.update(root_link_name="shared_base", configurations={
        "Closed": {"root_link_name": "closed_base"},
        "Old": {"root_link_name": "recovered_base"},
    })
    path.write_text(yaml.safe_dump(cfg), encoding="utf-8")
    build(str(pkg))
