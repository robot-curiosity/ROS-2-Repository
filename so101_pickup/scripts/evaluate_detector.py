#!/usr/bin/env python3
"""Score a detector on hand-labelled images: precision, recall, AP50, AP50-95, FP, FN, box and centre error.

  scripts/evaluate_detector.py --model ~/cleaning-robot/models/best_ncnn_model [--root DIR] [--conf 0.45] [--out FILE]

Labels come from scripts/annotate.py. Refuses to run on unlabelled, broken or object-free data.
"""
import argparse
import json
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from so101_pickup import dataset  # noqa: E402

MIN_OBJECTS = 100

if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--model", type=Path, required=True)
    ap.add_argument("--root", type=Path, default=Path.home() / "so101-data" / "validation")
    ap.add_argument("--conf", type=float, default=0.45, help="operating threshold ([pickup] min_confidence)")
    ap.add_argument("--out", type=Path)
    a = ap.parse_args()
    s = dataset.scan(a.root)
    if s.errors:
        sys.exit("fix the dataset first:\n  " + "\n  ".join(s.errors))
    if s.unlabelled:
        sys.exit(f"{len(s.unlabelled)} images are not labelled yet; label them all, or results depend on which were skipped")
    if not any(s.labelled.values()):
        sys.exit("no labelled objects: accuracy is undefined")
    r = subprocess.run([ROOT / "scripts" / "in_vision_container.sh", "predict_dataset.py"], capture_output=True, text=True,
                       env={**os.environ, "DATA": str(a.root), "MODEL": str(a.model.expanduser())})
    line = next((x for x in r.stdout.splitlines() if x.startswith("RESULT ")), None)
    if r.returncode or line is None:
        sys.exit("prediction failed:\n" + r.stderr[-1500:])
    res = {"model": str(a.model), "dataset": str(a.root), **dataset.score(s.labelled, json.loads(line[7:]), a.conf)}
    if res["objects"] < MIN_OBJECTS:
        res["warning"] = f"only {res['objects']} objects: treat these numbers as rough (aim for {MIN_OBJECTS}+)"
    text = json.dumps(res, indent=1)
    print(text)
    if a.out:
        with open(a.out, "x") as f:
            f.write(text)
