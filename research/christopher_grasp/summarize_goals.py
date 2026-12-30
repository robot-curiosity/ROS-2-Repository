"""Summarize completed paired experiments without pooling repeated cases."""
import json
import math
from collections import Counter
from pathlib import Path
from statistics import mean, median
import sys


def summarize(rows):
    errors = [r["error_mm"] for r in rows if r["error_mm"] is not None]
    completed = [r["elapsed_s"] for r in rows if r["success"]]
    print(len(rows), Counter(r["reason"] for r in rows),
          "collisions", sum(bool(r["collisions"]) for r in rows),
          "errors n/mean/max", len(errors), mean(errors) if errors else None, max(errors, default=None),
          "mean success s", mean(completed) if completed else None)
    for success in (False, True):
        group = [r for r in rows if r["success"] == success]
        if group:
            angles = [abs(math.degrees(math.atan2(*r["center_m"][1::-1]))) for r in group]
            print(success, "median abs angle / max XY drift mm", median(angles),
                  median(r["max_xy_drift_mm"] for r in group))


def report(path):
    folder = Path(path)
    splits = {"train": (40, 3), "validation": (21, 2), "test": (50, 2)}
    if (folder/"episodes.jsonl").exists():
        splits = {"episodes": (50, 2)}
    seen = set()
    for split, (count, width) in splits.items():
        rows = [json.loads(s) for s in (folder/f"{split}.jsonl").read_text().splitlines()]
        manifest = "protocol" if split == "episodes" else f"{split}-cases"
        plan = json.loads((folder/f"{manifest}.json").read_text())
        print(split, "rejected", len(plan["rejected"]))
        assert len(rows) == count*width
        assert len(plan["cases"]) == count
        for p in plan["cases"]:
            assert tuple(p) not in seen
            seen.add(tuple(p))
        for i in range(width):
            arm = rows[i::width]
            assert [r["center_m"] for r in arm] == plan["cases"]
            assert all(r["center_m"] == r["estimate_m"] for r in arm)
            summarize(arm)
        if width == 2:
            print("paired", Counter((a["success"], b["success"]) for a,b in zip(rows[::2], rows[1::2])))


if __name__ == "__main__":
    for path in sys.argv[1:]:
        report(path)
