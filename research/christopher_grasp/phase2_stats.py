"""Summaries include pre-motion rejects in pickup denominators."""
import csv
from collections import Counter
import json
import math
from pathlib import Path
from statistics import mean
import sys


def wilson(k, n):
    z = 1.95996398454
    p = k/n
    center = (p + z*z/(2*n))/(1 + z*z/n)
    margin = z*math.sqrt(p*(1-p)/n + z*z/(4*n*n))/(1 + z*z/n)
    return max(0., center-margin), min(1., center+margin)


def stats(rows):
    n = len(rows)
    k = sum(r["success"] for r in rows)
    low, high = wilson(k, n)

    def avg(field, only_success=False):
        vals = [r[field] for r in rows if r[field] is not None and (not only_success or r["success"])]
        return round(mean(vals), 4) if vals else None

    return dict(n=n, pickups=k, rate=k/n, lower=low, upper=high,
                attempted=sum(r["elapsed_s"] is not None for r in rows),
                collisions=sum(bool(r["collisions"]) for r in rows),
                error_n=sum(r["error_mm"] is not None for r in rows),
                error_mm=avg("error_mm"), success_s=avg("elapsed_s", True),
                drift_mm=avg("max_xy_drift_mm"),
                failures=dict(Counter(r["reason"] for r in rows if not r["success"])))


def read(folder):
    protocol = json.loads((folder/"protocol.json").read_text())
    rows = [json.loads(s) for s in (folder/"episodes.jsonl").read_text().splitlines()]
    expected = [(case["id"], name) for case in protocol["cases"] for name in protocol["conditions"]]
    if [(r["id"], r["condition"]) for r in rows] != expected:
        raise ValueError("Incomplete or mismatched run")
    return {name: [r for r in rows if r["condition"] == name] for name in protocol["conditions"]}


def save(path, groups):
    table = [dict(condition=name, **stats(rows)) for name,rows in groups.items()]
    with path.open("x", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=table[0])
        writer.writeheader()
        writer.writerows(table)
    for r in table:
        print(r["condition"], r["pickups"], r["n"],
              round(100*r["lower"],1), round(100*r["upper"],1), r["collisions"], r["failures"])


if __name__ == "__main__":
    for arg in sys.argv[1:]:
        folder = Path(arg)
        save(folder/"summary.csv", read(folder))
