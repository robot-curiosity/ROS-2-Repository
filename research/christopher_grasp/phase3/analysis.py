"""Paired Phase 3 analysis with no resampling or removal of failed requests."""

from collections import Counter
import csv
import json
from pathlib import Path
from statistics import mean
import sys

from scipy.stats import binomtest
from phase2_stats import wilson
from .recovery import POLICIES, rollout, learn
from .screen import CONDITIONS
from .world import KINDS


def lines(path):
    return [json.loads(s) for s in path.read_text().splitlines()]


def summarize(rows):
    n = len(rows)
    positive = [r for r in rows if r["success"]]
    k = len(positive)
    lo, hi = wilson(k, n)

    def average(field, group):
        vals = [r[field] for r in group if r.get(field) is not None]
        return round(mean(vals), 4) if vals else None

    return dict(
        n=n,
        pickups=k,
        rate=k / n,
        lower=lo,
        upper=hi,
        collisions=sum(bool(r["collisions"]) for r in rows),
        completion_s=average("elapsed_s", positive),
        attempts=average("attempts", rows),
        error_n=sum(r.get("error_mm") is not None for r in rows),
        error_mm=average("error_mm", rows),
        drift_mm=average("drift_mm", rows),
        false_stops=sum(r.get("false_stop", False) for r in rows),
        false_releases=sum(r.get("false_release", False) for r in rows),
        failures=dict(Counter(r["reason"] for r in rows if not r["success"])),
    )


def compare(a, b):
    assert [r["id"] for r in a] == [r["id"] for r in b]
    wins = sum(r["success"] and not s["success"] for r, s in zip(a, b))
    losses = sum(s["success"] and not r["success"] for r, s in zip(a, b))
    return dict(
        wins=wins,
        losses=losses,
        p=binomtest(wins, wins + losses).pvalue if wins + losses else 1.0,
    )


def write(path, table):
    with path.open("x", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=["group", *next(iter(table.values()))])
        writer.writeheader()
        for key, row in table.items():
            writer.writerow(dict(group=key, **row))


def screen(folder):
    rows = lines(folder / "rows.jsonl")
    plan = json.loads((folder / "protocol.json").read_text())
    groups = {}
    for c in CONDITIONS:
        for a in (
            ["short", "geometry", "pca", "core"]
            if c == "clean"
            else ["short", "geometry"]
        ):
            group = [r for r in rows if r["condition"] == c and r["method"] == a]
            assert [(r["id"], r["kind"]) for r in group] == [
                (p["id"], p["kind"]) for p in plan["cases"]
            ]
            groups[c + "_" + a] = group
            assert [r["digest"] for r in group] == [
                r["digest"] for r in groups[c + "_short"]
            ]
    assert sum(map(len, groups.values())) == len(rows) == 1920
    for k in KINDS:
        for a in ["short", "geometry"]:
            groups[k + "_" + a] = [r for r in groups["clean_" + a] if r["kind"] == k]
    return groups


def recovery(folder, split):
    rows = lines(folder / f"{split}-rows.jsonl")
    trees = lines(folder / f"{split}-trees.jsonl")
    q = json.loads((folder / "policy.json").read_text())
    assert len(rows) == 12 * len(trees)
    # The original logger stored the effective cap (1) in all single rows.
    # Reconstruct requested budgets from declared row order, verifying every field below.
    for i, r in enumerate(rows):
        if r["policy"] == "single":
            assert i % 12 < 3 and r["budget"] in (1, i % 3 + 1)
            r["budget"] = i % 3 + 1
    groups = {}
    for p in POLICIES:
        for b in (1, 2, 3):
            group = [r for r in rows if r["policy"] == p and r["budget"] == b]
            assert len(group) == len(trees)
            for r, t in zip(group, trees):
                assert r == rollout(t, p, q, b)
                node = t["root"]
                attempted = []
                for a in r["path"]:
                    step = node["choices"][a]
                    if "jaw" in step:
                        attempted.append(step)
                    node = step.get("next", {})
                assert len(attempted) == r["attempts"] <= b
                if attempted:
                    r["error_mm"] = attempted[-1]["error_mm"]
                    r["drift_mm"] = max(s["drift_mm"] for s in attempted)
            groups[p + str(b)] = group
    for k in KINDS:
        for p in POLICIES:
            groups[k + "_" + p] = [r for r in groups[p + "3"] if r["kind"] == k]
    return groups


def analyze(mask, rec, out):
    out.mkdir(exist_ok=False, parents=True)
    train = lines(rec / "train-trees.jsonl")
    assert learn(train) == json.loads((rec / "policy.json").read_text())
    cases = json.loads((mask / "protocol.json").read_text())["cases"]
    for split, n in (("train", 120), ("validation", 60), ("test", 120)):
        more = json.loads((rec / f"{split}-cases.json").read_text())["cases"]
        assert len(more) == n and len(lines(rec / f"{split}-trees.jsonl")) == n
        cases.extend(more)
    assert len({tuple(c["center"]) for c in cases}) == 360
    s = screen(mask)
    write(out / "mask.csv", {k: summarize(v) for k, v in s.items()})
    contrasts = {c: compare(s[c + "_geometry"], s[c + "_short"]) for c in CONDITIONS}
    for split in ("validation", "test"):
        groups = recovery(rec, split)
        write(out / f"{split}.csv", {k: summarize(v) for k, v in groups.items()})
        for a, b in [
            ("repeat", "single"),
            ("diverse", "repeat"),
            ("learned", "repeat"),
            ("learned", "diverse"),
        ]:
            contrasts[split + "_" + a + "_vs_" + b] = compare(
                groups[a + "3"], groups[b + "3"]
            )
    (out / "paired.json").write_text(json.dumps(contrasts, indent=2))


if __name__ == "__main__":
    analyze(*map(Path, sys.argv[1:]))
