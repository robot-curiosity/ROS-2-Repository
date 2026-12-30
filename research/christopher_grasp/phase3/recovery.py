"""Sensor-gated recovery with matched branching and finite-horizon Q learning."""

from concurrent.futures import ProcessPoolExecutor
import copy
from dataclasses import asdict
import json
from pathlib import Path
import sys

import numpy as np
from .camera import capture
from .runtime import empty, relative, diverse, context
from .planner import propose
from .world import build, start, retreat, library
from .screen import execute, digest, freeze

SPLITS = {"train": (33201, 120), "validation": (33202, 60), "test": (33203, 120)}
ACTIONS = ("repeat", "diverse")
POLICIES = ("single", "repeat", "diverse", "learned")


def branch(env, case, depth=1, history=(), previous=None):
    # Latched sensor input. The same noise draw is used at equal depths.
    mask = capture(env, case["condition"], case["noise_seed"] + depth)
    plans = propose(mask)
    node = dict(
        depth=depth,
        mask=digest(mask),
        time=float(env.data.time - env.begin),
        truth_for_score=env.obj.tolist(),
        choices={},
    )
    if not plans:
        node["stop"] = "no_mask"
        return node
    center = plans["pca"][0].xy
    node["centroid"] = center
    node["state"] = "start" if depth == 1 else context(depth, center, previous)
    # Fork the simulator at this observation to score the available actions.
    # A policy follows one branch only. Sibling outcomes are never its inputs.
    saved = env.data, env.target.copy(), env.collisions.copy(), env.last_sample
    for action in (("repeat",) if depth == 1 else ACTIONS):
        env.data = copy.copy(saved[0])
        env.target, env.collisions, env.last_sample = (
            saved[1].copy(),
            saved[2].copy(),
            saved[3],
        )
        g = (
            plans["geometry"][0]
            if action == "repeat"
            else diverse(plans, center, history)
        )
        row = execute(env, g)
        row.pop("detected", None)
        row.update(grasp=asdict(g), collisions=dict(env.collisions))
        node["choices"][action] = row
        if "jaw" not in row:
            row["stop"] = row["reason"]
            continue
        row["empty"] = empty(row["jaw"])
        if not row["empty"] or depth == 3:
            row["stop"] = "budget" if row["empty"] else "occupied"
            continue
        try:
            retreat(env)
        except ValueError as exc:
            if str(exc) != "tracking_guard":
                raise
            row["retreat_stop"] = "tracking_guard"
        row["after_retreat_s"] = float(env.data.time - env.begin)
        row["after_collisions"] = dict(env.collisions)
        if "retreat_stop" not in row:
            row["next"] = branch(
                env, case, depth + 1, history + (relative(g, center),), center
            )
    env.data, env.target, env.collisions, env.last_sample = saved
    return node


def worker(case):
    env = build(case)
    start(env, case)
    tree = branch(env, case)
    env.close()
    return dict(
        id=case["id"], kind=case["kind"], condition=case["condition"], root=tree
    )


def nodes(node, depth):
    if node["depth"] == depth:
        if node["choices"]:
            yield node
        return
    for row in node["choices"].values():
        if "next" in row:
            yield from nodes(row["next"], depth)


def learn(trees):
    # Backward fitted tabular Q. Rewards are training labels only.
    q = {}
    for depth in (3, 2):
        samples = {}
        for tree in trees:
            for node in nodes(tree["root"], depth):
                key = node["state"]
                group = samples.setdefault(key, {a: [] for a in ACTIONS})
                for a, row in node["choices"].items():
                    future = row.get("next", {})
                    if future.get("choices"):
                        value = max(q[future["state"]]["means"].values())
                    else:
                        value = float(row["success"] and "after_retreat_s" not in row)
                    collision = bool(row.get("after_collisions", row["collisions"]))
                    group[a].append(value - 0.03 - 0.25 * collision)
        for key, group in samples.items():
            means = {a: float(np.mean(group[a])) for a in ACTIONS}
            q[key] = dict(
                means=means, n=len(group["repeat"]), action=max(ACTIONS, key=means.get)
            )
    return q


def rollout(tree, policy, q, budget=3):
    node = tree["root"]
    path = []
    collisions = {}
    success = False
    elapsed = 0.0
    false_stop = false_release = False
    attempts = 0
    stop_at = 1 if policy == "single" else budget
    while True:
        if not node["choices"]:
            reason = "no_mask"
            break
        if node["depth"] == 1:
            a = "repeat"
        elif policy == "learned":
            a = q.get(node["state"], {}).get("action", "repeat")
        else:
            a = policy
        row = node["choices"][a]
        path.append(a)
        elapsed = row["elapsed_s"]
        attempts += int("jaw" in row)
        collisions = row["collisions"]
        reason, success = row["reason"], row["success"]
        false_stop |= "jaw" in row and not row["empty"] and not success
        if node["depth"] == stop_at or "after_retreat_s" not in row:
            break
        false_release |= success
        success = False
        collisions = row["after_collisions"]
        elapsed = row["after_retreat_s"]
        if "next" not in row:
            reason = row["retreat_stop"]
            break
        node = row["next"]
    return dict(
        id=tree["id"],
        kind=tree["kind"],
        condition=tree["condition"],
        policy=policy,
        budget=budget,
        path=path,
        attempts=attempts,
        success=success,
        reason=reason,
        elapsed_s=elapsed,
        collisions=collisions,
        false_stop=false_stop,
        false_release=false_release,
    )


def run(out):
    freeze(
        out,
        splits=SPLITS,
        actions=ACTIONS,
        policies=POLICIES,
        empty_tolerance_rad=0.005,
        criterion="learned must beat repeat and diverse on validation at three attempts with no extra collision episodes",
        noise="balanced 5, 10, 15 mm random direction, fresh at each observation",
    )
    q = {}
    with ProcessPoolExecutor(6) as pool:
        for split, (seed, n) in SPLITS.items():
            cases, rejected = library(seed, n)
            for c in cases:
                c["condition"] = ["offset5", "offset10", "offset15"][
                    (c["id"] // 6 + c["id"] % 6) % 3
                ]
            (out / f"{split}-cases.json").write_text(
                json.dumps(dict(cases=cases, rejected=rejected))
            )
            trees = []
            with (out / f"{split}-trees.jsonl").open("x") as f:
                for tree in pool.map(worker, cases):
                    print(json.dumps(tree), file=f, flush=True)
                    trees.append(tree)
            if split == "train":
                q = learn(trees)
                (out / "policy.json").write_text(json.dumps(q, indent=2))
                continue
            rows = [
                rollout(t, p, q, b) for t in trees for p in POLICIES for b in (1, 2, 3)
            ]
            with (out / f"{split}-rows.jsonl").open("x") as f:
                for r in rows:
                    print(json.dumps(r), file=f)
            scores = {}
            for p in POLICIES:
                group = [r for r in rows if r["policy"] == p and r["budget"] == 3]
                scores[p] = [
                    sum(r["success"] for r in group),
                    sum(bool(r["collisions"]) for r in group),
                ]
            if split == "validation":
                passed = all(
                    scores["learned"][0] > scores[p][0]
                    and scores["learned"][1] <= scores[p][1]
                    for p in ACTIONS
                )
                (out / "decision.json").write_text(
                    json.dumps(dict(promote=passed, scores=scores))
                )
            print(split, scores, flush=True)


if __name__ == "__main__":
    run(Path(sys.argv[1]))
