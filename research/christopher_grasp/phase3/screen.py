"""Matched perception evaluation. Raw image hashes identify shared observations."""

from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import shutil
import sys
import time

import cv2
import mujoco
import numpy as np
import scipy

from .camera import capture
from .planner import propose
from .world import attempt, build, library, start

CONDITIONS = [
    "clean",
    "ragged",
    "incomplete",
    "occluded",
    "perspective",
    "floor",
    "mount",
    "bias",
    "offset2",
    "offset5",
    "offset10",
    "offset15",
    "mixed",
    "delay80",
    "delay150",
]


def freeze(out, **protocol):
    out.mkdir(parents=True, exist_ok=False)
    for p in Path("phase3").glob("*.py"):
        shutil.copy(p, out)
    protocol.update(
        python=sys.version,
        numpy=np.__version__,
        scipy=scipy.__version__,
        opencv=cv2.__version__,
        mujoco=mujoco.__version__,
    )
    (out / "protocol.json").write_text(json.dumps(protocol, indent=2))


def digest(mask):
    return hashlib.sha256(mask.tobytes()).hexdigest()


def detected(jaw):
    return jaw > -0.12


def execute(env, g):
    try:
        row = attempt(env, g)
    except ValueError as exc:
        if (
            "workspace" in str(exc)
            or str(exc) == "Expected tabletop cube center in meters"
        ):
            reason = "workspace"
        elif "Tracking guard" in str(exc) or str(exc) == "tracking_guard":
            reason = "tracking_guard"
        elif str(exc) == "ik_rejected":
            reason = str(exc)
        else:
            raise
        return dict(
            success=False, reason=reason, elapsed_s=float(env.data.time - env.begin)
        )
    return dict(row, detected=detected(row["jaw"]))


def evaluate(case):
    env = build(case)
    rows = []
    examples = {}
    for condition in CONDITIONS:
        start(env, case)
        mask = capture(env, condition, case["noise_seed"])
        age = int(condition[5:]) if condition.startswith("delay") else 0
        tick = time.perf_counter()
        plans = propose(mask) if age <= 100 else {}
        ms = (time.perf_counter() - tick) * 1000
        if case["id"] < 6 and condition in ("clean", "occluded", "mixed"):
            examples[condition] = mask
        methods = (
            ["short", "geometry", "pca", "core"]
            if condition == "clean"
            else ["short", "geometry"]
        )
        for method in methods:
            start(env, case)
            row = dict(
                id=case["id"],
                kind=case["kind"],
                condition=condition,
                method=method,
                digest=digest(mask),
                planning_ms=ms,
                age_ms=age,
            )
            if plans:
                g = plans[method][0]
                row.update(grasp=asdict(g), **execute(env, g))
            else:
                row.update(success=False, reason="stale" if age > 100 else "no_mask")
            row["collisions"] = dict(env.collisions)
            rows.append(row)
    env.close()
    return rows, examples


if __name__ == "__main__":
    folder = Path(sys.argv[1])
    cases, rejected = library(33101, 60)
    freeze(
        folder,
        seed=33101,
        cases=cases,
        rejected=rejected,
        conditions=CONDITIONS,
        comparison="paired pickup and collision episodes; 90 percent per condition; all requests",
    )
    with ProcessPoolExecutor(6) as pool, (folder / "rows.jsonl").open("x") as f:
        for rows, examples in pool.map(evaluate, cases):
            if examples:
                np.savez_compressed(
                    folder / ("masks-%d.npz" % rows[0]["id"]), **examples
                )
            for row in rows:
                print(json.dumps(row), file=f)
            f.flush()
