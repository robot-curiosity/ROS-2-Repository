"""Single-path integration trial. No counterfactual actions or oracle early stops."""

from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
import gc
import json
from pathlib import Path
import sys

from .world import build, start, library, retreat
from .screen import execute, digest, freeze


from .camera import capture
from .runtime import empty
from .runtime import decide

LEVELS = ("offset5", "offset10", "shared5", "bias")


def run_path(env, c, level):
    start(env, c)
    history, trace = [], []
    for i in range(3):
        seed = c["noise_seed"] + 10 * i
        mode = "offset5" if level == "shared5" else level
        # Shared case holds direction for a burst, redraws only after retreat.
        masks = [
            capture(env, mode, seed + (0 if level == "shared5" else k))
            for k in range(5)
        ]
        choice = decide(masks, history)
        if choice is None:
            trace.append(
                dict(
                    success=False,
                    reason="no_mask",
                    elapsed_s=env.data.time - env.begin,
                    collisions=dict(env.collisions),
                )
            )
            break
        g, memory = choice
        history.append(memory)
        row = execute(env, g)
        row.pop("detected", None)
        row.update(
            grasp=asdict(g),
            hashes=[digest(m) for m in masks],
            collisions=dict(env.collisions),
        )
        trace.append(row)
        if "jaw" not in row or not empty(row["jaw"]) or i == 2:
            break
        try:
            retreat(env)
        except ValueError as ex:
            if str(ex) != "tracking_guard":
                raise
            trace.append(
                dict(
                    success=False,
                    reason=str(ex),
                    elapsed_s=env.data.time - env.begin,
                    collisions=dict(env.collisions),
                )
            )
            break
    return dict(id=c["id"], kind=c["kind"], condition=level, trace=trace)


def worker(c):
    env = build(c)
    rows = [run_path(env, c, k) for k in LEVELS]
    env.close()
    del env
    gc.collect()
    return rows


def score(r, b):
    trace = r["trace"][:b]
    attempts = [t for t in trace if "jaw" in t]
    row = dict(trace[-1])
    if attempts:
        row["error_mm"] = attempts[-1]["error_mm"]
        row["drift_mm"] = max(t["drift_mm"] for t in attempts)
    row.update(
        id=r["id"],
        kind=r["kind"],
        attempts=len(attempts),
        false_stop="jaw" in row and not empty(row["jaw"]) and not row["success"],
        false_release=any(t["success"] for t in trace[:-1]),
    )
    return row


if __name__ == "__main__":
    out = Path(sys.argv[1])
    cases, rejected = library(33401, 150)
    freeze(
        out,
        seed=33401,
        cases=cases,
        rejected=rejected,
        conditions=LEVELS,
        criterion="90% via lower 95% Wilson bound per level, report collisions separately",
        attempts=3,
        burst_ms=[0, 20, 40, 60, 80],
        policy="hybrid then history-penalized geometry",
    )
    with ProcessPoolExecutor(6) as pool, (out / "rows.jsonl").open("x") as f:
        for batch in pool.map(worker, cases):
            for row in batch:
                print(json.dumps(row), file=f)
            f.flush()
