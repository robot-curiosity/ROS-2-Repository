"""Independent mask solidity and multi-frame position experiment."""

from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
import gc
import json
from pathlib import Path
import sys


from .camera import capture
from .runtime import select, fuse
from .world import build, start, library
from .screen import freeze, execute, digest

LEVELS = ("clean", "offset5", "offset10", "bias")


def evaluate(c):
    env = build(c)
    rows = []
    for level in LEVELS:
        start(env, c)
        masks = [
            capture(env, level, c["noise_seed"] + i)
            for i in range(1 if level == "clean" else 5)
        ]
        frames = [select(mask) for mask in masks]
        newest = frames[0]
        cache = {}
        for policy in (
            ["short", "hybrid"] if level == "clean" else ["short", "hybrid", "fused"]
        ):
            g = (
                None
                if not newest
                else (fuse(frames) if policy == "fused" else newest[policy])
            )
            if g not in cache:
                start(env, c)
                result = execute(env, g) if g else dict(success=False, reason="no_mask")
                result.update(collisions=dict(env.collisions))
                cache[g] = result
            rows.append(
                dict(
                    id=c["id"],
                    kind=c["kind"],
                    condition=level,
                    method=policy,
                    selected=(
                        newest["method"] if newest and policy != "short" else "short"
                    ),
                    grasp=asdict(g) if g else None,
                    hashes=[digest(m) for m in masks],
                    **cache[g]
                )
            )
    env.close()
    del env
    gc.collect()
    return rows


if __name__ == "__main__":
    out = Path(sys.argv[1])
    cases, rejected = library(33301, 120)
    freeze(
        out,
        seed=33301,
        cases=cases,
        rejected=rejected,
        conditions=LEVELS,
        threshold=0.84,
        frames_ms=[0, 20, 40, 60, 80],
        criterion="paired pickup vs short, collision episodes; report pointwise Wilson intervals",
    )
    with ProcessPoolExecutor(6) as pool, (out / "rows.jsonl").open("x") as f:
        for rows in pool.map(evaluate, cases):
            for row in rows:
                print(json.dumps(row), file=f)
            f.flush()
