"""Independent conservative camera design targets, ordered before evaluation."""
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path
import sys

from phase2 import freeze, scenes, TrialEnv, assess

LEVELS = ["xy1", "xy2", "xy3", "yaw12", "yaw13", "yaw14", "joint1_5", "joint2_5", "joint2_10"]


def check(case):
    env = TrialEnv()
    rows = [assess(env, case, level) for level in LEVELS]
    env.close()
    return rows


if __name__ == "__main__":
    out = Path(sys.argv[1])
    cases, rejected = scenes(232304, 160)
    freeze(out, dict(seed=232304, cases=cases, rejected=rejected, conditions=LEVELS,
                     criterion="separate ordered XY, yaw and joint series; stop at first Wilson 95% lower below 90%"),
           ["camera_targets.py"])
    with ProcessPoolExecutor(6) as pool, (out/"episodes.jsonl").open("x") as f:
        for rows in pool.map(check, cases):
            for row in rows:
                print(json.dumps(row), file=f)
            f.flush()
