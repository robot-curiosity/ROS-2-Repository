"""Fresh fixed-radius boundary check and unbounded Gaussian error models."""
import json
import sys
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from phase2 import scenes, freeze, assess, TrialEnv

LEVELS = ["xy0", "xy3", "xy4", "xy5", "xy6", "xy7", "xy8",
          "yaw12", "yaw15", "yaw18", "yaw20", "yaw25",
          "joint2_10", "gauss2_10", "gauss5_10"]


def check(case):
    env = TrialEnv()
    rows = []
    for name in LEVELS:
        row = assess(env, case, name)
        rows.append(row)
    env.close()
    return rows


if __name__ == "__main__":
    out = Path(sys.argv[1])
    cases, rejected = scenes(232303, 128)
    rng = np.random.default_rng(342303)
    for case in cases:
        case["standard_normal"] = rng.normal(size=3).tolist()
    freeze(out, dict(seed=232303, cases=cases, rejected=rejected, conditions=LEVELS,
                     criterion="report first downward crossing of 90% on each axis plus pointwise Wilson lower"),
           ["boundary.py"])
    with ProcessPoolExecutor(6) as pool, (out/"episodes.jsonl").open("x") as f:
        for rows in pool.map(check, cases):
            for row in rows:
                print(json.dumps(row), file=f)
            f.flush()
