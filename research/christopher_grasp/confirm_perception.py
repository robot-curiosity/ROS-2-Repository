"""Independent confirmation and finer sampling near the initial transition."""
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path
import sys
from phase2 import scenes, freeze, assess, TrialEnv

LEVELS = ["xy0", "xy2", "xy4", "xy5", "xy6", "xy7", "xy8",
          "yaw10", "yaw12", "yaw15", "joint2_10"]


def confirm(case):
    env = TrialEnv()
    rows = [assess(env, case, condition) for condition in LEVELS]
    env.close()
    return rows


if __name__ == "__main__":
    out = Path(sys.argv[1])
    cases, rejected = scenes(232302, 96)
    freeze(out, dict(seed=232302, cases=cases, rejected=rejected, conditions=LEVELS,
                     criterion="highest consecutive rate >=90% and separate Wilson lower >=90%"),
           ["confirm_perception.py"])
    with ProcessPoolExecutor(6) as pool, (out/"episodes.jsonl").open("x") as f:
        for rows in pool.map(confirm, cases):
            for row in rows:
                print(json.dumps(row), file=f)
            f.flush()
