"""Finite-action contextual bandit with matched simulator rollouts."""
import argparse
import json
import math
import shutil
from pathlib import Path

from goals import TableEnv, episode, sample

ACTIONS = [[0, 0, 0], [0, 1, 0], [0, 0, -1]]
SPLITS = {"train": (231202, 40), "validation": (231203, 20), "test": (231204, 50)}


def context(point):
    angle = math.degrees(math.atan2(point[1], point[0]))
    return "left" if angle > 10 else "right" if angle < -10 else "central"


def learn(rows):
    # One decision per pickup. Q is empirical mean terminal reward.
    policy = {}
    for key in ("left", "central", "right"):
        group = [row for row in rows if context(row["estimate_m"]) == key]
        scores = []
        for action in ACTIONS:
            rewards = [int(r["success"]) - int(bool(r["collisions"]))
                       for r in group if r["residual"] == action]
            scores.append(sum(rewards)/len(rewards) if rewards else 0)
        best = max(range(len(scores)), key=scores.__getitem__)
        policy[key] = dict(q=scores, action=ACTIONS[best], n=len(group)//len(ACTIONS))
    return policy


def run(out):
    out.mkdir(parents=True, exist_ok=False)
    for source in (__file__, "goals.py"):
        shutil.copy(source, out)
    env = TableEnv()
    protocol = dict(splits=SPLITS, actions=ACTIONS, config=env.cfg.dict(),
                    gate="more validation pickups, no extra collision episodes, retain nominal")
    (out/"protocol.json").write_text(json.dumps(protocol, indent=2))
    policy = None
    for split, (seed, count) in SPLITS.items():
        cases, rejected = sample(env, seed, count)
        if split == "validation":
            cases.append([.25, 0, .012])
        (out/f"{split}-cases.json").write_text(json.dumps(dict(cases=cases, rejected=rejected)))
        rows = []
        with (out/f"{split}.jsonl").open("x") as f:
            for p in cases:
                actions = ACTIONS if split == "train" else [ACTIONS[0], policy[context(p)]["action"]]
                for i, action in enumerate(actions):
                    row = episode(env, p, p, action)
                    row["arm"] = i
                    rows.append(row)
                    print(json.dumps(row), file=f, flush=True)
        if split == "train":
            policy = learn(rows)
            (out/"policy.json").write_text(json.dumps(policy, indent=2))
            print(policy, flush=True)
        else:
            base, candidate = rows[::2], rows[1::2]
            gains = sum(int(b["success"])-int(a["success"]) for a,b in zip(base,candidate))
            extra = sum(bool(b["collisions"])-bool(a["collisions"]) for a,b in zip(base,candidate))
            if split == "validation":
                passed = gains > 0 and extra <= 0 and candidate[-1]["success"]
                (out/"decision.json").write_text(json.dumps(dict(promote=passed, gain=gains, extra=extra)))
            print(split, gains, extra, flush=True)
    env.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("out", type=Path)
    run(**vars(parser.parse_args()))
