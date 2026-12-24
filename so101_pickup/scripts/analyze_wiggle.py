#!/usr/bin/env python3
"""Analyze a record_ticks.py recording of the guided joint check (read-only, offline).

For each movement episode (one joint deviating > THRESH ticks from its resting value) report
the servo that moved, its first-motion direction and excursion, and whether any OTHER servo
moved at the same time. Expected order and direction (URDF + direction == ticks increasing,
if servo sign = +1):
  shoulder_lift (ID2) forward/down, elbow_flex (ID3) fold down, wrist_flex (ID4) tip down,
  wrist_roll (ID5) either way, gripper (ID6) open.
  ~/robot-arm/.venv/bin/python scripts/analyze_wiggle.py FILE.jsonl
"""
import json
import sys

THRESH = 40      # ticks (~3.5 deg) to count as deliberate motion
CROSS = 25       # ticks another joint may drift during an episode (hand support jostle)
rows = [json.loads(x) for x in open(sys.argv[1]) if x.strip()]
names = list(rows[0]["ticks"])
base = dict(rows[0]["ticks"])
episodes, cur = [], None
for r in rows:
    dev = {n: r["ticks"][n] - base[n] for n in names}
    moving = [n for n in names if abs(dev[n]) > THRESH]
    if cur is None and moving:
        n = max(moving, key=lambda k: abs(dev[k]))
        cur = {"joint": n, "t0": r["t"], "first_sign": 1 if dev[n] > 0 else -1, "max": dev[n], "min": dev[n],
               "others": {k: 0 for k in names if k != n}, "rest": base[n]}
    if cur is not None:
        n = cur["joint"]
        cur["max"], cur["min"] = max(cur["max"], dev[n]), min(cur["min"], dev[n])
        for k in cur["others"]:
            cur["others"][k] = max(cur["others"][k], abs(dev[k]))
        if abs(dev[n]) <= THRESH // 2 and r["t"] - cur["t0"] > 0.5:
            cur["t1"] = r["t"]
            episodes.append(cur)
            cur = None
            base = dict(r["ticks"])   # re-baseline between episodes
if cur:
    cur["t1"] = rows[-1]["t"]
    cur["unfinished"] = True
    episodes.append(cur)
t_start = rows[0]["t"]
print(f"{len(rows)} samples over {rows[-1]['t'] - t_start:.0f}s; {len(episodes)} episodes")
for e in episodes:
    cross = {k: v for k, v in e["others"].items() if v > CROSS}
    print(f"  t+{e['t0'] - t_start:6.1f}s {e['joint']:14s} first={'+' if e['first_sign'] > 0 else '-'}ticks "
          f"range [{e['min']:+d},{e['max']:+d}] ticks from rest {e['rest']}"
          f"{'  UNFINISHED' if e.get('unfinished') else ''}{'  ALSO MOVED: ' + str(cross) if cross else ''}")
print("final ticks:", rows[-1]["ticks"])
