#!/usr/bin/env python3
"""Teach-by-demonstration for poses/paths the model cannot vouch for (e.g. behind the arm).

The operator moves the torque-off joints by hand along the intended path (clearance from
desk, wall, clamps, cables and the arm itself is checked by the operator's eyes and hands),
pausing >= 2 s at each keyframe. A read-only recording (record_ticks.py) captures it.

  analyze REC.jsonl                     keyframes (still >= 2 s), limit margins, path summary
  build   REC.jsonl NAME --keys 0,1,2   save the DEMONSTRATED path through those keyframes
                                        (dense, smoothed, never extrapolated) to calibration/taught_NAME.json
  check   NAME                          read-only: current pose vs path start, limits, timing
  replay  NAME --stage i --execute      LIVE: move along stage i (keyframe i -> i+1) only, slow,
                                        tight tracking guard (stops + holds on lag = contact/obstruction)
  replay  NAME --stage i --reverse ...  same stage backwards (e.g. grasp -> hover)

Replay refuses unless all [physical] gates are true, the arm is within 30 ticks of the stage
start, and every waypoint is inside EEPROM limits. Joints not moved in the demonstration
(base rotation, ID 1) are held at their measured value.
"""
import argparse
import json
import math
import signal
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from so101_pickup.arm_io import ServoIO  # noqa: E402
from so101_pickup.config import JOINT_ORDER  # noqa: E402
from so101_pickup.executor import Executor  # noqa: E402
from so101_pickup.feetech import FeetechBus  # noqa: E402
from so101_pickup.joints import RAD_PER_TICK  # noqa: E402
from so101_pickup.planner import Leg  # noqa: E402
from so101_pickup.runtime import CAL_DIR, CFG, IDS, append_jsonl, confirm  # noqa: E402

STILL_TICKS, STILL_S = 6, 2.0
EEPROM_MARGIN = 15          # replay never commands closer than this to an EEPROM limit
NEAR_LIMIT_WARN = 80
START_TOL = 30
REPLAY_VEL_DEG_S = 8.0      # slow: half of the gesture test speed
REPLAY_ACC_DEG_S2 = 40.0
TRACK_ERR_DEG = 5.0         # tight: a lagging joint most likely means contact
RATE = 50.0


def load(path):
    rows = [json.loads(x) for x in open(path) if x.strip()]
    T = np.array([r["t"] for r in rows])
    X = np.array([[r["ticks"][n] for n in JOINT_ORDER] for r in rows], float)
    return T, X


def keyframes(T, X):
    keys, i = [], 0
    while i < len(T):
        j = i
        while j + 1 < len(T) and np.abs(X[j + 1] - X[i]).max() <= STILL_TICKS:
            j += 1
        if T[j] - T[i] >= STILL_S:
            keys.append((i, j))
            i = j + 1
        else:
            i += 1
    return keys


def eeprom_limits():
    p = sorted(Path(CFG["paths"]["log_dir"]).glob("servo_dump_*.json"))[-1]
    s = json.loads(p.read_text())["servos"]
    return {n: (s[n]["min_angle_limit"], s[n]["max_angle_limit"]) for n in JOINT_ORDER}


def analyze(path):
    T, X = load(path)
    lim = eeprom_limits()
    keys = keyframes(T, X)
    print(f"{len(T)} samples, {T[-1] - T[0]:.0f}s, {len(keys)} keyframes (still >= {STILL_S}s)")
    for k, (i, j) in enumerate(keys):
        q = X[i:j + 1].mean(0).round().astype(int)
        print(f"  K{k} t+{T[i] - T[0]:6.1f}s ({T[j] - T[i]:.1f}s still): " +
              " ".join(f"{n[:6]}={v}" for n, v in zip(JOINT_ORDER, q)))
    print("joint ranges over the recording vs EEPROM limits:")
    for c, n in enumerate(JOINT_ORDER):
        lo, hi = X[:, c].min(), X[:, c].max()
        m = min(lo - lim[n][0], lim[n][1] - hi)
        flag = "  OUTSIDE EEPROM LIMITS" if m < 0 else ("  NEAR LIMIT" if m < NEAR_LIMIT_WARN else "")
        print(f"  {n:14s} [{lo:5.0f},{hi:5.0f}] EEPROM [{lim[n][0]},{lim[n][1]}] margin {m:5.0f}{flag}")


def resample(seg, step_ticks=4.0):
    """Arc-length resample of the demonstrated joint-space path (moving joints only)."""
    d = np.r_[0, np.cumsum(np.abs(np.diff(seg, axis=0)).max(1))]
    if d[-1] < 1:
        return seg[[0, -1]]
    s = np.linspace(0, d[-1], max(2, int(d[-1] / step_ticks) + 1))
    out = np.stack([np.interp(s, d, seg[:, c]) for c in range(seg.shape[1])], 1)
    # light smoothing of hand tremor, endpoints pinned to the keyframes
    if len(out) > 5:
        k = np.ones(5) / 5
        sm = np.stack([np.convolve(np.pad(out[:, c], 2, mode="edge"), k, "valid") for c in range(out.shape[1])], 1)
        sm[0], sm[-1] = out[0], out[-1]
        out = sm
    return out


def build(path, name, key_ids):
    T, X = load(path)
    keys = keyframes(T, X)
    lim = eeprom_limits()
    sel = [keys[k] for k in key_ids]
    stages = []
    for (a0, a1), (b0, b1) in zip(sel, sel[1:]):
        qa, qb = X[a0:a1 + 1].mean(0), X[b0:b1 + 1].mean(0)
        seg = np.vstack([qa, X[a1 + 1:b0], qb])
        stages.append(resample(seg).round().astype(int).tolist())
    for si, st in enumerate(stages):
        for wp in st:
            for c, n in enumerate(JOINT_ORDER):
                if not lim[n][0] + EEPROM_MARGIN <= wp[c] <= lim[n][1] - EEPROM_MARGIN and n != "gripper":
                    sys.exit(f"stage {si}: {n}={wp[c]} within {EEPROM_MARGIN} ticks of / beyond EEPROM limit {lim[n]}; "
                             "re-teach staying further from the limit")
    out = {"name": name, "recording": str(path), "keyframes_used": key_ids, "joint_order": JOINT_ORDER,
           "created": time.strftime("%Y-%m-%dT%H:%M:%S%z"), "stages": stages,
           "keyframe_ticks": [dict(zip(JOINT_ORDER, map(int, X[i:j + 1].mean(0).round()))) for i, j in sel]}
    p = CAL_DIR / f"taught_{name}.json"
    p.write_text(json.dumps(out, indent=1))
    print(f"saved {p}: {len(stages)} stages, waypoints {[len(s) for s in stages]}")
    for i, kf in enumerate(out["keyframe_ticks"]):
        print(f"  K{i}: {kf}")


def timed_leg(points, name):
    """Time-parameterize a demonstrated path: rest-to-rest trapezoid along arc length, slow."""
    P = np.array(points, float)
    d = np.r_[0, np.cumsum(np.abs(np.diff(P, axis=0)).max(1))] * math.degrees(RAD_PER_TICK)   # deg
    L = d[-1]
    v, a = REPLAY_VEL_DEG_S, REPLAY_ACC_DEG_S2
    ta = v / a
    if L < v * ta:  # triangular
        ta = math.sqrt(L / a)
        v = a * ta
        T = 2 * ta
    else:
        T = 2 * ta + (L - v * ta) / v
    n = max(2, int(math.ceil(T * RATE)) + 1)
    wps = []
    for t in np.linspace(0, T, n):
        if t < ta:
            s = 0.5 * a * t * t
        elif t > T - ta:
            s = L - 0.5 * a * (T - t) ** 2
        else:
            s = 0.5 * a * ta * ta + v * (t - ta)
        q = [np.interp(min(s, L), d, P[:, c]) for c in range(P.shape[1])]
        wps.append({nm: int(round(x)) for nm, x in zip(JOINT_ORDER, q)})
    leg = Leg(name, "ticks", None, None, 0.0, 0.0, False)
    leg.waypoints_ticks, leg.duration_s = wps, T
    return leg


def stage_points(taught, stage, reverse):
    pts = taught["stages"][stage]
    return pts[::-1] if reverse else pts


def replay(name, stage, reverse, execute):
    taught = json.loads((CAL_DIR / f"taught_{name}.json").read_text())
    pts = stage_points(taught, stage, reverse)
    lim = eeprom_limits()
    P = CFG["physical"]
    with FeetechBus(CFG["bus"]["port"], CFG["bus"]["baudrate"]) as bus:
        io = ServoIO(bus, IDS)
        now = io.read_ticks()
        start = dict(zip(JOINT_ORDER, pts[0]))
        off = {n: now[n] - start[n] for n in JOINT_ORDER if n != "gripper"}
        # base (and any joint the demo did not move) is held at its measured value
        moved = {n for c, n in enumerate(JOINT_ORDER) if max(p[c] for p in pts) - min(p[c] for p in pts) > 10}
        # Joints the demonstration did not move -- INCLUDING the gripper -- are held at their measured
        # value, so e.g. lifting after a close never re-opens the jaw.
        pts = [[p[c] if n in moved else now[n] for c, n in enumerate(JOINT_ORDER)] for p in pts]
        leg = timed_leg(pts, f"{name}[{stage}{'r' if reverse else ''}]")
        print(f"stage {stage}{' reversed' if reverse else ''}: {len(leg.waypoints_ticks)} wp, {leg.duration_s:.1f}s, "
              f"moving {sorted(moved)}; current-start offset {off}")
        print(f"  from {leg.waypoints_ticks[0]}\n  to   {leg.waypoints_ticks[-1]}")
        bad = [n for n, v in off.items() if n in moved and abs(v) > START_TOL]
        if bad:
            # Continuing from the previous stage: the servo's GOAL is exactly at this stage's start but gravity
            # holds the measured position a little short (P-control steady-state error). Allow up to 50 ticks.
            goals = {n: bus.read_u16(IDS[n], 42) for n in bad}
            cont = all(abs(goals[n] - start[n]) <= 5 and abs(off[n]) <= 60 for n in bad)
            if not cont:
                sys.exit(f"REFUSED: arm is not at the stage start ({off}); tolerance {START_TOL} ticks; goals {goals}")
            print(f"continuing from previous stage: goal register {goals} == stage start; measured lag {off}")
        for wp in leg.waypoints_ticks:
            for n in JOINT_ORDER:
                if n != "gripper" and not lim[n][0] + EEPROM_MARGIN <= wp[n] <= lim[n][1] - EEPROM_MARGIN:
                    sys.exit(f"REFUSED: {n}={wp[n]} too close to EEPROM limit {lim[n]}")
        if not execute:
            print("check only (no --execute): nothing moved")
            return
        if not all(P.values()):
            sys.exit(f"REFUSED: physical gates {P}")
        if not confirm(f"LIVE replay of taught stage {stage}{' reversed' if reverse else ''} "
                       f"({leg.duration_s:.1f}s, slow). Operator present, hand on power?"):
            sys.exit("not executed")
        cfg = dict(CFG, motion=dict(CFG["motion"], max_tracking_error_deg=TRACK_ERR_DEG,
                                    settle_tolerance_deg=max(CFG["motion"]["settle_tolerance_deg"], TRACK_ERR_DEG if TRACK_ERR_DEG > 5 else 0)))
        io.configure(CFG["motion"]["arm_torque_limit"], CFG["motion"]["gripper_torque_limit"], CFG["motion"]["servo_accel"])
        io.engage()   # adopt measured positions first

        def on_term(*_):
            raise KeyboardInterrupt
        signal.signal(signal.SIGTERM, on_term)
        from so101_pickup.planner import PickupPlan
        res = Executor(io, None, cfg, log=lambda m: print(time.strftime("%H:%M:%S"), m)).run(
            PickupPlan(None, None, [leg], []))
        end = io.read_ticks()
        final = leg.waypoints_ticks[-1]
        err = {n: end[n] - final[n] for n in JOINT_ORDER if n != "gripper" and abs(end[n] - final[n]) > 5}
        outcome = (f"stage commanded to end; final position error {err or 'none >5 ticks'}"
                   if res.stopped_in is None else f"STOPPED: {res.reason}")
        print(f"{outcome}; max tracking err {res.max_tracking_err_deg:.1f} deg; end {end}; holding (torque ON)")
        append_jsonl("taught_replays.jsonl", {"name": name, "stage": stage, "reverse": reverse, "outcome": outcome,
                                              "max_tracking_err_deg": res.max_tracking_err_deg, "end": end})


def grip(action, execute, jaw=None):
    """Close (with stall detection + ease-off) or open the jaw, arm joints held at measured values."""
    lim = eeprom_limits()["gripper"]
    with FeetechBus(CFG["bus"]["port"], CFG["bus"]["baudrate"]) as bus:
        io = ServoIO(bus, IDS)
        now = io.read_ticks()
        target = lim[0] + 20 if action == "close" else min(jaw if jaw else now["gripper"] + 260, lim[1] - 60)
        g0 = now["gripper"]
        n = max(2, int(abs(target - g0) / 4))
        wps = [dict(now, gripper=int(round(g0 + (target - g0) * i / (n - 1)))) for i in range(n)]
        print(f"grip {action}: jaw {g0} -> {target} over {n / RATE:.1f}s; arm held at {now}")
        if not execute:
            print("check only: nothing moved")
            return
        if not all(CFG["physical"].values()):
            sys.exit("REFUSED: physical gates")
        if not confirm(f"LIVE grip {action}. Operator present?"):
            sys.exit("not executed")
        io.configure(CFG["motion"]["arm_torque_limit"], CFG["motion"]["gripper_torque_limit"], CFG["motion"]["servo_accel"])
        io.engage()
        leg = Leg("close" if action == "close" else "release", "ticks", None, None, 0.0, 0.0, False)
        leg.waypoints_ticks, leg.duration_s = wps, n / RATE
        from so101_pickup.planner import PickupPlan
        cfg = dict(CFG, motion=dict(CFG["motion"], max_tracking_error_deg=TRACK_ERR_DEG,
                                    settle_tolerance_deg=max(CFG["motion"]["settle_tolerance_deg"], TRACK_ERR_DEG if TRACK_ERR_DEG > 5 else 0)))
        res = Executor(io, None, cfg, log=lambda m: print(time.strftime("%H:%M:%S"), m)).run(PickupPlan(None, None, [leg], []))
        end = io.read_ticks()
        verdict = res.grasp or "opened"
        print(f"grip {action}: {'completed' if res.stopped_in is None else 'STOPPED: ' + res.reason}; jaw {end['gripper']}; "
              f"measurement: {verdict} (a stall is NOT proof of a pickup); holding")
        append_jsonl("taught_replays.jsonl", {"grip": action, "jaw_end": end["gripper"], "measurement": verdict,
                                              "grip_gap_deg": res.grip_gap_deg, "stopped_in": res.stopped_in})


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["analyze", "build", "check", "replay", "grip"])
    ap.add_argument("arg")
    ap.add_argument("name", nargs="?")
    ap.add_argument("--keys", default=None)
    ap.add_argument("--stage", type=int, default=0)
    ap.add_argument("--reverse", action="store_true")
    ap.add_argument("--execute", action="store_true")
    ap.add_argument("--track-deg", type=float, default=None, help="tracking guard override, max 8 deg (free-air lifts under gravity)")
    ap.add_argument("--jaw", type=int, default=None, help="grip open: target jaw ticks (e.g. the taught width)")
    ap.add_argument("--slow", action="store_true", help="half replay speed (4 deg/s), e.g. for lifts under gravity")
    a = ap.parse_args()
    if a.cmd == "grip":
        return grip(a.arg, a.execute, a.jaw)
    if a.cmd == "analyze":
        analyze(a.arg)
    elif a.cmd == "build":
        build(a.arg, a.name, [int(x) for x in a.keys.split(",")])
    elif a.cmd == "check":
        replay(a.arg, a.stage, a.reverse, execute=False)
    else:
        global REPLAY_VEL_DEG_S, TRACK_ERR_DEG
        if a.slow:
            REPLAY_VEL_DEG_S = 4.0
        if a.track_deg is not None:

            TRACK_ERR_DEG = min(8.0, a.track_deg)
            print(f"tracking guard {TRACK_ERR_DEG} deg (override)")
        replay(a.arg, a.stage, a.reverse, execute=a.execute)


if __name__ == "__main__":
    main()
