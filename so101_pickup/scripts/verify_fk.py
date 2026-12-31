#!/usr/bin/env python3
"""Validate (and optionally correct) the joint calibration with tape-measured points.

READ-ONLY on the bus: torque is not touched. Arm joints 2..5 must be torque-off so
you can hand-guide them (pan/ID 1 may be holding; then all points share one pan).

Measurement convention (write it on the table):
  origin  = centre of the base's rotation axis, on the table surface
  forward = +X = direction the arm points at shoulder_pan = 0
  left    = +Y (looking forward), up = +Z
Touch the point MIDWAY BETWEEN THE FINGERTIPS (jaws nearly closed) to each mark.
Spread marks across the workspace and heights (use a block for some z > 0).

  ~/robot-arm/.venv/bin/python scripts/verify_fk.py collect     # add points (interactive)
  ~/robot-arm/.venv/bin/python scripts/verify_fk.py report      # FK error with current calibration
  ~/robot-arm/.venv/bin/python scripts/verify_fk.py fit         # fit zero offsets on FIT points,
                                                                # judge on HOLDOUT points, ask to save
Every 3rd collected point is a HOLDOUT point (never used for fitting).
"""
import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from so101_pickup.config import ARM_JOINTS  # noqa: E402
from so101_pickup.feetech import FeetechBus  # noqa: E402
from so101_pickup.joints import RAD_PER_TICK  # noqa: E402
from so101_pickup.runtime import CAL_DIR, CFG, IDS, JOINT_CAL_PATH, SURFACE_PATH, kinematics, load_joint_cal  # noqa: E402, F401

PTS = CAL_DIR / "fk_points.jsonl"
PAN_AXIS_X = 0.0388353   # upstream URDF: shoulder_pan origin in base_link
TABLE_Z = -0.0024        # upstream URDF: bottom of base_so101_v2 mesh in base_link
PASS_MM = 15.0


def to_base(fwd_cm, left_cm, up_cm):
    return np.array([fwd_cm / 100 + PAN_AXIS_X, left_cm / 100, up_cm / 100 + TABLE_Z])


def load_points():
    if not PTS.exists():
        return []
    return [json.loads(line) for line in PTS.read_text().splitlines() if line.strip()]


def add_point(bus, f, l, u):
    ticks = {n: bus.present_position(i) for n, i in IDS.items()}
    n = len(load_points())
    rec = {"time": time.strftime("%H:%M:%S"), "ticks": ticks, "measured_m": to_base(f, l, u).tolist(),
           "raw_cm": [f, l, u], "role": "holdout" if n % 3 == 2 else "fit"}
    with open(PTS, "a") as fh:
        fh.write(json.dumps(rec) + "\n")
    print(f"  saved point {n} ({rec['role']}) ticks={ticks}")


def collect():
    with FeetechBus(CFG["bus"]["port"], CFG["bus"]["baudrate"]) as bus:
        while True:
            s = input("Hold fingertips on a mark, then enter 'fwd_cm left_cm up_cm' (blank = done): ").strip()
            if not s:
                return
            try:
                f, l, u = map(float, s.split())
            except ValueError:
                print("need three numbers")
                continue
            add_point(bus, f, l, u)


def errors(kin, zeros, signs, pts):
    out = []
    for p in pts:
        q = [signs[j] * (p["ticks"][n] - zeros[j]) * RAD_PER_TICK for j, n in enumerate(ARM_JOINTS)]
        out.append(kin.tcp_position(np.array(q)) - np.array(p["measured_m"]))
    return np.array(out)


def report(kin, cal, pts, label="current"):
    zeros = [cal.joints[n].zero_ticks for n in ARM_JOINTS]
    signs = [cal.joints[n].sign for n in ARM_JOINTS]
    for role in ("fit", "holdout"):
        sub = [p for p in pts if p["role"] == role]
        if not sub:
            continue
        e = np.linalg.norm(errors(kin, zeros, signs, sub), axis=1) * 1000
        print(f"[{label}] {role:7s} n={len(sub)}  rms {np.sqrt(np.mean(e**2)):.1f} mm  max {e.max():.1f} mm  "
              f"per-point {np.round(e, 1).tolist()}")


def fit(kin, cal, pts):
    fitp = [p for p in pts if p["role"] == "fit"]
    hold = [p for p in pts if p["role"] == "holdout"]
    if len(fitp) < 5 or len(hold) < 3:
        sys.exit(f"need >=5 fit and >=3 holdout points (have {len(fitp)}/{len(hold)})")
    signs = [cal.joints[n].sign for n in ARM_JOINTS]
    z = np.array([cal.joints[n].zero_ticks for n in ARM_JOINTS], float)
    free = [0, 1, 2, 3]   # wrist_roll barely moves the TCP; leave it
    for _ in range(30):
        r = errors(kin, z, signs, fitp).ravel()
        J = np.zeros((len(r), len(free)))
        for k, j in enumerate(free):
            dz = z.copy()
            dz[j] += 1.0
            J[:, k] = (errors(kin, dz, signs, fitp).ravel() - r)
        step = np.linalg.lstsq(J, -r, rcond=None)[0]
        z[free] += step
        if np.abs(step).max() < 0.05:
            break
    report(kin, cal, pts, "before")
    old = {n: cal.joints[n].zero_ticks for n in ARM_JOINTS}
    for j, n in enumerate(ARM_JOINTS):
        cal.joints[n].zero_ticks = float(z[j])
    report(kin, cal, pts, "after ")
    print("zero_ticks change:", {n: round(z[j] - old[n], 1) for j, n in enumerate(ARM_JOINTS)})
    e = np.linalg.norm(errors(kin, z, signs, hold), axis=1) * 1000
    ok = e.max() <= PASS_MM
    print(f"HOLDOUT max {e.max():.1f} mm -> {'PASS' if ok else 'FAIL'} (threshold {PASS_MM} mm)")
    if ok and input("Save fitted zeros and mark arm joints validated? Type 'yes': ").strip() == "yes":
        backup = JOINT_CAL_PATH.with_suffix(f".bak-{time.strftime('%H%M%S')}.json")
        backup.write_text(JOINT_CAL_PATH.read_text())
        for n in ARM_JOINTS:
            cal.joints[n].validated = True
            cal.joints[n].note = f"zero fitted to {len(fitp)} tape points; holdout max {e.max():.1f} mm"
        cal.source = "fk-tape-fit"
        cal.save(JOINT_CAL_PATH)
        print(f"saved {JOINT_CAL_PATH} (previous kept at {backup})")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["collect", "add", "report", "fit"])
    ap.add_argument("cm", nargs="*", type=float, help="add: FWD_CM LEFT_CM UP_CM")
    a = ap.parse_args()
    if a.cmd == "collect":
        return collect()
    if a.cmd == "add":
        with FeetechBus(CFG["bus"]["port"], CFG["bus"]["baudrate"]) as bus:
            return add_point(bus, *a.cm)
    kin, cal, pts = kinematics(), load_joint_cal(), load_points()
    if not pts:
        sys.exit("no points yet; run collect")
    report(kin, cal, pts) if a.cmd == "report" else fit(kin, cal, pts)


if __name__ == "__main__":
    main()
