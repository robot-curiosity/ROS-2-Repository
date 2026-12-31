#!/usr/bin/env python3
"""Camera -> arm-frame table calibration (homography). Requires a SECURED camera and arm.

  ~/robot-arm/.venv/bin/python scripts/calibrate_camera.py collect   # interactive
  ~/robot-arm/.venv/bin/python scripts/calibrate_camera.py fit
  ~/robot-arm/.venv/bin/python scripts/calibrate_camera.py check     # live: compare a new placement

collect: put THE DEMO OBJECT on a tape mark; the vision service must show a stable
selection; enter the mark's 'fwd_cm left_cm' (same convention as verify_fk.py), or
type 'arm' to use the hand-guided fingertip position over the object's centre (needs a
validated joint calibration). Every 3rd point is HOLDOUT and never used for fitting.
Aim for >= 9 points covering the whole workspace box. Re-run collect from scratch
(delete/rename camera_points.jsonl) whenever the camera, arm or table moves.
"""
import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from so101_pickup.camera_calib import build_calibration, load_camera_calibration  # noqa: E402
from so101_pickup.runtime import (CAL_DIR, CAMERA_CAL_PATH, CFG, IDS, SURFACE_PATH, fresh_stable_target,  # noqa: E402
                                  kinematics, load_joint_cal)
from so101_pickup.surface import load as load_surface  # noqa: E402

PTS = CAL_DIR / "camera_points.jsonl"
PAN_AXIS_X = 0.0388353


def plane_z():
    return load_surface(SURFACE_PATH).z_m + CFG["pickup"]["object_height_m"] / 2.0


def load_points():
    return [json.loads(x) for x in PTS.read_text().splitlines() if x.strip()] if PTS.exists() else []


def arm_xy():
    from so101_pickup.feetech import FeetechBus
    cal = load_joint_cal()
    if not all(cal.joints[n].validated for n in cal.joints):
        raise SystemExit("joint calibration not validated; use tape measurements instead")
    with FeetechBus(CFG["bus"]["port"], CFG["bus"]["baudrate"]) as bus:
        ticks = {n: bus.present_position(i) for n, i in IDS.items()}
    return kinematics().tcp_position(np.array(cal.ticks_to_q(ticks)))[:2]


def store(u, v, x, y, conf):
    n = len(load_points())
    rec = {"time": time.strftime("%H:%M:%S"), "px": [u, v], "xy_m": [x, y], "conf": conf,
           "role": "holdout" if n % 3 == 2 else "fit"}
    with open(PTS, "a") as fh:
        fh.write(json.dumps(rec) + "\n")
    print(f"  point {n} ({rec['role']}): px=({u:.0f},{v:.0f}) -> ({x:.3f},{y:.3f}) m")


def save_point(px, spot_cm, conf):
    store(*px, *map(float, load_surface(SURFACE_PATH).spot(spot_cm)), conf)


def collect():
    while True:
        s = input("Object on mark. Enter 'fwd_cm left_cm', 'arm', or blank to finish: ").strip()
        if not s:
            return
        st, why = fresh_stable_target()
        if st is None:
            print(f"  no fresh stable detection: {why}; point NOT saved")
            continue
        u, v = st["selection"]["center_px"]
        if s == "arm":
            x, y = arm_xy()
        else:
            try:
                f, l = map(float, s.split())
            except ValueError:
                print("  need two numbers")
                continue
            x, y = f / 100 + PAN_AXIS_X, l / 100
        store(u, v, x, y, st["selection"]["detection"]["conf"])


def fit():
    pts = load_points()
    fitp = [[*p["px"], *p["xy_m"]] for p in pts if p["role"] == "fit"]
    hold = [[*p["px"], *p["xy_m"]] for p in pts if p["role"] == "holdout"]
    if len(fitp) < 4:
        sys.exit(f"need >= 4 fit points (have {len(fitp)})")
    cal = load_surface(SURFACE_PATH).tag(build_calibration(fitp, hold, plane_z()))
    cal.save(CAMERA_CAL_PATH)
    print(f"fit RMS {cal.fit_rms_m*1000:.1f} mm, HOLDOUT RMS {cal.holdout_rms_m*1000:.1f} mm "
          f"(max {cal.holdout_max_m*1000:.1f} mm) -> validated={cal.validated}  notes={cal.notes}")
    print(f"saved {CAMERA_CAL_PATH}; the vision service reloads it automatically")


def check():
    cal = load_camera_calibration(CAMERA_CAL_PATH)
    if cal is None:
        sys.exit("no camera calibration")
    while True:
        s = input("Object on a NEW mark: 'fwd_cm left_cm' (blank to finish): ").strip()
        if not s:
            return
        st, why = fresh_stable_target()
        if st is None:
            print("  " + why)
            continue
        f, l = map(float, s.split())
        x, y, _ = cal.pixel_to_table(*st["selection"]["center_px"])
        err = np.hypot(x - (f / 100 + PAN_AXIS_X), y - l / 100) * 1000
        print(f"  predicted ({x:.3f},{y:.3f}) m, error {err:.1f} mm")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["collect", "fit", "check"])
    {"collect": collect, "fit": fit, "check": check}[ap.parse_args().cmd]()
