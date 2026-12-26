#!/usr/bin/env python3
"""Fit and judge the table calibration from files. No camera and no servo access.

  fit       --intrinsics intr.json --points points.csv --out cal.json --source physical
            points.csv: role,u,v,x_mm,y_mm   role = fit | check   (>= 8 fit, >= 4 check)
            x/y in the arm_base frame of VISION_INTERFACE.md: +X forward, +Y left, table z = 0
  moved     --cal cal.json --reference marks.json --seen marks.json     exit 0 only if OK
  evaluate  --trials trials.csv
            true_x_mm,true_y_mm,true_yaw_deg,meas_x_mm,meas_y_mm,meas_yaw_deg  (blank = no answer)
  structure --frames frames.csv       bias vs random error vs frame-to-frame correlation
            placement,captured_s,true_x_mm,true_y_mm,meas_x_mm,meas_y_mm
            6+ placements spread over the table, 20+ frames each, cube untouched within a placement

Intrinsics and marks JSON come from vision/calib_tools.py.
"""
import argparse
import csv
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from so101_pickup import table_calib as tc  # noqa: E402
from so101_pickup.error_structure import Sample, analyse  # noqa: E402
from so101_pickup.localization_eval import Trial, evaluate  # noqa: E402


def fit(a):
    k = json.loads(a.intrinsics.read_text())
    if not k.get("valid"):
        sys.exit(f"intrinsics are not valid: {k.get('problems')}")
    rows = list(csv.DictReader(a.points.open()))
    pts = {role: [[float(r[c]) for c in ("u", "v", "x_mm", "y_mm")] for r in rows if r["role"] == role] for role in ("fit", "check")}
    if len(pts["fit"]) + len(pts["check"]) != len(rows):
        sys.exit("role must be 'fit' or 'check' on every line")
    f, c = ([[p[:2] for p in pts[r]], [p[2:] for p in pts[r]]] for r in ("fit", "check"))
    cal = tc.calibrate(*f, *c, tc.Intrinsics(**k["intrinsics"]), "arm_base", a.source)
    for name, res in (("fit", cal.fit_residuals_mm), ("check", cal.holdout_residuals_mm)):
        print(f"{name:5s} residuals mm: " + " ".join(f"{i}:{r:.2f}" for i, r in enumerate(res)))
    print(f"fit RMS {cal.fit_rms_mm:.2f} mm, independent check RMS {cal.holdout_rms_mm:.2f} mm, camera at "
          f"{[round(v) for v in cal.camera_position_mm]} mm (compare with a tape measure)")
    if not cal.valid:
        sys.exit("INVALID, not saved:\n  " + "\n  ".join(cal.problems))
    cal.save(a.out)
    print(f"VALID, saved {a.out}\ncalibration_id {cal.calibration_id}  (give this to the receiver)")


def moved(a):
    ref, seen = ({int(k): v for k, v in json.loads(p.read_text()).items()} for p in (a.reference, a.seen))
    r = tc.check_displacement(tc.load(a.cal, allow_synthetic=True), ref, seen)
    print(f"{r.status}: {r.detail} {r.bad_marks or ''}")
    sys.exit(0 if r.usable else 1)


def evaluate_cmd(a):
    trials = []
    for r in csv.DictReader(a.trials.open()):
        m = [float(r[c]) if r[c].strip() else None for c in ("meas_x_mm", "meas_y_mm", "meas_yaw_deg")]
        trials.append(Trial((float(r["true_x_mm"]), float(r["true_y_mm"])), float(r["true_yaw_deg"]),
                            None if None in m[:2] else (m[0], m[1]), m[2]))
    print(json.dumps(evaluate(trials), indent=1))


def structure(a):
    rows = [r for r in csv.DictReader(a.frames.open()) if r["meas_x_mm"].strip()]
    print(json.dumps(analyse([Sample(r["placement"], float(r["captured_s"]), (float(r["true_x_mm"]), float(r["true_y_mm"])),
                                     (float(r["meas_x_mm"]), float(r["meas_y_mm"]))) for r in rows]), indent=1))


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(required=True)
    p = sub.add_parser("fit")
    for n in ("--intrinsics", "--points", "--out"):
        p.add_argument(n, type=Path, required=True)
    p.add_argument("--source", choices=["physical", "synthetic"], required=True)
    p.set_defaults(f=fit)
    p = sub.add_parser("moved")
    for n in ("--cal", "--reference", "--seen"):
        p.add_argument(n, type=Path, required=True)
    p.set_defaults(f=moved)
    p = sub.add_parser("evaluate")
    p.add_argument("--trials", type=Path, required=True)
    p.set_defaults(f=evaluate_cmd)
    p = sub.add_parser("structure")
    p.add_argument("--frames", type=Path, required=True)
    p.set_defaults(f=structure)
    a = ap.parse_args()
    a.f(a)
