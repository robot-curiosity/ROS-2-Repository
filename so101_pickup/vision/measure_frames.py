#!/usr/bin/env python3
"""Measure the cube in frames from scripts/capture_burst.py; CSV on stdout. Runs in the vision container.

  DATA=~/so101-data/precision/day1 scripts/in_vision_container.sh measure_frames.py cal.json > frames.csv
      (cal.json must be inside DATA)
  scripts/table_calibration.py structure --frames frames.csv
  scripts/table_calibration.py evaluate  --trials frames.csv
  selftest: rendered cubes with a known 2 mm offset must come back as a 2 mm bias

The search region is placed from the reference position, so this measures refinement +
calibration, not the YOLO detector. A blank measurement means the frame gave no answer.
"""
import csv
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path[:0] = [str(Path(__file__).resolve().parents[1]), str(Path(__file__).resolve().parent)]
import roi_refine as rr  # noqa: E402
from so101_pickup import table_calib as tc  # noqa: E402
from so101_pickup.cube_geometry import NotACube, cube_from_corners  # noqa: E402

HEAD = ["placement", "captured_s", "true_x_mm", "true_y_mm", "true_yaw_deg", "meas_x_mm", "meas_y_mm", "meas_yaw_deg"]


def measure(cal, frame, x, y):
    u, v = cal.mm_to_pixel([[x, y]], 12.0)[0]
    side = float(np.linalg.norm(np.diff(cal.mm_to_pixel([[x - 12, y], [x + 12, y]], 24.0), axis=0)))
    q = rr.refine(frame, (u, v, u, v), side)
    if q is None:
        return None
    try:
        return cube_from_corners(cal, q, rr.CORNER_SIGMA_PX)
    except (NotACube, tc.CalibrationError):
        return None


def run(folder, cal, out):
    w, blank, n = csv.writer(out), 0, 0
    w.writerow(HEAD)
    for table in sorted(p for p in Path(folder).glob("*.csv") if p.read_text().startswith("image,")):
        for r in csv.DictReader(table.open()):
            img = cv2.imread(str(Path(folder) / r["image"]))
            if img is None or img.shape[:2] != (cal.intrinsics.height, cal.intrinsics.width):
                sys.exit(f"{r['image']}: missing, or not the size the camera was calibrated at")
            p = measure(cal, img, float(r["true_x_mm"]), float(r["true_y_mm"]))
            n, blank = n + 1, blank + (p is None)
            w.writerow([r[k] for k in HEAD[:5]] + (["", "", ""] if p is None else [p.xy_mm[0], p.xy_mm[1], p.yaw_deg]))
    print(f"{n} frames, {blank} without an answer", file=sys.stderr)


def selftest():
    import bench_refine as br
    folder, rng = Path("/tmp/m"), np.random.default_rng(0)
    folder.mkdir()
    cam = br.camera(1536, 864, 600)
    gx, gy = np.meshgrid([140, 200, 270, 330], [-95, 0, 95])
    fit, hold = np.c_[gx.ravel(), gy.ravel()].astype(float), np.array([[170, -50], [235, 45], [300, -45], [180, 60], [295, 60]], float)
    cal = tc.calibrate(cam.project(fit), fit, cam.project(hold), hold, cam.intr, "arm_base", "synthetic")
    for p, (x, y) in enumerate([(170, -60), (170, 60), (235, 0), (300, -60), (300, 60), (260, 30)]):
        with open(folder / f"p{p}.csv", "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["image", *HEAD[:5]])
            for i in range(20):
                patch, _, off, _ = br.render(cam, np.array([x + 2.0, y]), 20.0, "plain", rng)      # really 2 mm further out
                img = np.full((864, 1536, 3), (200, 205, 208), np.uint8)
                u, v = off.astype(int)
                img[v:v + patch.shape[0], u:u + patch.shape[1]] = patch
                cv2.imwrite(str(folder / f"p{p}_{i}.png"), img, [cv2.IMWRITE_PNG_COMPRESSION, 0])
                w.writerow([f"p{p}_{i}.png", f"p{p}", i * 0.01, x, y, 20.0])
    run(folder, cal, sys.stdout)


if __name__ == "__main__":
    if sys.argv[1] == "selftest":
        selftest()
    else:
        run("/data", tc.load(Path("/data") / sys.argv[1]), sys.stdout)
