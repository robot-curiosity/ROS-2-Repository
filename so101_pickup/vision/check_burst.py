#!/usr/bin/env python3
"""End to end on RENDERED cubes: 5 frames -> refine + average -> cube.v1, and -> masks -> mask burst.
Synthetic: checks geometry and timing, says nothing about real accuracy."""
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

sys.path[:0] = [str(Path(__file__).resolve().parents[1]), str(Path(__file__).resolve().parent)]
import bench_refine as br  # noqa: E402
import roi_refine as rr  # noqa: E402
from so101_pickup import cube_v1, mask_v1, table_calib as tc  # noqa: E402
from so101_pickup.perception_pipeline import PerceptionPipeline, to_message  # noqa: E402
from so101_pickup.selection import Detection  # noqa: E402

cv2.setNumThreads(1)
CLOCK = cube_v1.ClockMap(100.0, 0.002)
out = {}
for w, h, z in ((640, 480, 400), (2304, 1296, 600)):
    cam, rng = br.camera(w, h, z), np.random.default_rng(5)
    gx, gy = np.meshgrid([140, 200, 270, 330], [-95, 0, 95])
    fit, hold = np.c_[gx.ravel(), gy.ravel()].astype(float), np.array([[170, -50], [235, 45], [300, -45], [180, 60], [295, 60]], float)
    cal = tc.calibrate(cam.project(fit), fit, cam.project(hold), hold, cam.intr, "arm_base", "synthetic")
    marks = {i: cam.project([m])[0].tolist() for i, m in enumerate(np.array([[120, -110], [120, 110], [340, -110], [340, 110]], float))}
    pipe = PerceptionPipeline(cal, marks)
    t = time.perf_counter()
    rect = mask_v1.Rectifier(cal, plane_mm=24.0)
    setup = 1000 * (time.perf_counter() - t)
    e1, e5, em, ew, tc_ms, tm_ms, why = [], [], [], [], [], [], []
    for _ in range(25):
        xy, yaw = rng.uniform([160, -75], [310, 75]), rng.uniform(0, 90)
        frames = []
        for _ in range(5):
            patch, _, off, side = br.render(cam, xy, yaw, "plain", rng)
            f = np.full((h, w, 3), (200, 205, 208), np.uint8)
            x, y = off.astype(int)
            a, b, c, d = max(0, x), max(0, y), min(w, x + patch.shape[1]), min(h, y + patch.shape[0])
            f[b:d, a:c] = patch[b - y:d - y, a - x:c - x]
            frames.append(f)
        c = cam.project([xy], z=12.0)[0]
        box = (*(c - 0.75 * side), *(c + 0.75 * side))
        det, now = Detection(*box, 0.8), 50.0
        times = [now - 0.015 - 0.01 * i for i in range(5)]
        t = time.perf_counter()
        shots = [(ti, None if (q := rr.refine(f, box, side)) is None else (q, rr.CORNER_SIGMA_PX)) for ti, f in zip(times, frames)]
        r5 = pipe.measure_burst(det, shots, marks)
        tc_ms.append(1000 * (time.perf_counter() - t))
        r1 = pipe.measure_burst(det, shots[:1], marks)
        if r5.target:
            msg = to_message(r5.target, "r", CLOCK, now, 0.01, allow_synthetic=True)
            assert cube_v1.admission_problem(msg, now + 100.01, cal.calibration_id) is None
            e5.append(np.hypot(r5.target.x_mm - xy[0], r5.target.y_mm - xy[1]))
        else:
            why.append(r5.reason)
        if r1.target:
            e1.append(np.hypot(r1.target.x_mm - xy[0], r1.target.y_mm - xy[1]))
        t = time.perf_counter()
        try:
            ms = [(ti, rect(m)) for ti, f in zip(times, frames) if (m := rr.instance_mask(f, box, top_only=True)) is not None]
            burst = mask_v1.make_burst(ms, "t", cal.calibration_id, now, CLOCK, 24.0, 0.01)
            tm_ms.append(1000 * (time.perf_counter() - t))
            assert mask_v1.admission_problem(burst, now + 100.01, "t", cal.calibration_id) is None
            rc = np.argwhere(burst.frames[0][1])
            em.append(np.hypot(107 + rc[:, 1].mean() - xy[0], rc[:, 0].mean() - 128 - xy[1]))
            ew.append(np.sqrt(len(rc)))
        except mask_v1.MaskRejected as exc:
            why.append("mask: " + str(exc))
    m = lambda v: None if not v else {"n": len(v), "median": round(float(np.median(v)), 2), "max": round(float(np.max(v)), 2)}  # noqa: E731
    out[f"{w}x{h} @{z}mm"] = {"one_frame_error_mm": m(e1), "five_frame_error_mm": m(e5), "mask_centre_error_mm": m(em),
                             "mask_sqrt_area_mm_true_24": m(ew), "five_frame_cube_ms": m(tc_ms), "five_frame_mask_ms": m(tm_ms),
                             "rectifier_setup_ms": round(setup), "of": 25, "refusals": why}
print("RESULT " + json.dumps(out, indent=1))
