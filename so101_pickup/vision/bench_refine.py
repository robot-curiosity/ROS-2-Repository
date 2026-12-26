#!/usr/bin/env python3
"""Compare ROI refinement methods on RENDERED cubes with known pose. Synthetic: no real accuracy claim.
Usage (in the vision container): bench_refine.py [renders per condition] [setup 0|1|2]"""
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

sys.path[:0] = [str(Path(__file__).resolve().parents[1]), str(Path(__file__).resolve().parent)]
import roi_refine as rr  # noqa: E402
from so101_pickup import table_calib as tc  # noqa: E402
from so101_pickup.cube_geometry import NotACube, cube_from_corners  # noqa: E402
from tests.synth_cam import SynthCam  # noqa: E402

cv2.setNumThreads(1)
SS = 4          # supersampling for anti-aliased edges


def camera(width, height, z_mm):
    f = width / (2 * np.tan(np.radians(33)))        # IMX708 standard lens, about 66 deg horizontal
    k = tc.Intrinsics(f, f, width / 2 + 3, height / 2 - 2, 0.02, -0.03, 0.0005, -0.0003, width, height)
    return SynthCam(centre=(235.0, 0.0, float(z_mm)), tilt_deg=(3.0, -2.0), yaw_deg=90.0, intr=k)


def render(cam, xy, yaw, cond, rng):
    """Only the area around the cube is rendered; returns (patch, background patch, offset, side px)."""
    k, mm = cam.intr, cam.C[2] / cam.intr.fx
    side = 24 / (cam.C[2] - 24) * k.fx
    c0 = cam.project(np.array(xy), z=12.0)[0]
    r = int(2.2 * side)
    off = np.floor(c0 - r)
    n = 2 * r + 1
    yy, xx = np.mgrid[:n * SS, :n * SS].astype(np.float32)
    base = np.array([200, 205, 208], np.float32) if cond != "wood" else np.array([110, 150, 185], np.float32)
    img = np.ones((n * SS, n * SS, 3), np.float32) * base
    if cond == "wood":
        img += (14 * np.sin((xx + 0.2 * yy) / SS * mm / 2.5 + 3 * np.sin(yy / SS * mm / 40)))[..., None]
    background = img.copy()
    a = np.radians(yaw)
    R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    sq = np.array([[1, 1], [-1, 1], [-1, -1], [1, -1]]) * 12.0 @ R.T + xy

    def poly(p3, colour, alpha=1.0):
        t = np.linspace(0, 1, 8, endpoint=False)[:, None]
        pts = np.concatenate([p3[i] + t * (p3[(i + 1) % len(p3)] - p3[i]) for i in range(len(p3))])
        px = np.concatenate([cam.project(q[:2], z=q[2]) for q in pts])
        px = (px - off + 0.5) * SS - 0.5
        m = np.zeros(img.shape[:2], np.uint8)
        cv2.fillPoly(m, [np.round(px * 16).astype(np.int32)], 255, cv2.LINE_8, 4)
        w = (m[..., None] / 255.0) * alpha
        img[:] = img * (1 - w) + np.array(colour, np.float32) * w

    if cond == "shadow":
        s = sq + np.array([9.0, 7.0])
        hull = cv2.convexHull(np.concatenate([sq, s]).astype(np.float32)).reshape(-1, 2)
        poly(np.c_[hull, np.zeros(len(hull))], (40, 40, 40), 0.55)
    col = np.array([60, 60, 190] if cond != "low_contrast" else [172, 178, 186], np.float32)
    light = np.array([0.6, 0.35])
    faces = []
    for i in range(4):
        p, q = sq[i], sq[(i + 1) % 4]
        nrm = (p + q) / 2 - xy
        nrm = nrm / np.linalg.norm(nrm)
        if nrm @ (cam.C[:2] - (p + q) / 2) > 0:         # side faces the camera
            faces.append((np.array([[*p, 0], [*q, 0], [*q, 24], [*p, 24]]), col * (0.62 + 0.18 * (nrm @ light))))
    for f in faces:
        poly(*f)
    poly(np.c_[sq, np.full(4, 24.0)], col)

    def finish(x, gain):
        x = cv2.resize(x, (n, n), interpolation=cv2.INTER_AREA)
        x = cv2.GaussianBlur(x, (0, 0), 0.7)
        if cond == "gradient":
            x = x * np.linspace(0.65, 1.1, n, dtype=np.float32)[None, :, None]
        return np.clip(x * gain + rng.normal(0, 6 if cond == "noisy" else 2.5, x.shape), 0, 255).astype(np.uint8)
    return finish(img, 1.0), finish(background, 0.95), off, side       # reference taken in 5 % darker light


SETUPS = (("640x480 @600mm", 640, 480, 600), ("640x480 @400mm", 640, 480, 400), ("2304x1296 @600mm", 2304, 1296, 600))


def main(n, setups):
    out = {}
    for label, w, h, z in setups:
        cam, rng = camera(w, h, z), np.random.default_rng(1)
        gx, gy = np.meshgrid([140, 200, 270, 330], [-95, 0, 95])
        fit = np.c_[gx.ravel(), gy.ravel()].astype(float)
        hold = np.array([[170, -50], [235, 45], [300, -45], [180, 60], [295, 60]], float)
        cal = tc.calibrate(cam.project(fit) + rng.normal(0, 0.2, (12, 2)), fit, cam.project(hold) + rng.normal(0, 0.2, (5, 2)),
                           hold, cam.intr, "arm_base", "synthetic")
        assert cal.valid, cal.problems
        for cond in ("plain", "noisy", "gradient", "shadow", "wood", "low_contrast"):
            rec = {m: {"xy": [], "yaw": [], "in95": [], "ms": [], "none": 0, "rejected": 0} for m in rr.METHODS}
            for _ in range(n):
                xy, yaw = rng.uniform([145, -90], [325, 90]), rng.uniform(0, 90)
                patch, bg, off, side = render(cam, xy, yaw, cond, rng)
                c = cam.project(xy, z=12.0)[0] - off + rng.normal(0, 0.08 * side, 2)     # imperfect detector box
                for m, f in rr.METHODS.items():
                    t0 = time.perf_counter()
                    q = rr.refine(patch, (*(c - side / 2), *(c + side / 2)), side, bg, f)
                    rec[m]["ms"].append(1000 * (time.perf_counter() - t0))
                    if q is None:
                        rec[m]["none"] += 1
                        continue
                    try:
                        p = cube_from_corners(cal, q + off, rr.CORNER_SIGMA_PX)
                    except (NotACube, tc.CalibrationError):
                        rec[m]["rejected"] += 1
                        continue
                    e = np.array(p.xy_mm) - xy
                    rec[m]["in95"].append(float(e @ np.linalg.solve(np.array(p.cov_mm2), e)) <= 5.991)
                    rec[m]["xy"].append(float(np.hypot(*(np.array(p.xy_mm) - xy))))
                    rec[m]["yaw"].append(float(abs((p.yaw_deg - yaw + 45) % 90 - 45)))
            for m, r in rec.items():
                both = sum(a <= 1 and b <= 5 for a, b in zip(r["xy"], r["yaw"]))
                pc = lambda v, q: round(float(np.percentile(v, q)), 2) if v else None  # noqa: E731
                out[f"{label} | {cond} | {m}"] = {"n": n, "answered": len(r["xy"]), "no_result": r["none"], "size_check_rejected": r["rejected"],
                                                  "xy_mm_median": pc(r["xy"], 50), "xy_mm_p95": pc(r["xy"], 95), "yaw_deg_median": pc(r["yaw"], 50),
                                                  "yaw_deg_p95": pc(r["yaw"], 95), "within_1mm_and_5deg_pct_of_all": round(100 * both / n, 1),
                                                  "truth_in_95pct_region_pct": round(100 * float(np.mean(r["in95"])), 0) if r["in95"] else None,
                                                  "ms_median": round(float(np.median(r["ms"])), 2)}
    print(json.dumps(out, indent=1))


if __name__ == "__main__":
    main(int(sys.argv[1]) if len(sys.argv) > 1 else 40, [SETUPS[int(sys.argv[2])]] if len(sys.argv) > 2 else SETUPS)
