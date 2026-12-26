"""How far off are measured cube poses, against independently measured reference poses?

The 1 mm / 5 degree targets come from the arm developer's simulation. They are preliminary
engineering targets, not validated physical requirements.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .cube_v1 import X_M, Y_ABS_M

TARGET_MM, TARGET_DEG = 1.0, 5.0
MIN_TRIALS, MIN_PER_REGION = 30, 2


@dataclass(frozen=True)
class Trial:
    true_xy: tuple[float, float]
    true_yaw: float
    meas_xy: tuple[float, float] | None     # None: vision gave no answer
    meas_yaw: float | None


def _stats(v):
    return {"n": len(v), "mean": float(np.mean(v)), "median": float(np.median(v)), "p95": float(np.percentile(v, 95)),
            "max": float(np.max(v))} if len(v) else None


def _wilson(k, n):
    z, p = 1.96, k / n
    c, h = p + z * z / (2 * n), z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n))
    return [max(0.0, (c - h) / (1 + z * z / n)), min(1.0, (c + h) / (1 + z * z / n))]


def _region(xy):
    fx = (xy[0] / 1000 - X_M[0]) / (X_M[1] - X_M[0])
    fy = (xy[1] / 1000 + Y_ABS_M) / (2 * Y_ABS_M)
    return f"{('near', 'middle', 'far')[min(2, max(0, int(fx * 3)))]}-{('right', 'centre', 'left')[min(2, max(0, int(fy * 3)))]}"


def evaluate(trials: list[Trial]) -> dict:
    if not trials:
        raise ValueError("no trials")
    seen = [t for t in trials if t.meas_xy is not None]
    d = np.array([np.subtract(t.meas_xy, t.true_xy) for t in seen], float).reshape(-1, 2)
    radial = np.hypot(d[:, 0], d[:, 1])
    yaw = [None if t.meas_yaw is None else abs((t.meas_yaw - t.true_yaw + 45) % 90 - 45) for t in seen]
    ok = sum(bool(r <= TARGET_MM and y is not None and y <= TARGET_DEG) for r, y in zip(radial, yaw))
    n, regions = len(trials), {}
    for t, r in zip(seen, radial):
        regions.setdefault(_region(t.true_xy), []).append(float(r))
    known = [y for y in yaw if y is not None]
    out = {"trials": n, "missed": n - len(seen), "radial_mm": _stats(radial), "yaw_deg": _stats(known), "yaw_unknown": len(seen) - len(known),
           "bias_mm": d.mean(0).tolist() if len(d) else None,           # shared offset: points at calibration
           "scatter_mm": float(np.sqrt(np.mean(np.sum((d - d.mean(0)) ** 2, 1)))) if len(d) else None,    # the rest: detection noise
           "within_target": {"count": ok, "of": n, "fraction": ok / n, "ci95": _wilson(ok, n)},
           "radial_mm_by_region": {k: _stats(v) for k, v in sorted(regions.items())},
           "target": f"{TARGET_MM} mm radial and {TARGET_DEG} deg together, for 95 % of trials (preliminary, simulation-derived)"}
    thin = 9 - sum(len(v) >= MIN_PER_REGION for v in regions.values())
    if out["within_target"]["fraction"] < 0.95:
        out["verdict"] = f"DOES NOT MEET the target: {ok} of {n} trials within it"
    elif n < MIN_TRIALS or thin:
        out["verdict"] = f"NOT SHOWN: need {MIN_TRIALS}+ trials (have {n}) and {MIN_PER_REGION}+ in each region ({thin} of 9 too thin)"
    else:
        out["verdict"] = f"MEETS the preliminary target in this data: {ok} of {n} trials"
    return out
