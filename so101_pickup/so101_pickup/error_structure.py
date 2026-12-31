"""Split localization error into bias, position-dependent error, frame noise and its correlation.

Input: many frames of each of several known placements, the object untouched within a placement.
  measured - true = bias (same everywhere) + placement error (fixed per spot) + frame noise
Averaging frames only reduces the last part, and less so when neighbouring frames err alike.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

MIN_PLACEMENTS, MIN_FRAMES = 6, 20


@dataclass(frozen=True)
class Sample:
    placement: str
    captured_s: float
    true_xy: tuple[float, float]
    meas_xy: tuple[float, float]


def _correlation(series: list[np.ndarray]) -> float:
    """Lag-1 correlation of consecutive frames, corrected for removing each placement's own mean."""
    num = sum(float((e[1:] * e[:-1]).sum()) for e in series)
    den = sum(float((e[1:] ** 2).sum() + (e[:-1] ** 2).sum()) / 2 for e in series)
    n = float(np.mean([len(e) for e in series]))
    r = num / den if den > 0 else 0.0
    return float(np.clip(r + (1 + 3 * r) / n, -1, 1))      # first-order small-sample bias correction


def analyse(samples: list[Sample]) -> dict:
    groups: dict[str, list[Sample]] = {}
    for s in samples:
        groups.setdefault(s.placement, []).append(s)
    if len(groups) < MIN_PLACEMENTS or min(map(len, groups.values())) < MIN_FRAMES:
        raise ValueError(f"need at least {MIN_PLACEMENTS} placements with at least {MIN_FRAMES} frames each")
    truth, means, inner = [], [], []
    for g in groups.values():
        g.sort(key=lambda s: s.captured_s)
        e = np.array([np.subtract(s.meas_xy, s.true_xy) for s in g], float)
        truth.append(g[0].true_xy)
        means.append(e.mean(0))
        inner.append(e - e.mean(0))
    truth, means, P = np.array(truth, float), np.array(means), len(groups)
    n = np.array([len(e) for e in inner])
    rho = _correlation(inner)
    r = max(rho, 0.0)
    eff = 1 + 2 * sum((1 - k / n.mean()) * r**k for k in range(1, int(n.mean())))       # variance inflation of a mean
    var = sum(float((e**2).sum()) for e in inner) / 2 / float(np.sum(n - eff).clip(1))    # per axis
    bias = means.mean(0)
    between = float(((means - bias) ** 2).sum()) / 2 / (P - 1)
    spot = max(0.0, between - var * eff / float(n.mean()))
    half = 2.57 / math.sqrt(P) * np.sqrt(((means - bias) ** 2).sum(0) / (P - 1))          # t(5 dof), conservative
    # Offset + rotation + uniform scale: the shapes a wrong camera-to-base registration produces.
    c = truth - truth.mean(0)
    A = np.zeros((2 * P, 4))
    A[0::2] = np.c_[np.ones(P), np.zeros(P), c[:, 0], -c[:, 1]]
    A[1::2] = np.c_[np.zeros(P), np.ones(P), c[:, 1], c[:, 0]]
    fit = np.linalg.lstsq(A, means.ravel(), rcond=None)[0]
    left = means.ravel() - A @ fit
    k5 = sum(r ** abs(i - j) for i in range(5) for j in range(5)) / 25
    fixed = float(bias @ bias) + 2 * spot
    rms = {f: math.sqrt(fixed + 2 * var * g) for f, g in (("one_frame", 1.0), ("five_frames", k5), ("unlimited_frames", 0.0))}
    parts = {"systematic bias (recalibrate; averaging cannot help)": float(bias @ bias),
             "position-dependent error (check the pattern, lens calibration and object height)": 2 * spot,
             "random frame noise (averaging helps)" if r < 0.7 else "correlated frame noise (averaging helps little)": 2 * var}
    return {"placements": P, "frames": int(n.sum()),
            "bias": {"mm": bias.tolist(), "magnitude_mm": float(np.hypot(*bias)), "ci95_half_width_mm": half.tolist(),
                     "significant": bool((np.abs(bias) > half).any())},
            "placement_sigma_mm": math.sqrt(spot), "random_sigma_mm": math.sqrt(var), "frame_correlation": rho,
            "five_frame_random_reduction": math.sqrt(k5), "predicted_rms_mm": rms,
            "pattern": {"offset_mm": fit[:2].tolist(), "scale_pct": 100 * float(fit[2]), "rotation_deg": math.degrees(float(fit[3])),
                        "residual_rms_mm": float(np.sqrt(np.mean(left**2)))},
            "dominant": max(parts, key=parts.get)}
