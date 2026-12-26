"""Pixel -> arm-base-frame mapping for ONE fixed camera and ONE horizontal plane.

A monocular box has no depth. We therefore only map pixels on a known plane
(z = plane_z_m in the arm base frame) with a homography fitted to measured
correspondences: (u, v) pixel  <->  (x, y) metres in the arm base frame.

Correspondences are collected by placing the demo object at N spots and recording
(a) the detector's box centre and (b) the object's (x, y) in the arm frame, measured
either by hand-guiding the calibrated arm TCP onto the object (torque off, FK) or
with a ruler from the base. Points are split into FIT and HOLDOUT; the calibration is
`validated` only if the held-out RMS error is below a threshold. Points used to fit
are never used to validate.

This mapping is valid ONLY while the camera, the arm base and the table do not move
relative to each other, and only for objects whose detected centre lies near
plane_z_m (collect correspondences with the same kind of object you will pick).
"""
from __future__ import annotations

import json
import time
from dataclasses import asdict, dataclass, field
from pathlib import Path

import numpy as np


def fit_homography(px: np.ndarray, xy: np.ndarray) -> np.ndarray:
    """Normalized DLT. px, xy: (N, 2) with N >= 4. Returns H with xy ~ H @ [u, v, 1]."""
    px, xy = np.asarray(px, float), np.asarray(xy, float)
    if len(px) < 4 or len(px) != len(xy):
        raise ValueError("need >= 4 matching points")

    def norm(p):
        c = p.mean(0)
        s = np.sqrt(2) / max(np.mean(np.linalg.norm(p - c, axis=1)), 1e-12)
        return np.array([[s, 0, -s * c[0]], [0, s, -s * c[1]], [0, 0, 1]])

    Tp, Tx = norm(px), norm(xy)
    a = (Tp @ np.c_[px, np.ones(len(px))].T).T
    b = (Tx @ np.c_[xy, np.ones(len(xy))].T).T
    rows = []
    for (u, v, _), (x, y, _) in zip(a, b):
        rows.append([-u, -v, -1, 0, 0, 0, x * u, x * v, x])
        rows.append([0, 0, 0, -u, -v, -1, y * u, y * v, y])
    _, _, vt = np.linalg.svd(np.array(rows))
    Hn = vt[-1].reshape(3, 3)
    H = np.linalg.inv(Tx) @ Hn @ Tp
    return H / H[2, 2]


def apply_homography(H: np.ndarray, u: float, v: float) -> tuple[float, float]:
    w = H @ np.array([u, v, 1.0])
    return float(w[0] / w[2]), float(w[1] / w[2])


@dataclass
class CameraCalibration:
    H: list
    plane_z_m: float
    fit_points: list            # [[u, v, x, y], ...]
    holdout_points: list
    fit_rms_m: float
    holdout_rms_m: float
    holdout_max_m: float
    validated: bool
    threshold_m: float
    created: str
    notes: list = field(default_factory=list)

    def pixel_to_table(self, u: float, v: float) -> tuple[float, float, float]:
        x, y = apply_homography(np.array(self.H), u, v)
        return x, y, self.plane_z_m

    def save(self, path) -> None:
        Path(path).write_text(json.dumps(asdict(self), indent=1))


def _errors(H, pts) -> np.ndarray:
    return np.array([np.hypot(*(np.subtract(apply_homography(H, u, v), (x, y)))) for u, v, x, y in pts])


def build_calibration(fit_points, holdout_points, plane_z_m: float,
                      threshold_m: float = 0.010, min_fit: int = 6, min_holdout: int = 3) -> CameraCalibration:
    notes = []
    if len(fit_points) < min_fit:
        notes.append(f"only {len(fit_points)} fit points (< {min_fit})")
    if len(holdout_points) < min_holdout:
        notes.append(f"only {len(holdout_points)} holdout points (< {min_holdout})")
    fp = np.asarray(fit_points, float)
    H = fit_homography(fp[:, :2], fp[:, 2:4])
    fe = _errors(H, fit_points)
    he = _errors(H, holdout_points) if holdout_points else np.array([np.inf])
    validated = not notes and float(np.sqrt(np.mean(he**2))) <= threshold_m
    if not validated and not notes:
        notes.append(f"holdout RMS {np.sqrt(np.mean(he**2))*1000:.1f} mm > {threshold_m*1000:.0f} mm")
    return CameraCalibration(H.tolist(), plane_z_m, [list(map(float, p)) for p in fit_points],
                             [list(map(float, p)) for p in holdout_points], float(np.sqrt(np.mean(fe**2))),
                             float(np.sqrt(np.mean(he**2))), float(he.max()), bool(validated), threshold_m,
                             time.strftime("%Y-%m-%dT%H:%M:%S%z"), notes)


def load_camera_calibration(path) -> CameraCalibration | None:
    p = Path(path)
    if not p.exists():
        return None
    return CameraCalibration(**json.loads(p.read_text()))
