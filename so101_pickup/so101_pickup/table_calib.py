"""Pixel -> millimetre calibration for ONE fixed camera over ONE flat table (numpy only).

Chain:  raw pixel -> lens undistortion -> homography -> (x, y) mm on the plane z = 0 of a
NAMED table frame -> optional parallax correction for a point at a known height.

Compared with the older camera_calib.py (kept unchanged, still used by the 2026-12-06
scripts), this adds lens distortion, per-point residuals, layout/mirror/outlier rejection,
uncertainty, camera-displacement checks, and tamper-evident files.

The table frame must be right-handed with z pointing UP at the camera. How that frame
relates to any arm controller is not decided here; see target_interface.py.
"""
from __future__ import annotations

import hashlib
import json
import math
import time
from dataclasses import asdict, dataclass, field
from pathlib import Path

import numpy as np

from .camera_calib import fit_homography

SCHEMA = "so101.table_calibration/1"
MIN_FIT, MIN_HOLDOUT = 8, 4
MAX_HOLDOUT_RMS_MM, MAX_HOLDOUT_MM, MAX_FIT_MM = 3.0, 6.0, 5.0
MIN_SEPARATION_MM = 10.0        # a validation point closer than this to a fit point is not independent
MIN_AREA_FRACTION = 0.03        # fit-point hull area / image area
MIN_COMPACTNESS = 0.2           # hull area / longest extent squared: 0 = line, 0.5 = square
MIN_HOLDOUT_COVER = 0.25        # validation hull area / fit hull area
MOVE_LIMIT_MM = 3.0             # camera displacement that blocks use
MIN_MARKS = 4


class CalibrationError(Exception):
    pass


@dataclass(frozen=True)
class Intrinsics:
    fx: float
    fy: float
    cx: float
    cy: float
    k1: float
    k2: float
    p1: float
    p2: float
    width: int
    height: int


@dataclass(frozen=True)
class Estimate:
    xy_mm: tuple[float, float]
    cov_mm2: list           # 2x2
    radius95_mm: float      # semi-major axis of the 95 % region
    cov_shared_mm2: list    # the part of cov_mm2 common to every frame: averaging cannot reduce it


@dataclass(frozen=True)
class Displacement:
    status: str             # OK | CAMERA_MOVED | MARK_DISAGREES | UNKNOWN
    max_shift_mm: float | None
    bad_marks: list
    detail: str

    @property
    def usable(self) -> bool:
        return self.status == "OK"


def undistort_px(px, k: Intrinsics) -> np.ndarray:
    """Raw pixels -> ideal pinhole pixels (fixed-point inversion of the Brown model)."""
    px = np.asarray(px, float).reshape(-1, 2)
    xd, yd = (px[:, 0] - k.cx) / k.fx, (px[:, 1] - k.cy) / k.fy
    x, y = xd.copy(), yd.copy()
    for _ in range(50):
        r2 = x * x + y * y
        rad = 1 + k.k1 * r2 + k.k2 * r2 * r2
        x0, y0 = x, y
        x = (xd - 2 * k.p1 * x0 * y0 - k.p2 * (r2 + 2 * x0 * x0)) / rad
        y = (yd - k.p1 * (r2 + 2 * y0 * y0) - 2 * k.p2 * x0 * y0) / rad
        if len(x) and max(abs(x - x0).max(), abs(y - y0).max()) < 1e-11:
            break
    return np.c_[k.fx * x + k.cx, k.fy * y + k.cy]


def _apply(H, p):
    w = np.c_[p, np.ones(len(p))] @ H.T
    return w[:, :2] / w[:, 2:]


def _jac_px(H, p):
    """d(x, y)/d(u, v) at one undistorted pixel."""
    w = H @ np.array([p[0], p[1], 1.0])
    return (H[:2, :2] - np.outer(w[:2] / w[2], H[2, :2])) / w[2]


def _jac_h(H, p):
    """d(x, y)/d(first 8 entries of H), with H[2,2] = 1."""
    u, v = p
    w = H @ np.array([u, v, 1.0])
    x, y = w[:2] / w[2]
    return np.array([[u, v, 1, 0, 0, 0, -u * x, -v * x], [0, 0, 0, u, v, 1, -u * y, -v * y]]) / w[2]


def _hull(p) -> np.ndarray:
    pts = sorted(map(tuple, np.asarray(p, float)))

    def half(seq):
        out = []
        for q in seq:
            while len(out) > 1 and ((out[-1][0] - out[-2][0]) * (q[1] - out[-2][1])
                                    - (out[-1][1] - out[-2][1]) * (q[0] - out[-2][0])) <= 0:
                out.pop()
            out.append(q)
        return out[:-1]
    return np.array(half(pts) + half(pts[::-1]))


def _area(h) -> float:
    return 0.0 if len(h) < 3 else 0.5 * abs(float(np.dot(h[:, 0], np.roll(h[:, 1], -1))
                                                  - np.dot(h[:, 1], np.roll(h[:, 0], -1))))


def _outside_distance(hull, p) -> float:
    """How far p lies outside a counter-clockwise convex polygon (<= 0 inside)."""
    e = np.roll(hull, -1, axis=0) - hull
    n = np.c_[e[:, 1], -e[:, 0]] / np.linalg.norm(e, axis=1)[:, None]
    return float(np.max(np.sum(n * (np.asarray(p) - hull), axis=1)))


def _camera_position(H, k: Intrinsics) -> np.ndarray | None:
    """Camera centre in the table frame, from the plane homography and the intrinsics."""
    K = np.array([[k.fx, 0, k.cx], [0, k.fy, k.cy], [0, 0, 1]])
    B = np.linalg.inv(K) @ np.linalg.inv(H)
    B /= (np.linalg.norm(B[:, 0]) + np.linalg.norm(B[:, 1])) / 2
    if B[2, 2] < 0:
        B = -B
    u, _, vt = np.linalg.svd(np.c_[B[:, 0], B[:, 1], np.cross(B[:, 0], B[:, 1])])
    R = u @ np.diag([1, 1, np.linalg.det(u @ vt)]) @ vt
    return -R.T @ B[:, 2]


@dataclass
class TableCalibration:
    H: list
    intrinsics: Intrinsics
    frame: str
    source: str                     # "physical" | "synthetic"
    valid: bool
    problems: list
    fit_residuals_mm: list
    holdout_residuals_mm: list
    fit_rms_mm: float
    holdout_rms_mm: float
    h_cov: list                     # 8x8, already scaled to the observed error
    fit_hull_mm: list
    camera_position_mm: list
    created: str
    schema: str = SCHEMA
    notes: list = field(default_factory=list)

    @property
    def calibration_id(self) -> str:
        return _digest(asdict(self))[:16]

    def _undistorted(self, u, v):
        k = self.intrinsics
        if not self.valid:
            raise CalibrationError("calibration is invalid: " + "; ".join(self.problems))
        if not (math.isfinite(u) and math.isfinite(v) and 0 <= u < k.width and 0 <= v < k.height):
            raise CalibrationError(f"pixel ({u}, {v}) is outside the image")
        return undistort_px([[u, v]], k)[0]

    def pixel_to_mm(self, u: float, v: float, sigma_px: float = 1.0, height_mm: float = 0.0,
                    height_sigma_mm: float = 0.0, margin_mm: float = 10.0) -> Estimate:
        """Position under a pixel, for a point `height_mm` above the table, with covariance."""
        p = self._undistorted(u, v)
        H, C = np.array(self.H), np.array(self.camera_position_mm)
        if not 0 <= height_mm < 0.5 * C[2]:
            raise CalibrationError(f"height {height_mm} mm is not between the table and the camera")
        plane = _apply(H, p[None])[0]
        s = 1 - height_mm / C[2]
        xy = C[:2] + (plane - C[:2]) * s
        if _outside_distance(np.array(self.fit_hull_mm), xy) > margin_mm:
            raise CalibrationError(f"({xy[0]:.0f}, {xy[1]:.0f}) mm is outside the calibrated area")
        Jp, Jh = _jac_px(H, p), _jac_h(H, p)
        Jz = -(plane - C[:2]) / C[2]
        shared = s * s * Jh @ np.array(self.h_cov) @ Jh.T + height_sigma_mm**2 * np.outer(Jz, Jz)
        shared = (shared + shared.T) / 2
        cov = shared + (s * sigma_px) ** 2 * Jp @ Jp.T
        cov = (cov + cov.T) / 2
        return Estimate((float(xy[0]), float(xy[1])), cov.tolist(),
                        float(math.sqrt(5.991 * np.linalg.eigvalsh(cov)[-1])), shared.tolist())

    def mm_to_pixel(self, xy_mm, height_mm: float = 0.0) -> np.ndarray:
        """Raw (distorted) pixels of points at one height: the inverse of pixel_to_mm."""
        if not self.valid:
            raise CalibrationError("calibration is invalid: " + "; ".join(self.problems))
        k, C = self.intrinsics, np.array(self.camera_position_mm)
        plane = C[:2] + (np.asarray(xy_mm, float).reshape(-1, 2) - C[:2]) / (1 - height_mm / C[2])
        p = _apply(np.linalg.inv(np.array(self.H)), plane)
        x, y = (p[:, 0] - k.cx) / k.fx, (p[:, 1] - k.cy) / k.fy
        r2 = x * x + y * y
        rad = 1 + k.k1 * r2 + k.k2 * r2 * r2
        return np.c_[k.fx * (x * rad + 2 * k.p1 * x * y + k.p2 * (r2 + 2 * x * x)) + k.cx,
                     k.fy * (y * rad + k.p1 * (r2 + 2 * y * y) + 2 * k.p2 * x * y) + k.cy]

    def save(self, path) -> None:
        d = asdict(self)
        with open(path, "x") as f:          # never overwrite a previous calibration
            json.dump({**d, "sha256": _digest(d)}, f, indent=1)


def _digest(d: dict) -> str:
    return hashlib.sha256(json.dumps(d, sort_keys=True).encode()).hexdigest()


def load(path, allow_synthetic: bool = False) -> TableCalibration:
    d = json.loads(Path(path).read_text())
    if d.get("schema") != SCHEMA:
        raise CalibrationError(f"unsupported calibration schema {d.get('schema')!r}")
    if d.pop("sha256", None) != _digest(d):
        raise CalibrationError("checksum mismatch: file was edited or damaged")
    if d["source"] != "physical" and not allow_synthetic:
        raise CalibrationError("synthetic calibration refused")
    return TableCalibration(**{**d, "intrinsics": Intrinsics(**d["intrinsics"])})


def _refine(px, xy, H):
    """Gauss-Newton on millimetre residuals; returns H and the normal matrix."""
    for _ in range(10):
        J = np.concatenate([_jac_h(H, p) for p in px])
        r = (xy - _apply(H, px)).ravel()
        step = np.linalg.lstsq(J, r, rcond=None)[0]
        H = H + np.append(step, 0).reshape(3, 3)
    return H


def calibrate(fit_px, fit_mm, holdout_px, holdout_mm, intrinsics: Intrinsics, frame: str, source: str
              ) -> TableCalibration:
    """Fit on one set of measured points, judge on another. Always returns the residuals;
    `valid` is True only if every check passed, and an invalid result cannot convert pixels."""
    fp, fm, hp, hm = (np.asarray(a, float).reshape(-1, 2) for a in (fit_px, fit_mm, holdout_px, holdout_mm))
    if source not in ("physical", "synthetic") or not frame:
        raise CalibrationError("source must be 'physical' or 'synthetic' and frame must be named")
    if len(fp) != len(fm) or len(hp) != len(hm) or len(fp) < 4 or len(hp) < 1:
        raise CalibrationError("need matching pixel/mm lists with >= 4 fit and >= 1 validation points")
    if not all(np.isfinite(a).all() for a in (fp, fm, hp, hm)):
        raise CalibrationError("non-finite input")
    problems = []
    if len(fp) < MIN_FIT:
        problems.append(f"only {len(fp)} fit points (need {MIN_FIT})")
    if len(hp) < MIN_HOLDOUT:
        problems.append(f"only {len(hp)} validation points (need {MIN_HOLDOUT})")
    gap = np.linalg.norm(hm[:, None] - fm[None], axis=2).min(axis=1)
    if gap.min() < MIN_SEPARATION_MM:
        problems.append(f"validation point {int(gap.argmin())} is not independent (within {gap.min():.1f} mm of a fit point)")

    up, uh = undistort_px(fp, intrinsics), undistort_px(hp, intrinsics)
    area = _area(_hull(up)) / (intrinsics.width * intrinsics.height)
    hull = _hull(fm)
    extent = np.linalg.norm(fm[:, None] - fm[None], axis=2).max()
    if area < MIN_AREA_FRACTION or _area(hull) < MIN_COMPACTNESS * extent**2:
        problems.append(f"fit points are too poorly spread ({area:.1%} of the image, shape {_area(hull) / max(extent, 1e-9)**2:.2f}); "
                        f"need {MIN_AREA_FRACTION:.0%} and {MIN_COMPACTNESS}")
    elif _area(_hull(hm)) < MIN_HOLDOUT_COVER * _area(hull):
        problems.append("validation points cover too little of the calibrated area")

    try:
        H = _refine(up, fm, fit_homography(up, fm))
        fr = np.linalg.norm(_apply(H, up) - fm, axis=1)
        hr = np.linalg.norm(_apply(H, uh) - hm, axis=1)
        if not (np.isfinite(H).all() and np.isfinite(fr).all() and np.isfinite(hr).all()):
            raise np.linalg.LinAlgError("non-finite solution")
        cam = _camera_position(H, intrinsics)
        J = np.concatenate([_jac_h(H, p) for p in up])
        # Error level: pooled from fit residuals (2N-8 dof) and the independent validation points.
        var = (np.sum(fr**2) + np.sum(hr**2)) / max(2 * len(fr) - 8 + 2 * len(hr), 1)
        h_cov = var * np.linalg.pinv(J.T @ J, rcond=1e-18)
    except np.linalg.LinAlgError as exc:
        # Degenerate layout (e.g. all points on a line): report it, never guess.
        nan = [float("inf")]
        return TableCalibration(np.eye(3).tolist(), intrinsics, frame, source, False,
                                problems + [f"no unique solution: {exc}"], nan * len(fp), nan * len(hp),
                                math.inf, math.inf, np.zeros((8, 8)).tolist(), hull.tolist(), [0.0, 0.0, 0.0], _now())

    if fr.max() > MAX_FIT_MM:
        # A bad point drags the fit, so name the one whose removal helps most, not the largest residual.
        def rms_without(i):
            keep = np.arange(len(up)) != i
            return np.linalg.norm(_apply(_refine(up[keep], fm[keep], fit_homography(up[keep], fm[keep])), up[keep])
                                  - fm[keep], axis=1).mean()
        worst = min(range(len(up)), key=rms_without) if len(up) > 5 else int(fr.argmax())
        problems.append(f"fit residual {fr.max():.1f} mm > {MAX_FIT_MM} mm; re-measure fit point {worst} first")
    hrms = float(np.sqrt(np.mean(hr**2)))
    if hrms > MAX_HOLDOUT_RMS_MM or hr.max() > MAX_HOLDOUT_MM:
        problems.append(f"validation error RMS {hrms:.1f} / max {hr.max():.1f} mm "
                        f"(limits {MAX_HOLDOUT_RMS_MM} / {MAX_HOLDOUT_MM})")
    # Seen from above, a right-handed z-up frame maps to y-down pixels with negative determinant.
    if any(np.linalg.det(_jac_px(H, p)) >= 0 for p in up):
        problems.append("mirrored axes: x/y signs or order are wrong, or the frame is not z-up")
    return TableCalibration(H.tolist(), intrinsics, frame, source, not problems, problems, fr.tolist(), hr.tolist(),
                            float(np.sqrt(np.mean(fr**2))), hrms, h_cov.tolist(), hull.tolist(), cam.tolist(), _now())


def _now() -> str:
    return time.strftime("%Y-%m-%dT%H:%M:%S%z")


def check_displacement(cal: TableCalibration, reference_px: dict, seen_px: dict,
                       limit_mm: float = MOVE_LIMIT_MM) -> Displacement:
    """Compare fixed table marks with where they were at calibration time.

    Anything but OK blocks use. One disagreeing mark among good ones is reported as such
    (bumped mark or misdetection); two or more means the camera or the table moved.
    """
    if not cal.valid:
        return Displacement("UNKNOWN", None, [], "calibration is invalid")
    common = sorted(set(reference_px) & set(seen_px))
    if len(common) < MIN_MARKS:
        return Displacement("UNKNOWN", None, [], f"{len(common)} marks visible, need {MIN_MARKS}")
    H = np.array(cal.H)
    ref = _apply(H, undistort_px([reference_px[i] for i in common], cal.intrinsics))
    now = _apply(H, undistort_px([seen_px[i] for i in common], cal.intrinsics))
    shift = np.linalg.norm(now - ref, axis=1)
    if not np.isfinite(shift).all():
        return Displacement("UNKNOWN", None, [], "non-finite mark position")
    bad = [i for i, s in zip(common, shift) if s > limit_mm]
    status = "OK" if not bad else "MARK_DISAGREES" if len(bad) == 1 else "CAMERA_MOVED"
    return Displacement(status, float(shift.max()), bad, f"largest mark shift {shift.max():.1f} mm (limit {limit_mm})")
