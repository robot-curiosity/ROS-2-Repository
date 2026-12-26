"""Top-face corners (pixels) of the 24 mm cube -> centre and yaw in the calibrated frame."""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .cube_v1 import CUBE_MM
from .table_calib import TableCalibration

MAX_SIDE_ERROR_MM = 3.0


class NotACube(Exception):
    pass


@dataclass(frozen=True)
class CubePose:
    xy_mm: tuple[float, float]
    cov_mm2: list
    yaw_deg: float              # in [0, 90): a square's face normals repeat every 90 degrees
    yaw_sigma_deg: float
    sides_mm: tuple
    cov_shared_mm2: list        # part of cov_mm2 that averaging frames cannot reduce


def cube_from_corners(cal: TableCalibration, corners_px, sigma_px: float) -> CubePose:
    """corners_px: the 4 TOP-face corners in order around the square. sigma_px: error per corner."""
    c = np.asarray(corners_px, float)
    if c.shape != (4, 2) or not np.isfinite(c).all():
        raise NotACube("need 4 finite corners")
    p = np.array([cal.pixel_to_mm(u, v, sigma_px, height_mm=CUBE_MM).xy_mm for u, v in c])
    e = np.roll(p, -1, axis=0) - p
    sides, diag = np.linalg.norm(e, axis=1), np.linalg.norm(p[2:] - p[:2], axis=1)
    if np.abs(sides - CUBE_MM).max() > MAX_SIDE_ERROR_MM or np.abs(diag - CUBE_MM * math.sqrt(2)).max() > 1.5 * MAX_SIDE_ERROR_MM:
        raise NotACube(f"sides {np.round(sides, 1).tolist()} mm are not a {CUBE_MM:.0f} mm square")
    # Mean direction of the four edges, with the 90-degree symmetry folded out by the factor 4.
    ang = np.arctan2(e[:, 1], e[:, 0])
    yaw = math.degrees(math.atan2(np.sin(4 * ang).sum(), np.cos(4 * ang).sum()) / 4) % 90.0
    centre_px = c.mean(axis=0)
    est = cal.pixel_to_mm(*centre_px, sigma_px / 2, height_mm=CUBE_MM)      # mean of 4 independent corners
    mm_per_px = CUBE_MM / np.linalg.norm(np.roll(c, -1, axis=0) - c, axis=1).mean()
    return CubePose((float(p[:, 0].mean()), float(p[:, 1].mean())), est.cov_mm2, 0.0 if yaw >= 90.0 else yaw,
                    math.degrees(math.sqrt(0.5) * sigma_px * mm_per_px / CUBE_MM), tuple(sides.tolist()),
                    est.cov_shared_mm2)
