"""What vision knows about one target, in the calibration's named frame. Internal record;
cube_v1.py turns it into the external message."""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


class InterfaceError(ValueError):
    pass


@dataclass(frozen=True)
class Target:
    frame: str
    x_mm: float
    y_mm: float
    z_mm: float                 # assumed object-centre height; the camera does not measure it
    cov_mm2: list               # 2x2 covariance of (x, y)
    confidence: float           # detector score; not a probability of a successful grasp
    captured_mono: float        # exposure time, this machine's monotonic clock
    calibration_id: str
    source: str                 # "physical" | "synthetic"
    yaw_deg: float | None = None        # face normal, CCW from +X; None = not observed
    yaw_sigma_deg: float = 0.0

    def __post_init__(self):
        nums = [self.x_mm, self.y_mm, self.z_mm, self.confidence, self.captured_mono, self.yaw_sigma_deg]
        if self.yaw_deg is not None:
            nums.append(self.yaw_deg)
        if not all(type(v) in (int, float) and math.isfinite(v) for v in nums):
            raise InterfaceError("all quantities must be finite numbers")
        if not self.frame or not self.calibration_id or self.source not in ("physical", "synthetic"):
            raise InterfaceError("frame, calibration_id and a known source are required")
        if not 0 <= self.confidence <= 1:
            raise InterfaceError("confidence outside 0..1")
        c = np.array(self.cov_mm2, float)
        if c.shape != (2, 2) or not np.isfinite(c).all() or not np.allclose(c, c.T) or np.linalg.eigvalsh(c)[0] <= 0:
            raise InterfaceError("cov_mm2 must be a symmetric positive-definite 2x2 matrix")
