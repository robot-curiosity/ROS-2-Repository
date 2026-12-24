"""curiosity.cube.v1 messages, per ../VISION_INTERFACE.md (the authority; do not edit it).

`encode()` is the sender: it converts our millimetres and local monotonic clock, and raises
Abstain rather than send anything the contract or our own margins would refuse.
`admission_problem()` mirrors the documented admission rules, for the mock receiver and as a
last check on our own output. The real decoder also screens IK, which is not reproduced here.
"""
from __future__ import annotations

import itertools
import math
import time
import uuid
from dataclasses import dataclass

import numpy as np

SCHEMA, FRAME = "curiosity.cube.v1", "arm_base"
CUBE_MM, CENTER_Z_M = 24.0, 0.012
X_M, Y_ABS_M, Z_TOL_M = (0.140, 0.330), 0.095, 1e-8
MAX_AGE_S = 0.100
REQUIRED = ("schema", "request_id", "frame", "calibration_id", "captured_s", "center_m")
# Our own sender limits (not in the contract):
MAX_RADIUS95_MM = 5.0
MAX_YAW_SIGMA_DEG = 5.0


class Abstain(Exception):
    """Do not send. The message says why."""


def _number(v) -> bool:
    return type(v) in (int, float) and math.isfinite(v)


def admission_problem(m, now: float, expected_calibration: str) -> str | None:
    """None if admissible, else a short reason. `now` is the receiver's monotonic time."""
    if not isinstance(m, dict):
        return "invalid"
    if any(k not in m for k in REQUIRED):
        return "missing"
    if m["schema"] != SCHEMA:
        return "schema"
    if m["frame"] != FRAME:
        return "frame"
    c, yaw = m["center_m"], m.get("yaw_deg")
    if (not isinstance(m["request_id"], str) or not m["request_id"] or not _number(m["captured_s"])
            or not isinstance(c, list) or len(c) != 3 or not all(map(_number, c))
            or (yaw is not None and not (_number(yaw) and 0 <= yaw < 360))):
        return "invalid"
    if m["calibration_id"] != expected_calibration:
        return "calibration"
    if not 0 <= now - m["captured_s"] <= MAX_AGE_S:
        return "stale" if now > m["captured_s"] else "future"
    if not X_M[0] <= c[0] <= X_M[1] or abs(c[1]) > Y_ABS_M or abs(c[2] - CENTER_Z_M) > Z_TOL_M:
        return "workspace"
    return None


@dataclass(frozen=True)
class ClockMap:
    """receiver_monotonic = local_monotonic + offset_s, true to within +/- uncertainty_s."""
    offset_s: float
    uncertainty_s: float


def encode(request_id: str, frame: str, calibration_id: str, captured_mono: float, now_mono: float,
           clock: ClockMap | None, center_xy_mm, cov_mm2, yaw_deg: float | None = None,
           yaw_sigma_deg: float = 0.0, transit_s: float = 0.0) -> dict:
    """captured_mono: EXPOSURE time on this machine's monotonic clock, never arrival time."""
    if clock is None:
        raise Abstain("no clock mapping to the receiver")
    if frame != FRAME:
        raise Abstain(f"calibration frame is {frame!r}, contract needs {FRAME!r}")
    x, y = (float(v) for v in center_xy_mm)
    cov = np.asarray(cov_mm2, float)
    if not (math.isfinite(x) and math.isfinite(y) and np.isfinite(cov).all() and math.isfinite(captured_mono)):
        raise Abstain("non-finite measurement")
    age = now_mono - captured_mono
    if age < 0:
        raise Abstain("capture time is in the future")
    if age + transit_s + clock.uncertainty_s > MAX_AGE_S:
        raise Abstain(f"stale: {1000 * (age + transit_s + clock.uncertainty_s):.0f} ms including clock uncertainty")
    r95 = math.sqrt(5.991 * float(np.linalg.eigvalsh(cov)[-1]))
    if r95 > MAX_RADIUS95_MM:
        raise Abstain(f"position too uncertain: {r95:.1f} mm at 95 %")
    if not X_M[0] * 1000 + r95 <= x <= X_M[1] * 1000 - r95 or abs(y) + r95 > Y_ABS_M * 1000:
        raise Abstain(f"({x:.0f}, {y:.0f}) mm +/- {r95:.1f} is not inside the workspace")
    m = {"schema": SCHEMA, "request_id": request_id, "frame": FRAME, "calibration_id": calibration_id,
         "captured_s": captured_mono + clock.offset_s, "center_m": [x / 1000, y / 1000, CENTER_Z_M]}
    if yaw_deg is not None and yaw_sigma_deg <= MAX_YAW_SIGMA_DEG:
        yaw = yaw_deg % 360.0
        m["yaw_deg"] = 0.0 if yaw >= 360.0 else yaw       # -1e-15 % 360 rounds up to 360.0
    return m


class RequestLatch:
    """One target in flight; IDs are unique across restarts."""

    def __init__(self):
        self._run, self._n, self._current = uuid.uuid4().hex[:8], itertools.count(1), None

    def acquire(self) -> str | None:
        if self._current is not None:
            return None
        self._current = f"{self._run}-{time.time_ns()}-{next(self._n)}"
        return self._current

    def release(self, request_id: str) -> None:
        if request_id != self._current:
            raise ValueError(f"{request_id!r} is not the latched request")
        self._current = None
