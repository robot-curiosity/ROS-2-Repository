"""Average up to five measurements of one stationary object.

Averaging reduces only the random, frame-to-frame part of the error. Calibration error is the
same in every frame and survives, so the two are carried separately. The result's time is that
of the OLDEST frame used: that is the honest age for the contract's 100 ms limit.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

MAX_FRAMES, MAX_SPAN_S = 5, 0.100
MAX_MOVE_MM, MAX_TURN_DEG = 2.0, 10.0
DEFAULT_CORRELATION = 0.5       # assumed until measured (scripts/table_calibration.py structure)


class BurstRejected(Exception):
    pass


@dataclass(frozen=True)
class Measurement:
    captured_mono: float
    xy_mm: tuple[float, float]
    cov_random_mm2: list
    cov_shared_mm2: list
    yaw_deg: float | None
    yaw_sigma_deg: float

    @staticmethod
    def from_pose(pose, captured_mono: float) -> Measurement:
        shared = np.array(pose.cov_shared_mm2)
        return Measurement(captured_mono, pose.xy_mm, (np.array(pose.cov_mm2) - shared).tolist(), shared.tolist(),
                           pose.yaw_deg, pose.yaw_sigma_deg)


@dataclass(frozen=True)
class Average:
    captured_mono: float
    xy_mm: tuple[float, float]
    cov_mm2: list
    yaw_deg: float | None
    yaw_sigma_deg: float
    n: int


class Burst:
    """Newest-first buffer for one track; a new track or an older frame never mixes in."""

    def __init__(self, size: int = MAX_FRAMES):
        self.size, self.track, self.items = size, None, []

    def add(self, track: str, m: Measurement) -> None:
        if track != self.track:
            self.track, self.items = track, []
        if not self.items or m.captured_mono > self.items[0].captured_mono:
            self.items = [m, *self.items][:self.size]


def spread(points) -> float:
    """Largest distance between any two points."""
    p = np.asarray(points, float)
    return float(np.linalg.norm(p[:, None] - p[None], axis=2).max())


def aggregate(ms: list[Measurement], correlation: float = DEFAULT_CORRELATION) -> Average:
    """correlation: how alike the random errors of different frames are (0 independent, 1 identical)."""
    n = len(ms)
    if not 1 <= n <= MAX_FRAMES:
        raise BurstRejected(f"{n} frames; need 1 to {MAX_FRAMES}")
    if not 0 <= correlation <= 1:
        raise ValueError("correlation must be within 0..1")
    t = [m.captured_mono for m in ms]
    if len(set(t)) != n:
        raise BurstRejected("two frames have the same exposure time")
    if max(t) - min(t) > MAX_SPAN_S:
        raise BurstRejected(f"burst span {1000 * (max(t) - min(t)):.0f} ms is too long")
    xy = np.array([m.xy_mm for m in ms], float)
    if spread(xy) > MAX_MOVE_MM:
        raise BurstRejected("object moved during the burst")
    yaw, ysig = None, 0.0
    shrink = (1 + (n - 1) * correlation) / n
    if all(m.yaw_deg is not None for m in ms):
        a = np.radians([4 * m.yaw_deg for m in ms])
        yaw = math.degrees(math.atan2(np.sin(a).mean(), np.cos(a).mean()) / 4) % 90.0
        if max(abs((m.yaw_deg - yaw + 45) % 90 - 45) for m in ms) > MAX_TURN_DEG:
            raise BurstRejected("object moved (turned) during the burst")
        ysig = math.sqrt(shrink * float(np.mean([m.yaw_sigma_deg**2 for m in ms])))
    cov = shrink * np.mean([m.cov_random_mm2 for m in ms], 0) + np.mean([m.cov_shared_mm2 for m in ms], 0)
    return Average(min(t), tuple(xy.mean(0).tolist()), cov.tolist(), yaw, ysig, n)
