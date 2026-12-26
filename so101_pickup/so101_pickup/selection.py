"""Stable target selection from per-frame detections (pure logic, unit-tested).

A target is only reported `stable` once the same object (nearest centre, within
`max_jitter_px` of the previous one) has been seen in `min_stable_frames`
consecutive fresh frames. A single missed or stale frame resets the count, so a
flickering or jumping detection never becomes a pickup goal.
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field


@dataclass
class Detection:
    x1: float
    y1: float
    x2: float
    y2: float
    conf: float
    cls: int = 0

    @property
    def cx(self) -> float:
        return (self.x1 + self.x2) / 2.0

    @property
    def cy(self) -> float:
        return (self.y1 + self.y2) / 2.0


@dataclass
class Selection:
    detection: Detection | None
    stable: bool
    stable_count: int
    reason: str
    frame_time: float | None = None  # wall-clock (time.time()) when frame was decoded
    frame_id: int | None = None
    history: list = field(default_factory=list)

    def to_dict(self) -> dict:
        d = asdict(self)
        if self.detection is not None:
            d["center_px"] = [self.detection.cx, self.detection.cy]
        d.pop("history", None)
        return d


class TargetSelector:
    def __init__(self, min_stable_frames: int = 5, max_jitter_px: float = 12.0,
                 min_confidence: float = 0.45, max_frame_age_s: float = 0.5):
        self.min_stable_frames = min_stable_frames
        self.max_jitter_px = max_jitter_px
        self.min_confidence = min_confidence
        self.max_frame_age_s = max_frame_age_s
        self._current: Detection | None = None
        self._count = 0

    def reset(self) -> None:
        self._current = None
        self._count = 0

    def update(self, detections: list[Detection], frame_time: float, now: float,
               frame_id: int | None = None) -> Selection:
        age = now - frame_time
        if age > self.max_frame_age_s:
            self.reset()
            return Selection(None, False, 0, f"stale frame ({age:.2f}s old)", frame_time, frame_id)
        cands = [d for d in detections if d.conf >= self.min_confidence]
        if not cands:
            self.reset()
            return Selection(None, False, 0, "no detection above confidence", frame_time, frame_id)
        if self._current is None:
            pick = max(cands, key=lambda d: d.conf)
            self._current, self._count = pick, 1
        else:
            prev = self._current
            pick = min(cands, key=lambda d: math.hypot(d.cx - prev.cx, d.cy - prev.cy))
            jump = math.hypot(pick.cx - prev.cx, pick.cy - prev.cy)
            if jump > self.max_jitter_px:
                # Target moved or a different object won: restart counting on the best one.
                pick = max(cands, key=lambda d: d.conf)
                self._current, self._count = pick, 1
                return Selection(pick, False, 1, f"target jumped {jump:.0f}px; restarting",
                                 frame_time, frame_id)
            self._current = pick
            self._count += 1
        stable = self._count >= self.min_stable_frames
        reason = "stable" if stable else f"settling {self._count}/{self.min_stable_frames}"
        return Selection(pick, stable, self._count, reason, frame_time, frame_id)
