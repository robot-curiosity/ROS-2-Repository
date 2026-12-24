"""Decides which camera frames are worth an inference (pure logic, no clocks or I/O of its own).

  idle          nothing seen for a while; slow looks, woken early by scene_changed()
  searching     nothing seen recently
  confirmation  something seen; fast looks until the selection is stable, or time out
  verification  stable target; keep checking it is still there (ROI refinement runs separately)

Frames are never queued: the caller offers the newest frame, and only a frame captured after the
current slot opened is used, so a result's age is the inference time, not slot wait + inference.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

MODES = ("idle", "searching", "confirmation", "verification")


class SchedulerConfigError(ValueError):
    pass


@dataclass(frozen=True)
class Observation:
    detected: bool
    stable: bool = False


class Scheduler:
    def __init__(self, cfg: dict):
        try:
            self.fps = {m: cfg[m]["fps"] for m in MODES}
            nums = [*self.fps.values(), *(cfg[k] for k in ("hot_fps", "idle_after_s", "confirmation_timeout_s",
                                                           "confirmation_retry_s", "lost_after_s", "hot_c", "cool_c"))]
        except (KeyError, TypeError) as exc:
            raise SchedulerConfigError(f"missing scheduler setting: {exc}") from exc
        if not all(type(v) in (int, float) and math.isfinite(v) and v > 0 for v in nums):
            raise SchedulerConfigError("rates, times and temperatures must be positive numbers")
        if cfg["threads"] not in (1, 2, 3, 4) or cfg["cool_c"] >= cfg["hot_c"]:
            raise SchedulerConfigError("threads must be 1-4 and cool_c below hot_c")
        self.cfg, self.mode, self.hot = cfg, "searching", False
        self._due = self._last_captured = -math.inf
        self._entered = self._last_seen = self._no_confirm_until = None

    def _period(self) -> float:
        return 1.0 / (min(self.fps[self.mode], self.cfg["hot_fps"]) if self.hot else self.fps[self.mode])

    def should_process(self, captured: float, now: float, temp_c: float | None) -> bool:
        if temp_c is None or temp_c >= self.cfg["hot_c"]:
            self.hot = True
        elif temp_c < self.cfg["cool_c"]:
            self.hot = False
        if captured <= self._last_captured or captured < self._due - 1e-9:
            return False
        self._last_captured = captured
        nxt = self._due + self._period()
        self._due = nxt if nxt > captured else captured + self._period()      # no catch-up burst
        return True

    def scene_changed(self, now: float) -> None:
        if self.mode == "idle":
            self._last_seen = now
            self._enter("searching", now)

    def observe(self, obs: Observation, now: float) -> str:
        c = self.cfg
        if self._last_seen is None:
            self._last_seen = self._entered = now
        if obs.detected:
            self._last_seen = now
        unseen = now - self._last_seen
        if self.mode in ("idle", "searching"):
            if obs.detected and (self._no_confirm_until is None or now >= self._no_confirm_until):
                self._enter("confirmation", now)
            elif self.mode == "searching" and unseen >= c["idle_after_s"]:
                self._enter("idle", now)
        if self.mode == "confirmation":
            if obs.detected and obs.stable:
                self._enter("verification", now)
            elif unseen > c["lost_after_s"]:
                self._enter("searching", now)
            elif now - self._entered >= c["confirmation_timeout_s"]:
                self._no_confirm_until = now + c["confirmation_retry_s"]
                self._enter("searching", now)
        elif self.mode == "verification":
            if unseen > c["lost_after_s"]:
                self._enter("searching", now)
            elif obs.detected and not obs.stable:
                self._enter("confirmation", now)
        return self.mode

    def _enter(self, mode: str, now: float) -> None:
        faster = self.fps[mode] > self.fps[self.mode]
        self.mode, self._entered = mode, now
        if faster and not self.hot:
            self._due = now          # act on a wake-up at once
