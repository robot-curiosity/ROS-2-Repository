"""Vision-triggered pickup GESTURE: trigger state machine + bounded gesture plan (pure logic).

The camera only answers "is trash present?". Nothing about where it is in the image
reaches the arm. The gesture is a fixed, small sequence of joint offsets relative to
the arm's MEASURED pose at trigger time, clipped inside this arm's EEPROM angle limits:

    approach (small lift/elbow offsets, jaw part-open) -> gripper_close -> small lift
    -> gripper_open -> return (exactly to the measured start ticks)

Trigger states:
    IDLE      -> ARMING     fresh detection >= min_confidence seen
    ARMING    -> IDLE       detection lost (fresh frame without it) before trigger_hold_s
    ARMING    -> TRIGGERED  continuously present for trigger_hold_s
    TRIGGERED -> RUNNING    executor accepted (only one execution at a time)
    RUNNING   -> WAIT_CLEAR when execution ends (any outcome)
    WAIT_CLEAR-> COOLDOWN   detection continuously absent for clear_hold_s
    COOLDOWN  -> IDLE       after cooldown_s
Stale frames (older than max_frame_age_s) or vision errors count as NEITHER present nor
absent: they freeze the hold timers (reset ARMING progress) and are reported.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field

from .config import JOINT_ORDER
from .joints import RAD_PER_TICK
from .planner import Leg
from .vendor import arm_sim_motion as am


# ------------------------------------------------------------------ trigger
@dataclass
class TriggerStatus:
    state: str
    reason: str
    progress: float          # 0..1 progress of the current hold timer
    best_conf: float | None
    frame_age_s: float | None
    fresh: bool


class GestureTrigger:
    def __init__(self, trigger_hold_s=2.0, clear_hold_s=2.0, cooldown_s=5.0, min_confidence=0.55,
                 max_frame_age_s=0.5):
        self.trigger_hold_s, self.clear_hold_s, self.cooldown_s = trigger_hold_s, clear_hold_s, cooldown_s
        self.min_conf, self.max_age = min_confidence, max_frame_age_s
        self.state = "IDLE"
        self._since = None
        self.last = TriggerStatus("IDLE", "waiting for detection", 0.0, None, None, False)

    def observe(self, now: float, frame_time: float | None, confidences: list[float], error: str = "") -> TriggerStatus:
        age = None if frame_time is None else now - frame_time
        fresh = not error and age is not None and age <= self.max_age
        best = max(confidences) if confidences else None
        present = fresh and best is not None and best >= self.min_conf
        absent = fresh and not present
        reason, progress = "", 0.0
        if not fresh:
            reason = error or (f"stale frame ({age:.2f}s old)" if age is not None else "no frames")

        if self.state == "IDLE":
            if present:
                self.state, self._since = "ARMING", now
        elif self.state == "ARMING":
            if not fresh:
                self.state, self._since = "IDLE", None   # stale: do not keep counting
            elif absent:
                self.state, self._since, reason = "IDLE", None, "detection lost before trigger"
            elif now - self._since >= self.trigger_hold_s:
                self.state = "TRIGGERED"
        elif self.state == "WAIT_CLEAR":
            if present or not fresh:
                self._since = None
            elif self._since is None:
                self._since = now
            elif now - self._since >= self.clear_hold_s:
                self.state, self._since = "COOLDOWN", now
        elif self.state == "COOLDOWN":
            if now - self._since >= self.cooldown_s:
                self.state, self._since = "IDLE", None

        if self.state == "ARMING" and self._since is not None:
            progress = min(1.0, (now - self._since) / self.trigger_hold_s)
            reason = reason or "detection sustained; arming"
        elif self.state == "WAIT_CLEAR":
            progress = 0.0 if self._since is None else min(1.0, (now - self._since) / self.clear_hold_s)
            reason = reason or "waiting for detection to disappear before rearming"
        elif self.state == "COOLDOWN":
            progress = min(1.0, (now - self._since) / self.cooldown_s)
            reason = reason or "cooldown"
        elif self.state == "TRIGGERED":
            reason = "triggered"
        elif self.state == "RUNNING":
            reason = "gesture running; new triggers ignored"
        elif not reason:
            reason = "waiting for detection"
        self.last = TriggerStatus(self.state, reason, progress, best, age, fresh)
        return self.last

    def take(self) -> bool:
        """Claim the trigger for one execution. False if not triggered (prevents overlap)."""
        if self.state != "TRIGGERED":
            return False
        self.state = "RUNNING"
        return True

    def finished(self) -> None:
        if self.state == "RUNNING":
            self.state, self._since = "WAIT_CLEAR", None

    def abandon(self) -> None:
        """Trigger claimed but not executed (e.g. approval timed out): still require clear+cooldown."""
        if self.state in ("TRIGGERED", "RUNNING"):
            self.state, self._since = "WAIT_CLEAR", None


# ------------------------------------------------------------------ gesture plan
class GestureError(Exception):
    pass


@dataclass
class Limits:
    """Per-joint tick bounds from THIS arm's EEPROM angle limits, shrunk by a margin."""
    lo: dict[str, int]
    hi: dict[str, int]

    @staticmethod
    def from_snapshots(snaps: dict[str, dict], margin: int) -> "Limits":
        lo, hi = {}, {}
        for n in JOINT_ORDER:
            a, b = snaps[n]["min_angle_limit"], snaps[n]["max_angle_limit"]
            if b - a <= 2 * margin:
                raise GestureError(f"{n}: EEPROM range {a}..{b} too small for margin {margin}")
            lo[n], hi[n] = a + margin, b - margin
        return Limits(lo, hi)


@dataclass
class GesturePlan:
    start: dict[str, int]
    legs: list[Leg]
    notes: list[str] = field(default_factory=list)

    def summary(self) -> str:
        out = [f"start ticks {self.start}"]
        for leg in self.legs:
            d = {n: leg.waypoints_ticks[-1][n] - self.start[n] for n in JOINT_ORDER
                 if leg.waypoints_ticks[-1][n] != self.start[n]}
            out.append(f"  {leg.name:14s} {leg.duration_s:4.1f}s {len(leg.waypoints_ticks):3d} wp  end-start ticks {d}")
        out += [f"  note: {n}" for n in self.notes]
        return "\n".join(out)


def _deg_to_ticks(deg: float) -> int:
    return int(round(math.radians(deg) / RAD_PER_TICK))


def plan_gesture(start: dict[str, int], limits: Limits, gcfg: dict, mcfg: dict) -> GesturePlan:
    """Bounded gesture relative to MEASURED start ticks. Raises GestureError rather than clip
    silently when the start pose itself is outside limits."""
    notes = []
    for n in JOINT_ORDER:
        if n != "gripper" and not limits.lo[n] <= start[n] <= limits.hi[n]:
            raise GestureError(f"{n} measured {start[n]} outside limits [{limits.lo[n]},{limits.hi[n]}]; "
                               "not moving from an out-of-range pose")
    cap = gcfg["max_offset_deg"]
    for key in ("approach_shoulder_lift_deg", "approach_elbow_flex_deg", "lift_shoulder_lift_deg"):
        if abs(gcfg[key]) > cap:
            raise GestureError(f"{key}={gcfg[key]} exceeds max_offset_deg={cap}")

    g_lo, g_hi = limits.lo["gripper"], limits.hi["gripper"]

    def grip(frac):
        return int(round(g_lo + min(max(frac, 0.0), 1.0) * (g_hi - g_lo)))

    def clip(n, t):
        c = min(max(t, limits.lo[n]), limits.hi[n])
        if c != t:
            notes.append(f"{n} target {t} clipped to {c} (EEPROM limit margin)")
        return c

    approach = dict(start)
    approach["shoulder_lift"] = clip("shoulder_lift", start["shoulder_lift"] + _deg_to_ticks(gcfg["approach_shoulder_lift_deg"]))
    approach["elbow_flex"] = clip("elbow_flex", start["elbow_flex"] + _deg_to_ticks(gcfg["approach_elbow_flex_deg"]))
    approach["gripper"] = grip(gcfg["approach_gripper_open_fraction"])
    closed = dict(approach, gripper=grip(gcfg["gripper_close_fraction"]))
    lifted = dict(closed)
    lifted["shoulder_lift"] = clip("shoulder_lift", closed["shoulder_lift"] + _deg_to_ticks(gcfg["lift_shoulder_lift_deg"]))
    opened = dict(lifted, gripper=grip(gcfg["approach_gripper_open_fraction"]))
    # Return: every joint, gripper included, exactly to the measured start ticks.
    ret = dict(start)

    lim = am.MotionLimits(vel_deg_s=mcfg["max_vel_deg_s"], accel_deg_s2=mcfg["max_accel_deg_s2"],
                          jerk_deg_s3=mcfg["max_jerk_deg_s3"])
    rate = mcfg["command_rate_hz"]
    seq = [("approach", start, approach), ("gripper_close", approach, closed), ("lift", closed, lifted),
           ("gripper_open", lifted, opened), ("return", opened, ret)]
    legs = []
    for name, a, b in seq:
        dist_deg = max(abs(b[n] - a[n]) for n in JOINT_ORDER) * math.degrees(RAD_PER_TICK)
        dur = max(0.6, am.min_duration(dist_deg, lim))
        steps = max(1, int(math.ceil(dur * rate)))
        s = am.scaling(steps, smooth=True)
        wps = [{n: int(round(a[n] + si * (b[n] - a[n]))) for n in JOINT_ORDER} for si in s]
        leg = Leg(name, "ticks", None, None, 0.0, 0.0, False)
        leg.waypoints_ticks, leg.duration_s = wps, dur
        legs.append(leg)
    plan = GesturePlan(dict(start), legs, notes)
    preflight_gesture(plan, limits, gcfg, mcfg)
    return plan


def preflight_gesture(plan: GesturePlan, limits: Limits, gcfg: dict, mcfg: dict) -> None:
    cap_ticks = _deg_to_ticks(gcfg["max_offset_deg"])
    max_step = _deg_to_ticks(1.5 * mcfg["max_vel_deg_s"] / mcfg["command_rate_hz"]) + 1
    prev = plan.start
    for leg in plan.legs:
        for i, wp in enumerate(leg.waypoints_ticks):
            where = f"{leg.name}[{i}]"
            for n in JOINT_ORDER:
                t = wp[n]
                if n == "gripper":
                    # The jaw may REST just outside the margin (e.g. fully closed); moving between that
                    # measured value and the range is allowed, nothing beyond either.
                    g_lo = min(limits.lo[n], plan.start[n])
                    g_hi = max(limits.hi[n], plan.start[n])
                    if not g_lo <= t <= g_hi:
                        raise GestureError(f"{where}: gripper {t} outside [{g_lo},{g_hi}]")
                    continue
                if not limits.lo[n] <= t <= limits.hi[n]:
                    raise GestureError(f"{where}: {n} {t} outside [{limits.lo[n]},{limits.hi[n]}]")
                if abs(t - plan.start[n]) > cap_ticks:
                    raise GestureError(f"{where}: {n} offset {t - plan.start[n]} ticks > cap {cap_ticks}")
                if abs(t - prev[n]) > max_step:
                    raise GestureError(f"{where}: {n} step {abs(t - prev[n])} ticks > {max_step}")
            prev = wp
    if plan.legs[-1].waypoints_ticks[-1] != plan.start:
        raise GestureError("gesture does not return the arm joints to the measured start pose")


def now() -> float:
    return time.time()


def check_hand_range(plan: GesturePlan, hand_range: dict[str, list[int]], slack: int = 10) -> None:
    """Every waypoint must lie inside the range the operator physically moved each joint by hand
    (from the verified joint-mapping recording). Joints that the gesture does not move are exempt."""
    for leg in plan.legs:
        for i, wp in enumerate(leg.waypoints_ticks):
            for n in JOINT_ORDER:
                if wp[n] == plan.start[n]:
                    continue
                lo, hi = hand_range[n]
                if not lo - slack <= wp[n] <= hi + slack:
                    raise GestureError(f"{leg.name}[{i}]: {n} {wp[n]} outside hand-verified range [{lo},{hi}]")
