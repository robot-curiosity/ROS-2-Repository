"""Stream a preflighted plan to the servos with monitoring and safe cancellation.

- Commands are sent at `command_rate_hz`; after each command the measured ticks are
  read and the tracking error (command vs. measured, arm joints) is checked.
- Cancellation (threading.Event, Ctrl-C, tracking fault, exception) stops further
  motion and commands the MEASURED position (hold). Torque is never released.
- The gripper close is classified from measurement, never assumed:
    "empty"      jaw reached (near) the closed command -> nothing between the jaws
    "stalled"    jaw stopped short by > stall_gap -> something is (probably) held
    "too_wide"   jaw stopped short by > max_grip_gap -> jammed or blocked, NOT counted as held
                 (it still eases off and lifts, in case it is a wide item)
  "stalled" is only a *candidate* grasp; pickup success additionally needs vision
  (object gone from its table spot after lift) AND the operator's observation.
"""
from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass, field

from .joints import RAD_PER_TICK, ArmCalibration
from .planner import Leg, PickupPlan


class Cancelled(Exception):
    pass


class TrackingFault(Exception):
    pass


@dataclass
class ExecResult:
    completed_legs: list[str] = field(default_factory=list)
    stopped_in: str | None = None
    reason: str = "ok"
    grasp: str | None = None          # "empty" | "stalled" | "too_wide" | None
    grip_gap_deg: float | None = None
    max_tracking_err_deg: float = 0.0
    events: list[str] = field(default_factory=list)


class Executor:
    def __init__(self, io, cal: ArmCalibration, cfg: dict, cancel: threading.Event | None = None,
                 on_leg_done=None, log=print):
        self.io, self.cal, self.cfg = io, cal, cfg
        self.cancel = cancel or threading.Event()
        self.on_leg_done = on_leg_done      # callback(leg, result) -> bool (False = abort)
        self.log = log
        m = cfg["motion"]
        self.period = 1.0 / m["command_rate_hz"]
        self.max_err_ticks = math.radians(m["max_tracking_error_deg"]) / RAD_PER_TICK
        self.settle_ticks = math.radians(m["settle_tolerance_deg"]) / RAD_PER_TICK
        self.settle_timeout = m["settle_timeout_s"]
        self.stall_gap_ticks = math.radians(cfg["gripper"]["stall_gap_deg"]) / RAD_PER_TICK
        self.max_gap_ticks = math.radians(cfg["gripper"].get("max_grip_gap_deg", 45.0)) / RAD_PER_TICK
        self.squeeze_ticks = math.radians(cfg["gripper"].get("squeeze_deg", 5.0)) / RAD_PER_TICK

    def _check_cancel(self):
        if self.cancel.is_set():
            raise Cancelled("cancel requested")

    def _track(self, cmd: dict, meas: dict, res: ExecResult, skip_gripper=True):
        worst_n, worst = None, 0.0
        for n, c in cmd.items():
            if skip_gripper and n == "gripper":
                continue
            e = abs(meas[n] - c)
            if e > worst:
                worst_n, worst = n, e
        res.max_tracking_err_deg = max(res.max_tracking_err_deg, math.degrees(worst * RAD_PER_TICK))
        if worst > self.max_err_ticks:
            raise TrackingFault(f"{worst_n} lags command by {math.degrees(worst * RAD_PER_TICK):.1f} deg "
                                f"(cmd {cmd[worst_n]}, meas {meas[worst_n]})")

    def _stream(self, leg: Leg, res: ExecResult) -> dict:
        t_next = time.monotonic()
        meas = None
        for cmd in leg.waypoints_ticks:
            self._check_cancel()
            self.io.write_goals(cmd)
            meas = self.io.read_ticks()
            # Gripper is excluded from tracking: on "close" it is EXPECTED to stall on the object.
            self._track(cmd, meas, res)
            t_next += self.period
            time.sleep(max(0.0, t_next - time.monotonic()))
        # settle
        final = leg.waypoints_ticks[-1]
        t_end = time.monotonic() + self.settle_timeout
        while True:
            self._check_cancel()
            meas = self.io.read_ticks()
            err = max(abs(meas[n] - final[n]) for n in final if n != "gripper")
            if err <= self.settle_ticks:
                break
            if time.monotonic() > t_end:
                raise TrackingFault(f"{leg.name}: did not settle; worst arm error "
                                    f"{math.degrees(err * RAD_PER_TICK):.1f} deg")
            time.sleep(self.period)
        return meas

    def _classify_grip(self, leg: Leg, meas: dict, res: ExecResult):
        # wait for the jaw to stop moving
        last, still_since = meas["gripper"], time.monotonic()
        t_end = time.monotonic() + 2.0
        while time.monotonic() < t_end:
            self._check_cancel()
            time.sleep(self.period)
            g = self.io.read_ticks()["gripper"]
            if abs(g - last) > 3:
                last, still_since = g, time.monotonic()
            elif time.monotonic() - still_since > 0.3:
                break
        cmd = leg.waypoints_ticks[-1]["gripper"]
        gap = abs(last - cmd)
        res.grip_gap_deg = math.degrees(gap * RAD_PER_TICK)
        res.grasp = "empty" if gap <= self.stall_gap_ticks else "stalled" if gap <= self.max_gap_ticks else "too_wide"
        if res.grasp != "empty":
            # Ease off: command where the jaw actually is plus a small squeeze, so the servo
            # does not keep pulling hard against the object and trip overload (arm-sim lesson).
            closing_dir = 1 if cmd > last else -1
            hold = int(last + closing_dir * min(gap, self.squeeze_ticks))
            arm_cmd = dict(leg.waypoints_ticks[-1])
            arm_cmd["gripper"] = hold
            self.io.write_goals(arm_cmd)
            self._grip_hold = hold      # the COMMAND: holding the measured position would drop the squeeze
        self.log(f"grip: cmd {cmd} reached {last} gap {res.grip_gap_deg:.1f} deg -> {res.grasp}")

    def run(self, plan: PickupPlan) -> ExecResult:
        res = ExecResult()
        current = None
        try:
            for leg in plan.legs:
                current = leg.name
                self.log(f"leg {leg.name} ({leg.duration_s:.1f}s)")
                if leg.name in ("lift", "to_deposit", "lower") and res.grasp in ("stalled", "too_wide"):
                    # Keep the eased-off gripper hold instead of the planned fully-closed command.
                    hold = self._grip_hold
                    for wp in leg.waypoints_ticks:
                        wp["gripper"] = hold
                meas = self._stream(leg, res)
                if leg.name == "close":
                    self._classify_grip(leg, meas, res)
                res.completed_legs.append(leg.name)
                if self.on_leg_done is not None and self.on_leg_done(leg, res) is False:
                    res.stopped_in, res.reason = leg.name, "aborted by check after leg"
                    self.io.hold()
                    return res
        except (Cancelled, TrackingFault, KeyboardInterrupt, Exception) as exc:
            held = self.io.hold()
            res.stopped_in = current
            res.reason = f"{type(exc).__name__}: {exc}"
            res.events.append(f"held measured position {held}")
            self.log(f"STOPPED in {current}: {res.reason}; holding measured position (torque stays ON)")
        return res
