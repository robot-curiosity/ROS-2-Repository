"""Pickup trajectory planning + full preflight (pure; no I/O).

All planning is in joint radians (arm) and open-fraction (gripper); conversion to
ticks happens once, at the end, through the calibration, and every resulting tick
waypoint is bounds-checked before anything is sent.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from .joints import ArmCalibration
from .kinematics import SO101Kinematics
from .vendor import arm_sim_motion as am

# Link origins checked against the table (origins only: keep the clearance generous).
SHORT_OF_SQUARE_DEG = (0, 20, -20)     # still gripped in simulation, and it reaches more places
CLEARANCE_FRAMES = ["lower_arm_link", "wrist_link", "gripper_link", "gripper_frame_link"]


class PlanError(Exception):
    pass


@dataclass
class Leg:
    name: str
    kind: str                         # "joint" | "linear" | "gripper"
    q_from: np.ndarray
    q_to: np.ndarray
    grip_from: float
    grip_to: float
    in_workspace: bool                # TCP must stay inside the workspace box
    waypoints_q: list = field(default_factory=list)   # rad, 5
    waypoints_grip: list = field(default_factory=list)
    waypoints_ticks: list = field(default_factory=list)
    duration_s: float = 0.0


@dataclass
class PickupPlan:
    target_xyz: np.ndarray
    deposit_xyz: np.ndarray
    legs: list[Leg]
    notes: list[str]

    def summary(self) -> str:
        lines = [f"target {np.round(self.target_xyz, 3)} m  deposit {np.round(self.deposit_xyz, 3)} m"]
        for leg in self.legs:
            lines.append(f"  {leg.name:15s} {leg.kind:7s} {leg.duration_s:5.2f}s {len(leg.waypoints_ticks):4d} wp  "
                         f"q_to(deg)={np.round(np.degrees(leg.q_to), 1).tolist()} grip={leg.grip_to:.2f}")
        lines.append(f"  total {sum(leg.duration_s for leg in self.legs):.1f}s")
        lines += [f"  note: {n}" for n in self.notes]
        return "\n".join(lines)


def _limits(cfg) -> am.MotionLimits:
    m = cfg["motion"]
    return am.MotionLimits(vel_deg_s=m["max_vel_deg_s"], accel_deg_s2=m["max_accel_deg_s2"],
                           jerk_deg_s3=m["max_jerk_deg_s3"])


def _leg_duration(q_from, q_to, grip_from, grip_to, lim: am.MotionLimits) -> float:
    dist_deg = float(np.max(np.abs(np.degrees(q_to - q_from)))) if len(q_from) else 0.0
    grip_deg = abs(grip_to - grip_from) * 90.0  # treat full gripper stroke as ~90 deg
    return max(0.5, am.min_duration(max(dist_deg, grip_deg), lim))


def inside_box(p, ws) -> bool:
    return (ws["x_min_m"] <= p[0] <= ws["x_max_m"] and ws["y_min_m"] <= p[1] <= ws["y_max_m"]
            and ws["z_min_m"] <= p[2] <= ws["z_max_m"])


def plan_pickup(target_xyz, start_q, start_grip: float, kin: SO101Kinematics, cal: ArmCalibration,
                cfg: dict, item_axis_deg: float | None = None) -> PickupPlan:
    """`item_axis_deg`: direction of a long item's axis (item_angle.py). The wrist then turns so that the jaws close across it.
    None: the wrist keeps the turn it has."""
    if item_axis_deg is None:
        return _plan(target_xyz, start_q, start_grip, kin, cal, cfg)
    why = None
    for side_deg, short_deg in _closing_choices(target_xyz, start_q, kin, item_axis_deg):
        try:
            plan = _plan(target_xyz, start_q, start_grip, kin, cal, cfg, side_deg)
        except PlanError as exc:
            why = why or str(exc)
            continue
        plan.notes.append(f"wrist turned to {math.degrees(plan.legs[2].q_to[4]):.0f} deg to close across the item"
                          + (f", {abs(short_deg)} deg short of square because of the reach" if short_deg else ""))
        return plan
    plan = _plan(target_xyz, start_q, start_grip, kin, cal, cfg)
    plan.notes.append(f"WRIST NOT TURNED, the jaws may close along the item: {why}")
    return plan


def _wrap(deg):
    return (deg + 180.0) % 360.0 - 180.0


def _heading_deg(v) -> float:
    return math.degrees(math.atan2(v[1], v[0]))


def _turn_sense(kin, q) -> float:
    """+1 if turning the wrist up turns the closing direction towards +Y, else -1."""
    return math.copysign(1.0, _wrap(_heading_deg(kin.jaw_side(q + [0, 0, 0, 0, 0.01])) - _heading_deg(kin.jaw_side(q))))


def _closing_choices(target, start_q, kin, axis_deg):
    """(closing direction, how far from square) to try. Square first, and the way round that moves the wrist joint least:
    the joint cannot go through 180, so the nearer direction can be the longer way, and it would wind up the cable."""
    q = kin.solve_with_tilt_fallback(target, wrist_roll=float(start_q[4])).q
    now, sense, start = _heading_deg(kin.jaw_side(q)), _turn_sense(kin, q), math.degrees(start_q[4])

    def travel(side_deg):
        return abs(_wrap(start + sense * _wrap(side_deg - now)) - start)
    return [(end + s, s) for s in SHORT_OF_SQUARE_DEG for end in sorted((axis_deg + 90.0, axis_deg - 90.0), key=travel)]


def _roll_for(kin, p, side_deg, start_roll):
    """Wrist turn that points the jaws along `side_deg` with the tip at p, or a PlanError."""
    roll = start_roll
    for _ in range(6):
        r = kin.solve_with_tilt_fallback(p, wrist_roll=roll)
        off = _wrap(side_deg - _heading_deg(kin.jaw_side(r.q)))
        if r.ok and abs(off) < 1.0:
            return roll
        if abs(off) >= 1.0:
            roll = math.radians(_wrap(math.degrees(roll) + _turn_sense(kin, r.q) * off))
        if not kin.lower[4] <= roll <= kin.upper[4]:
            raise PlanError(f"the wrist cannot turn to {math.degrees(roll):.0f} deg")
    raise PlanError(f"no wrist turn found for {np.round(p, 3)}")


def _plan(target_xyz, start_q, start_grip, kin, cal, cfg, side_deg: float | None = None) -> PickupPlan:
    pk, ws, dep = cfg["pickup"], cfg["workspace"], cfg["deposit"]
    target = np.asarray(target_xyz, float)
    deposit = np.array([dep["x_m"], dep["y_m"], dep["z_m"]], float)
    notes: list[str] = []
    if not np.all(np.isfinite(deposit)):
        raise PlanError("deposit pose is not configured (config [deposit] is NaN): measure it first")
    grasp = target + np.array([0, 0, pk["grasp_height_offset_m"]])
    for name, p in (("grasp", grasp), ("deposit", deposit)):
        if not inside_box(p, ws):
            raise PlanError(f"{name} point {np.round(p, 3)} is outside the workspace box {ws}")
    above = grasp + np.array([0, 0, pk["approach_height_m"]])
    lifted = grasp + np.array([0, 0, pk["lift_height_m"]])

    roll = float(start_q[4])

    def ik(p, seed=None):
        r = kin.solve_with_tilt_fallback(p, wrist_roll=roll, seed=seed)
        if not r.ok:
            raise PlanError(f"IK failed for {np.round(p, 3)}: {r.message}")
        if r.tilt_rad > 1e-6:
            notes.append(f"{np.round(p, 3)} needs {math.degrees(r.tilt_rad):.0f} deg tilt from vertical")
        return r.q

    # The TCP is the tip of the FIXED jaw. Sent to the object's centre it would land on top of the object, so put it
    # beside the object, on the side away from the moving jaw. The jaw direction depends on pan: iterate.
    offset = pk.get("jaw_offset_m", 0.0)
    if side_deg is not None:
        side = np.array([math.cos(math.radians(side_deg)), math.sin(math.radians(side_deg)), 0.0])
        roll = _roll_for(kin, grasp - offset * side + np.array([0, 0, pk["approach_height_m"]]), side_deg, roll)
    if offset:
        centre = grasp.copy()
        for _ in range(4):
            grasp = centre - offset * kin.jaw_side(ik(grasp + np.array([0, 0, pk["approach_height_m"]])))
        above = grasp + np.array([0, 0, pk["approach_height_m"]])
        lifted = grasp + np.array([0, 0, pk["lift_height_m"]])
        if not inside_box(grasp, ws):
            raise PlanError(f"fixed jaw point {np.round(grasp, 3)} is outside the workspace box {ws}")
        notes.clear()
        notes.append(f"fixed jaw goes to {np.round(grasp, 3)}, {offset * 1000:.0f} mm beside the object's centre")

    q_above = ik(above)
    q_grasp = ik(grasp, seed=q_above)
    q_lift = ik(lifted, seed=q_grasp)
    q_dep_above, q_dep, aside = _drop_poses(deposit, pk, ws, kin, ik, q_lift)
    notes.append(f"fixed jaw lets go {aside * 1000:.0f} mm beside the drop point, so that the item lands on it" + (
        "" if aside >= held_offset(pk) else f"; the reach allows no more, expect it about {(held_offset(pk) - aside) * 100:.0f} cm off"))
    start_q = np.asarray(start_q, float)
    OPEN, CLOSED = 1.0, 0.0

    legs = [
        Leg("open", "gripper", start_q, start_q, start_grip, OPEN, False),
        Leg("approach", "joint", start_q, q_above, OPEN, OPEN, False),
        Leg("descend", "linear", q_above, q_grasp, OPEN, OPEN, True),
        Leg("close", "gripper", q_grasp, q_grasp, OPEN, CLOSED, True),
        Leg("lift", "linear", q_grasp, q_lift, CLOSED, CLOSED, True),
        Leg("to_deposit", "joint", q_lift, q_dep_above, CLOSED, CLOSED, True),
        Leg("lower", "linear", q_dep_above, q_dep, CLOSED, CLOSED, True),
        Leg("release", "gripper", q_dep, q_dep, CLOSED, OPEN, True),
        Leg("retreat", "linear", q_dep, q_dep_above, OPEN, OPEN, True),
    ]
    plan = PickupPlan(target, deposit, legs, notes)
    for leg in legs:
        interpolate_leg(leg, kin, cfg)
    preflight(plan, kin, cal, cfg)
    return plan


def held_offset(pk) -> float:
    return pk.get("held_offset_m", 0.04) if pk.get("jaw_offset_m", 0.0) else 0.0


def _drop_poses(deposit, pk, ws, kin, ik, seed):
    """(q above, q at the drop, offset used). The item is beside the fixed jaw, so that jaw stops short of the drop point.
    Near the edge of the reach the offset is halved, then left out: a drop a little off beats no pickup."""
    up = np.array([0, 0, pk["approach_height_m"]])
    full = held_offset(pk)
    for offset in ((full, full / 2, 0.0) if full else (0.0,)):
        try:
            tip = deposit
            for _ in range(4 if offset else 0):
                tip = deposit - offset * kin.jaw_side(ik(tip + up, seed=seed))
            if offset and not inside_box(tip, ws):
                continue
            q_above = ik(tip + up, seed=seed)
            return q_above, ik(tip, seed=q_above), offset
        except PlanError:
            if not offset:
                raise


def interpolate_leg(leg: Leg, kin: SO101Kinematics, cfg: dict) -> None:
    lim = _limits(cfg)
    rate = cfg["motion"]["command_rate_hz"]
    leg.duration_s = _leg_duration(leg.q_from, leg.q_to, leg.grip_from, leg.grip_to, lim)
    n = max(1, int(math.ceil(leg.duration_s * rate)))
    s = am.scaling(n, smooth=True)
    if leg.kind == "linear":
        p0, p1 = kin.tcp_position(leg.q_from), kin.tcp_position(leg.q_to)
        t0, t1 = _tilt_of(kin, leg.q_from, p0), _tilt_of(kin, leg.q_to, p1)
        q_prev = leg.q_from
        qs = []
        for si in s:
            p = p0 + si * (p1 - p0)
            r = kin.solve(p, tilt_rad=t0 + si * (t1 - t0), wrist_roll=float(leg.q_to[4]), seed=q_prev)
            if not r.ok:
                raise PlanError(f"{leg.name}: straight-line IK failed at {np.round(p, 3)}: {r.message}")
            qs.append(r.q)
            q_prev = r.q
        qs[-1] = leg.q_to.copy()
        leg.waypoints_q = qs
    else:
        leg.waypoints_q = [leg.q_from + si * (leg.q_to - leg.q_from) for si in s]
    leg.waypoints_grip = [leg.grip_from + si * (leg.grip_to - leg.grip_from) for si in s]


def _tilt_of(kin, q, p) -> float:
    d = kin.approach_dir(q)
    return float(math.acos(np.clip(-d[2], -1, 1)))


def preflight(plan: PickupPlan, kin: SO101Kinematics, cal: ArmCalibration, cfg: dict) -> None:
    """Check EVERY waypoint of EVERY leg; raise PlanError before anything moves."""
    ws = cfg["workspace"]
    lim = _limits(cfg)
    rate = cfg["motion"]["command_rate_hz"]
    max_step_deg = 1.5 * lim.vel_deg_s / rate  # no single command step faster than 1.5x vel limit
    for leg in plan.legs:
        prev = leg.q_from
        leg.waypoints_ticks = []
        for i, (q, g) in enumerate(zip(leg.waypoints_q, leg.waypoints_grip)):
            where = f"{leg.name}[{i}]"
            if not np.all(np.isfinite(q)):
                raise PlanError(f"{where}: non-finite joint value")
            if not kin.within_limits(q):
                raise PlanError(f"{where}: outside URDF joint limits {np.round(np.degrees(q), 1)}")
            step = float(np.max(np.abs(np.degrees(q - prev))))
            if step > max_step_deg:
                raise PlanError(f"{where}: joint step {step:.2f} deg > {max_step_deg:.2f} deg per tick")
            prev = q
            frames = kin.frames(q)
            for f in CLEARANCE_FRAMES:
                z = frames[f][2, 3]
                if z < ws["z_min_m"]:
                    raise PlanError(f"{where}: {f} at z={z:.3f} m below table clearance {ws['z_min_m']} m")
            tcp = frames["gripper_frame_link"][:3, 3]
            if leg.in_workspace and not inside_box(tcp, ws):
                raise PlanError(f"{where}: TCP {np.round(tcp, 3)} leaves the workspace box")
            ticks = cal.q_to_ticks(q)
            ticks["gripper"] = cal.gripper.to_ticks(g)
            errs = cal.check_ticks(ticks)
            if errs:
                raise PlanError(f"{where}: " + "; ".join(errs))
            leg.waypoints_ticks.append(ticks)
