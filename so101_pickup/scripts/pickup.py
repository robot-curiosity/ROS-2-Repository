#!/usr/bin/env python3
"""Supervised procedural pickup: select -> approach -> descend -> close -> lift ->
deposit -> release -> retreat.

DRY RUN (default): reads the arm's measured pose read-only (if the bus is free),
plans + preflights the full trajectory and executes it on a simulated arm.
The dry run does not ask the camera whether the item is gone.
LIVE: --execute plus typed confirmation; refuses unless joint + gripper calibration
are validated, the camera calibration is validated (when using vision) and a deposit
pose is configured.

  ~/robot-arm/.venv/bin/python scripts/pickup.py                       # dry run, target from vision
  ~/robot-arm/.venv/bin/python scripts/pickup.py --target 18 3         # dry run, tape target (fwd,left cm)
  ~/robot-arm/.venv/bin/python scripts/pickup.py --execute             # LIVE, operator present

Ctrl-C at any time: stops streaming and holds the MEASURED pose (torque stays on).
Outcomes are appended to logs/attempts.jsonl. A pickup is recorded as successful only
from the operator's own observation; the software verdict is at best "candidate".
"""
import argparse
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from so101_pickup.arm_io import ServoIO, SimIO  # noqa: E402
from so101_pickup.camera_calib import load_camera_calibration  # noqa: E402
from so101_pickup.executor import Executor  # noqa: E402
from so101_pickup.feetech import BusError, FeetechBus  # noqa: E402
from so101_pickup.hardware_lock import HardwareLocked  # noqa: E402
from so101_pickup.planner import Leg, PickupPlan, PlanError, interpolate_leg, plan_pickup, preflight  # noqa: E402
from so101_pickup.pickup_checks import (arm_moved, left_on_table, limit_to_calibration, outside_limits,  # noqa: E402
                                        watch_reachable)
from so101_pickup.runtime import (CAMERA_CAL_PATH, CFG, IDS, SURFACE_PATH, append_jsonl, confirm,  # noqa: E402
                                  kinematics, load_joint_cal, vision_state)
from so101_pickup.surface import SurfaceError, load as load_surface  # noqa: E402

PAN_AXIS_X = 0.0388353
MOVED_M = 0.015              # item moved more than this between planning and the typed yes: plan again


def log(msg):
    line = f"{time.strftime('%H:%M:%S')} {msg}"
    print(line, flush=True)
    with open(Path(CFG["paths"]["log_dir"]) / "pickup.log", "a") as f:
        f.write(line + "\n")


def get_target(a, surface):
    z = surface.z_m + CFG["pickup"]["object_height_m"] / 2.0
    if a.target:
        return np.array([a.target[0] / 100 + PAN_AXIS_X, a.target[1] / 100, z]), {"source": "tape", "cm": a.target}, None
    cam = load_camera_calibration(CAMERA_CAL_PATH)
    if cam is None or not cam.validated:
        raise SystemExit("no VALIDATED camera calibration (camera/arm not yet secured+calibrated); "
                         "use --target FWD_CM LEFT_CM for a tape-measured target")
    if not surface.fits(cam):
        raise SystemExit("the camera was calibrated before the arm's height was measured or changed; run aim_session.py tags (or camera) again")
    seen, why = watch_reachable(vision_state, cam, CFG)
    if seen is None:
        raise SystemExit(f"no fresh, stable target within reach: {why}")
    det, (x, y), frame_time = seen
    return np.array([x, y, z]), {"source": "vision", "px": [det.cx, det.cy], "conf": det.conf,
                                 "frame_age_s": time.time() - frame_time}, (det.cx, det.cy)


def recovery_plan(io, kin, cal, up_q):
    """Open the jaws, then go to the raised pose `up_q` of the plan. Joint moves from the MEASURED pose, held inside the
    limits: following a straight line from a pose that sagged a few degrees was refused every time in simulation."""
    ticks = io.read_ticks()
    q = np.clip(np.array(cal.ticks_to_q(ticks)), kin.lower, kin.upper)
    grip = float(np.clip(cal.gripper.to_fraction(ticks["gripper"]), 0.0, 1.0))
    legs = [Leg("recover_open", "gripper", q, q, grip, 1.0, False), Leg("recover_up", "joint", q, up_q, 1.0, 1.0, False)]
    plan = PickupPlan(kin.tcp_position(q), kin.tcp_position(up_q), legs, [])
    for leg in legs:
        interpolate_leg(leg, kin, CFG)
    preflight(plan, kin, cal, CFG)
    return plan


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--execute", action="store_true", help="LIVE motion (operator present)")
    ap.add_argument("--target", nargs=2, type=float, metavar=("FWD_CM", "LEFT_CM"))
    ap.add_argument("--deposit", nargs=3, type=float, metavar=("FWD_CM", "LEFT_CM", "UP_CM"),
                    help="tape-measured deposit point (overrides config [deposit])")
    ap.add_argument("--item-cm", type=float, help="height of the item (overrides object_height_m)")
    ap.add_argument("--lower-cm", type=float, help="jaw tips this far below the item's middle (overrides grasp_height_offset_m)")
    a = ap.parse_args()
    if a.item_cm is not None:
        CFG["pickup"]["object_height_m"] = a.item_cm / 100
    if a.lower_cm is not None:
        CFG["pickup"]["grasp_height_offset_m"] = -a.lower_cm / 100
    kin, cal = kinematics(), load_joint_cal()
    try:
        surface = load_surface(SURFACE_PATH, cal)
    except SurfaceError as exc:
        raise SystemExit(f"{exc}")
    surface.apply(CFG)
    log(f"{surface}")
    if a.deposit:
        CFG["deposit"] = {"x_m": a.deposit[0] / 100 + PAN_AXIS_X, "y_m": a.deposit[1] / 100,
                          "z_m": a.deposit[2] / 100 + surface.z_m}
    limit_to_calibration(kin, cal)
    target, tinfo, px = get_target(a, surface)
    log(f"target {np.round(target, 3)} m from {tinfo}")
    log(f"that is {(target[0] - PAN_AXIS_X) * 100:.1f} cm forward and {target[1] * 100:+.1f} cm left; item "
        f"{CFG['pickup']['object_height_m'] * 100:g} cm high, jaw tips "
        f"{(target[2] - surface.z_m + CFG['pickup']['grasp_height_offset_m']) * 100:.1f} cm above the table")

    if a.execute:
        problems = []
        if not cal.fully_validated:
            problems.append("joint/gripper calibration not validated "
                            f"({[n for n, j in cal.joints.items() if not j.validated]}, gripper={cal.gripper.validated})")
        jaw = CFG["jaw"]["fitted"]
        if not CFG["jaws"][jaw].get("measured", False):
            problems.append(f"the values for the jaw {jaw!r} are not measured yet ([jaws.{jaw}] in settings.toml, cad/README.md)")
        if problems:
            raise SystemExit("LIVE refused: " + "; ".join(problems))

    # Live: measured start pose. Dry run: nominal pose; the servo bus is never opened.
    bus = start_ticks = None
    if a.execute:
        try:
            bus = FeetechBus(CFG["bus"]["port"], CFG["bus"]["baudrate"])
            start_ticks = ServoIO(bus, IDS).read_ticks()
            log(f"measured start ticks {start_ticks}")
        except (BusError, HardwareLocked, OSError) as exc:
            raise SystemExit(f"cannot open bus for live run: {exc}")
    if start_ticks is None:
        start_q, start_grip = np.zeros(5), 0.0
    else:
        start_q, start_grip = np.array(cal.ticks_to_q(start_ticks)), cal.gripper.to_fraction(start_ticks["gripper"])

    bad = outside_limits(start_q, kin)
    if bad:
        bus.close()
        raise SystemExit("the arm starts outside its limits: " + "; ".join(bad) + ". Turn that joint back by hand, then try again")

    try:
        plan = plan_pickup(target, start_q, start_grip, kin, cal, CFG)
    except PlanError as exc:
        log(f"PLAN REJECTED: {exc}")
        append_jsonl("attempts.jsonl", {"mode": "live" if a.execute else "dry", "target_m": target.tolist(),
                                        "target_info": tinfo, "outcome": f"plan rejected: {exc}"})
        if bus:
            bus.close()
        sys.exit(2)
    log("PLAN OK (preflight passed for every waypoint)\n" + plan.summary())

    if a.execute:
        if not confirm(f"{surface}. LIVE pickup: that still true, operator present, hand near power/E-stop, area clear?"):
            sys.exit("not executed")
        io = ServoIO(bus, IDS)
        # Planning and the typed yes take a while; the limp arm or the item may have moved since.
        if px is not None:
            now_at = get_target(a, surface)[0]
            moved = float(np.linalg.norm(now_at - target))
            if moved > MOVED_M:
                bus.close()
                raise SystemExit(f"the item is now {moved * 100:.1f} cm from where it was planned; run this again")
        moved = arm_moved(start_ticks, io.read_ticks())
        if moved:
            bus.close()
            raise SystemExit(f"the arm moved since it was planned ({moved}); nothing was switched on, run this again")
        io.configure(CFG["motion"]["arm_torque_limit"], CFG["motion"]["gripper_torque_limit"], CFG["motion"]["servo_accel"])
        io.engage()
    else:
        ids = IDS
        sim_start = start_ticks or plan.legs[0].waypoints_ticks[0]
        io = SimIO(ids, sim_start, tau_s=0.05, gripper_block_ticks=None)
        io.engage()
        sim_grip = cal.gripper.to_ticks(0.35)  # simulate an object stopping the jaw
        io.gripper_block = sim_grip if cal.gripper.open_ticks > cal.gripper.closed_ticks else None

    verdict = {"left_on_table": None}

    def after_leg(leg, res):
        if leg.name == "descend":
            tip = kin.tcp_position(np.array(cal.ticks_to_q(io.read_ticks())))
            off = (tip - kin.tcp_position(leg.q_to)) * 1000
            log(f"jaw tip is off its planned place by {off[0]:+.0f} mm forward, {off[1]:+.0f} left, {off[2]:+.0f} up")
        if leg.name == "close" and res.grasp == "empty":
            # Not proof: on Dec 24 a held paper ball stopped the jaw at 2.7 percent, empty was 1.6. Opening here would
            # drop it, so lift and look. The jaw keeps its closed command.
            log("jaw closed almost fully: a thin or soft item, or nothing. Lifting to find out")
        if leg.name == "lift" and px is not None and a.execute:    # a dry run leaves the real item where it is
            verdict["left_on_table"] = left_on_table(vision_state, px, CFG, load_camera_calibration(CAMERA_CAL_PATH))
            log(f"post-lift vision: object still at original spot? {verdict['left_on_table']}")
            if verdict["left_on_table"] == "yes":
                return False
        return True

    res = Executor(io, cal, CFG, on_leg_done=after_leg, log=log).run(plan)
    recovery = None
    if res.stopped_in == "lift" and res.reason == "aborted by check after leg":
        try:
            up_q = next(leg for leg in plan.legs if leg.name == "lift").q_to
            recovery = Executor(io, cal, CFG, log=log).run(recovery_plan(io, kin, cal, up_q))
            log(f"recovery: {recovery.reason}")
        except PlanError as exc:
            log(f"recovery not planned ({exc}); HOLDING measured pose")

    if res.stopped_in is None:
        jaw = "grip stalled on object" if res.grasp == "stalled" else "jaw almost closed: thin item or nothing"
        gone = verdict["left_on_table"] == "no"
        auto = ("candidate success" if gone or res.grasp == "stalled" else "NOT KNOWN whether it held anything") + (
            f" ({jaw}, {'vision: not left on table' if gone else 'no vision confirmation'})")
    else:
        auto = f"stopped in {res.stopped_in}: {res.reason}"
    log(f"RESULT ({'LIVE' if a.execute else 'DRY RUN'}): {auto}; max tracking err {res.max_tracking_err_deg:.1f} deg")

    observed = None
    if a.execute:
        try:
            observed = input("OPERATOR: what did you SEE? (e.g. 'lifted+deposited', 'missed', 'dropped'): ").strip()
        except EOFError:
            observed = None
    append_jsonl("attempts.jsonl", {
        "mode": "live" if a.execute else "dry", "target_m": target.tolist(), "target_info": tinfo,
        "completed_legs": res.completed_legs, "stopped_in": res.stopped_in, "reason": res.reason,
        "grasp": res.grasp, "grip_gap_deg": res.grip_gap_deg, "left_on_table": verdict["left_on_table"],
        "max_tracking_err_deg": res.max_tracking_err_deg, "auto_verdict": auto,
        "recovery": recovery.reason if recovery else None, "operator_observation": observed,
        "calibration_source": cal.source, "jaw": CFG["jaw"]["fitted"], "base_above_surface_m": round(surface.height_m, 4)})
    if a.execute:
        log("Arm left HOLDING with torque ON. To power down: support the arm, then "
            "scripts/arm_tool.py release --execute")
    if bus:
        bus.close()
    elif res.stopped_in is not None:
        sys.exit(3)         # a dry run that did not finish must not lead to a live one


if __name__ == "__main__":
    main()
