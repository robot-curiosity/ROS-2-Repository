#!/usr/bin/env python3
"""Supervised procedural pickup: select -> approach -> descend -> close -> lift ->
deposit -> release -> retreat.

DRY RUN (default): reads the arm's measured pose read-only (if the bus is free),
plans + preflights the full trajectory and executes it on a simulated arm.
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
import math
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
from so101_pickup.runtime import (CAMERA_CAL_PATH, CFG, IDS, append_jsonl, confirm, fresh_stable_target,  # noqa: E402
                                  kinematics, load_joint_cal, vision_state)

PAN_AXIS_X, TABLE_Z = 0.0388353, -0.0024
LEFT_ON_TABLE_PX = 25.0


def log(msg):
    line = f"{time.strftime('%H:%M:%S')} {msg}"
    print(line, flush=True)
    with open(Path(CFG["paths"]["log_dir"]) / "pickup.log", "a") as f:
        f.write(line + "\n")


def get_target(a):
    z = TABLE_Z + CFG["pickup"]["object_height_m"] / 2.0
    if a.target:
        return np.array([a.target[0] / 100 + PAN_AXIS_X, a.target[1] / 100, z]), {"source": "tape", "cm": a.target}, None
    cam = load_camera_calibration(CAMERA_CAL_PATH)
    if cam is None or not cam.validated:
        raise SystemExit("no VALIDATED camera calibration (camera/arm not yet secured+calibrated); "
                         "use --target FWD_CM LEFT_CM for a tape-measured target")
    st, why = fresh_stable_target()
    if st is None:
        raise SystemExit(f"no fresh, stable target: {why}")
    u, v = st["selection"]["center_px"]
    x, y, _ = cam.pixel_to_table(u, v)
    return np.array([x, y, z]), {"source": "vision", "px": [u, v], "conf": st["selection"]["detection"]["conf"],
                                 "frame_age_s": time.time() - st["frame_time"]}, (u, v)


def object_still_on_table(px) -> str:
    """After lift: 'yes' if the object is still detected at its original pixel spot."""
    try:
        st = vision_state()
    except Exception as exc:  # noqa: BLE001
        return f"unknown (vision unreachable: {exc})"
    if time.time() - (st.get("frame_time") or 0) > CFG["pickup"]["max_frame_age_s"]:
        return "unknown (stale frame)"
    for d in st.get("detections", []):
        cx, cy = (d["x1"] + d["x2"]) / 2, (d["y1"] + d["y2"]) / 2
        if d["conf"] >= CFG["pickup"]["min_confidence"] and math.hypot(cx - px[0], cy - px[1]) < LEFT_ON_TABLE_PX:
            return "yes"
    return "no"


def recovery_plan(io, kin, cal, start_q):
    """Open the jaws, then straight up to approach height, from the MEASURED pose."""
    ticks = io.read_ticks()
    q = np.array(cal.ticks_to_q(ticks))
    grip = cal.gripper.to_fraction(ticks["gripper"])
    p = kin.tcp_position(q)
    up = p.copy()
    up[2] = min(p[2] + CFG["pickup"]["approach_height_m"], CFG["workspace"]["z_max_m"])
    r = kin.solve(up, tilt_rad=float(math.acos(np.clip(-kin.approach_dir(q)[2], -1, 1))), wrist_roll=float(q[4]), seed=q)
    if not r.ok:
        raise PlanError(f"recovery IK failed: {r.message}")
    legs = [Leg("recover_open", "gripper", q, q, grip, 1.0, False), Leg("recover_up", "linear", q, r.q, 1.0, 1.0, False)]
    plan = PickupPlan(p, up, legs, [])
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
    a = ap.parse_args()
    if a.deposit:
        CFG["deposit"] = {"x_m": a.deposit[0] / 100 + PAN_AXIS_X, "y_m": a.deposit[1] / 100,
                          "z_m": a.deposit[2] / 100 + TABLE_Z}
    kin, cal = kinematics(), load_joint_cal()
    target, tinfo, px = get_target(a)
    log(f"target {np.round(target, 3)} m from {tinfo}")

    if a.execute:
        problems = []
        if not cal.fully_validated:
            problems.append("joint/gripper calibration not validated "
                            f"({[n for n, j in cal.joints.items() if not j.validated]}, gripper={cal.gripper.validated})")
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
        if not confirm("LIVE pickup: operator present, hand near power/E-stop, area clear?"):
            sys.exit("not executed")
        io = ServoIO(bus, IDS)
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
        if leg.name == "close" and res.grasp == "empty":
            log("grasp EMPTY (jaw closed fully): aborting, will open + retreat")
            return False
        if leg.name == "lift" and px is not None:
            verdict["left_on_table"] = object_still_on_table(px)
            log(f"post-lift vision: object still at original spot? {verdict['left_on_table']}")
            if verdict["left_on_table"] == "yes":
                return False
        return True

    res = Executor(io, cal, CFG, on_leg_done=after_leg, log=log).run(plan)
    recovery = None
    if res.stopped_in in ("close", "lift") and res.reason == "aborted by check after leg":
        try:
            recovery = Executor(io, cal, CFG, log=log).run(recovery_plan(io, kin, cal, start_q))
            log(f"recovery: {recovery.reason}")
        except PlanError as exc:
            log(f"recovery not planned ({exc}); HOLDING measured pose")

    if res.stopped_in is None:
        auto = "candidate success (grip stalled on object" + (
            ", vision: not left on table)" if verdict["left_on_table"] == "no" else ", no vision confirmation)")
        if res.grasp != "stalled":
            auto = "completed motion WITHOUT a stalled grip -> not a pickup"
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
        "calibration_source": cal.source})
    if a.execute:
        log("Arm left HOLDING with torque ON. To power down: support the arm, then "
            "scripts/arm_tool.py release --execute")
    if bus:
        bus.close()


if __name__ == "__main__":
    main()
