#!/usr/bin/env python3
"""ONE manual pickup gesture on the PHYSICAL arm, camera trigger NOT involved.

  check                     read-only: measure now, plan + validate (EEPROM limits, offset cap,
                            AND hand-verified free range from calibration/joint_mapping.json)
  hold  --execute           RAM torque limits, goal := measured position, then torque ON (all joints).
                            Reports drift 1 s later. Does not drive anywhere.
  run   --execute           re-measure, re-validate, typed confirmation, then one SLOW gesture
                            (speed scaled by --speed-scale, default 0.5). Ctrl-C / SIGTERM = cancel:
                            stop streaming, hold measured pose. Torque is left ON afterwards.

LIVE commands require all [physical] gates true in config/settings.toml.
Runs are appended to logs/gesture_runs.jsonl with mode "manual-live".
"""
import argparse
import json
import signal
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from so101_pickup.arm_io import ServoIO  # noqa: E402
from so101_pickup.config import JOINT_ORDER  # noqa: E402
from so101_pickup.executor import Executor  # noqa: E402
from so101_pickup.feetech import FeetechBus  # noqa: E402
from so101_pickup.gesture import GestureError, Limits, check_hand_range, plan_gesture  # noqa: E402
from so101_pickup.runtime import CAL_DIR, CFG, IDS, append_jsonl, confirm  # noqa: E402

G, P = CFG["gesture"], CFG["physical"]
MAPPING = CAL_DIR / "joint_mapping.json"


def log(msg):
    line = f"{time.strftime('%H:%M:%S')} {msg}"
    print(line, flush=True)
    with open(Path(CFG["paths"]["log_dir"]) / "gesture.log", "a") as f:
        f.write(line + "\n")


def validate(bus, motion):
    if not MAPPING.exists():
        raise SystemExit(f"no verified joint mapping at {MAPPING}")
    hand = json.loads(MAPPING.read_text())["hand_verified_free_range_ticks"]
    snaps = {n: bus.snapshot(i) for n, i in IDS.items()}
    limits = Limits.from_snapshots(snaps, G["limit_margin_ticks"])
    measured = {n: snaps[n]["present_position"] for n in JOINT_ORDER}
    faults = {n: snaps[n]["status"] for n in JOINT_ORDER if snaps[n]["status"]}
    if faults:
        raise SystemExit(f"servo fault bits set: {faults}")
    plan = plan_gesture(measured, limits, G, motion)
    check_hand_range(plan, hand)
    return plan, snaps


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["check", "hold", "run"])
    ap.add_argument("--execute", action="store_true")
    ap.add_argument("--speed-scale", type=float, default=0.5)
    a = ap.parse_args()
    if not 0.1 <= a.speed_scale <= 1.0:
        sys.exit("--speed-scale must be within 0.1..1.0")
    motion = dict(CFG["motion"])
    for k in ("max_vel_deg_s", "max_accel_deg_s2", "max_jerk_deg_s3"):
        motion[k] = CFG["motion"][k] * a.speed_scale
    live = a.cmd in ("hold", "run")
    if live:
        if not a.execute:
            sys.exit("live command needs --execute")
        if not all(P.values()):
            sys.exit(f"LIVE refused: physical gates not all true: {P}")

    with FeetechBus(CFG["bus"]["port"], CFG["bus"]["baudrate"]) as bus:
        io = ServoIO(bus, IDS)
        try:
            plan, snaps = validate(bus, motion)
        except GestureError as exc:
            log(f"gesture REJECTED by validation: {exc}")
            sys.exit(2)
        log(f"validated from measured pose (speed scale {a.speed_scale}):\n" + plan.summary())
        log("torque now: " + json.dumps({n: snaps[n]["torque_enable"] for n in JOINT_ORDER}))
        if a.cmd == "check":
            return

        if a.cmd == "hold":
            io.configure(CFG["motion"]["arm_torque_limit"], CFG["motion"]["gripper_torque_limit"],
                         CFG["motion"]["servo_accel"])
            before = io.engage()
            time.sleep(1.0)
            after = io.read_ticks()
            drift = {n: after[n] - before[n] for n in JOINT_ORDER}
            log(f"HOLD engaged at measured {before}; drift after 1 s {drift}; torque {io.torque_enabled()}")
            append_jsonl("gesture_runs.jsonl", {"mode": "manual-live", "action": "hold", "measured": before,
                                                "drift_1s": drift})
            return

        # run
        if not confirm("ONE slow physical gesture: approach, close, lift, open, return. Operator present, "
                       "space clear, hand on power?"):
            sys.exit("not executed")
        io.configure(CFG["motion"]["arm_torque_limit"], CFG["motion"]["gripper_torque_limit"],
                     CFG["motion"]["servo_accel"])
        start = io.engage()                 # adopt measured positions (no stale goals)
        plan, _ = validate(bus, motion)     # re-plan from the pose measured right now
        cfg = dict(CFG, motion=motion)

        def on_term(*_):
            raise KeyboardInterrupt
        signal.signal(signal.SIGTERM, on_term)
        log("executing ONE manual gesture (camera trigger not involved)")
        res = Executor(io, None, cfg, log=log).run(plan)
        end = io.read_ticks()
        outcome = "gesture completed" if res.stopped_in is None else f"stopped: {res.reason}"
        log(f"{outcome}; max tracking err {res.max_tracking_err_deg:.1f} deg; end {end}; "
            f"end-start {{n: end[n]-start[n]}} = { {n: end[n] - start[n] for n in JOINT_ORDER} }")
        append_jsonl("gesture_runs.jsonl", {"mode": "manual-live", "action": "run", "start_ticks": start,
                                            "end_ticks": end, "completed": res.completed_legs,
                                            "stopped_in": res.stopped_in, "reason": res.reason,
                                            "max_tracking_err_deg": res.max_tracking_err_deg,
                                            "speed_scale": a.speed_scale, "outcome": outcome})
        log("arm left HOLDING with torque ON")


if __name__ == "__main__":
    main()
