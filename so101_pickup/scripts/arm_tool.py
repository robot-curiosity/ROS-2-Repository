#!/usr/bin/env python3
"""Small supervised arm utilities.

  status            read-only: torque, ticks, load, temperature, faults
  gripper-cal       read-only: record closed/open jaw ticks (move the jaw by hand, torque off)
  hold              LIVE: adopt measured positions, then enable torque on all joints
  gripper-test      LIVE: hold, then open/close the gripper gently once (arm joints held)
  release           LIVE: disable torque on ALL joints. The arm WILL FALL: support it first.
  release-arm       LIVE: disable torque on IDs 2-6 only; the base rotation (ID 1) keeps holding.
                    The arm WILL sag/fall: support it first. Used for hand-teaching.

LIVE commands require --execute and a typed confirmation with the operator present.
"""
import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from so101_pickup.arm_io import ServoIO  # noqa: E402
from so101_pickup.feetech import FeetechBus  # noqa: E402
from so101_pickup.runtime import CFG, IDS, JOINT_CAL_PATH, append_jsonl, confirm, load_joint_cal  # noqa: E402

M = CFG["motion"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["status", "gripper-cal", "hold", "gripper-test", "release", "release-arm"])
    ap.add_argument("--execute", action="store_true")
    a = ap.parse_args()
    live = a.cmd in ("hold", "gripper-test", "release", "release-arm")
    if live and not (a.execute and confirm(f"LIVE '{a.cmd}': operator present, area clear?")):
        sys.exit("not executed (needs --execute and confirmation)")
    with FeetechBus(CFG["bus"]["port"], CFG["bus"]["baudrate"]) as bus:
        io = ServoIO(bus, IDS)
        if a.cmd == "status":
            snap = {n: bus.snapshot(i) for n, i in IDS.items()}
            for n, s in snap.items():
                print(f"{n:14s} torque={s['torque_enable']} pos={s['present_position']:5d} goal={s['goal_position']:5d} "
                      f"load={s['present_load']:5d} {s['temperature_c']}C {s['voltage_v']}V status=0x{s['status']:02x}")
            append_jsonl("status.jsonl", {"servos": snap})
        elif a.cmd == "gripper-cal":
            if bus.read_u8(IDS["gripper"], 40):
                sys.exit("gripper torque is ON; cannot hand-move it (use 'release' with care, or skip)")
            input("Close the jaws fully by hand (gently), hold, press Enter")
            closed = bus.present_position(IDS["gripper"])
            input("Open the jaws as wide as is SAFE, hold, press Enter")
            opened = bus.present_position(IDS["gripper"])
            cal = load_joint_cal()
            backup = JOINT_CAL_PATH.with_suffix(f".bak-{time.strftime('%H%M%S')}.json")
            backup.write_text(JOINT_CAL_PATH.read_text())
            margin = 30 if opened > closed else -30
            cal.gripper.closed_ticks, cal.gripper.open_ticks = closed + margin // 3, opened - margin
            cal.gripper.validated, cal.gripper.note = True, f"hand-measured closed={closed} open={opened}"
            cal.save(JOINT_CAL_PATH)
            print(f"gripper closed={closed} open={opened} saved (backup {backup})")
        elif a.cmd == "hold":
            io.configure(M["arm_torque_limit"], M["gripper_torque_limit"], M["servo_accel"])
            print("engaged at measured", io.engage())
        elif a.cmd == "gripper-test":
            cal = load_joint_cal()
            io.configure(M["arm_torque_limit"], M["gripper_torque_limit"], M["servo_accel"])
            present = io.engage()
            try:
                for frac in (1.0, 0.0):
                    start, goal = present["gripper"], cal.gripper.to_ticks(frac)
                    for k in range(1, 51):
                        io.write_goals({"gripper": int(start + (goal - start) * k / 50)})
                        time.sleep(0.03)
                    time.sleep(0.8)
                    present = io.read_ticks()
                    print(f"gripper -> {frac:.0f}: cmd {goal} reached {present['gripper']}")
            except KeyboardInterrupt:
                print("cancelled; holding", io.hold())
        elif a.cmd == "release-arm":
            for n, i in IDS.items():
                if n != "shoulder_pan":
                    bus.write_u8(i, 40, 0)
            print("torque released on IDs 2-6; base (ID 1) still holding")
        elif a.cmd == "release":
            io.release()
            print("torque released on all joints")
        print(json.dumps(io.torque_enabled()))


if __name__ == "__main__":
    main()
