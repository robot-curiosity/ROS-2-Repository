#!/usr/bin/env python3
"""READ-ONLY live joint monitor for verifying ID mapping, directions and zero.

Never writes to the bus (no torque change). Move joints BY HAND (torque-off joints
only) and watch which row changes and in which direction.

  ~/robot-arm/.venv/bin/python scripts/joint_probe.py            # live table
  ~/robot-arm/.venv/bin/python scripts/joint_probe.py --once     # one reading
  ~/robot-arm/.venv/bin/python scripts/joint_probe.py --init-hypothesis
        # write calibration/joints.json from EEPROM limits, ALL joints validated=false

Expected URDF directions (so101_new_calib) to check against, from FK:
  shoulder_pan  +  : TCP swings toward -Y (to the arm's right when looking along +X)
  shoulder_lift +  : upper arm tips forward/down (TCP moves +X then down)
  elbow_flex    +  : forearm folds down (TCP lowers)
  wrist_flex    +  : gripper tips down
  zero pose (all 0): upper arm vertical-ish, forearm horizontal, gripper pointing +X
                     (TCP at x=0.391, y=0, z=0.227 m)
"""
import argparse
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from so101_pickup.config import ARM_JOINTS, JOINT_ORDER  # noqa: E402
from so101_pickup.feetech import FeetechBus  # noqa: E402
from so101_pickup.joints import ArmCalibration, hypothesis_from_eeprom  # noqa: E402
from so101_pickup.runtime import CFG, IDS, JOINT_CAL_PATH, append_jsonl, kinematics  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--once", action="store_true")
    ap.add_argument("--init-hypothesis", action="store_true")
    a = ap.parse_args()
    kin = kinematics()
    with FeetechBus(CFG["bus"]["port"], CFG["bus"]["baudrate"]) as bus:
        if a.init_hypothesis:
            if JOINT_CAL_PATH.exists():
                sys.exit(f"{JOINT_CAL_PATH} exists; not overwriting")
            snaps = {n: bus.snapshot(i) for n, i in IDS.items()}
            hypothesis_from_eeprom(snaps).save(JOINT_CAL_PATH)
            print(f"wrote UNVALIDATED hypothesis {JOINT_CAL_PATH}")
            return
        cal = ArmCalibration.load(JOINT_CAL_PATH) if JOINT_CAL_PATH.exists() else None
        torque = {n: bus.read_u8(i, 40) for n, i in IDS.items()}
        start = None
        while True:
            ticks = {n: bus.present_position(i) for n, i in IDS.items()}
            start = start or dict(ticks)
            lines = [f"{'joint':14s} id torque  ticks   d_ticks   angle_deg(cal)"]
            for n in JOINT_ORDER:
                ang = ""
                if cal and n in cal.joints:
                    ang = f"{np.degrees(cal.joints[n].to_rad(ticks[n])):8.1f}"
                elif cal and n == "gripper":
                    ang = f"open={cal.gripper.to_fraction(ticks[n]):.2f}"
                lines.append(f"{n:14s} {IDS[n]:2d}  {'ON ' if torque[n] else 'off'}  {ticks[n]:5d}  "
                             f"{ticks[n]-start[n]:+6d}   {ang}")
            if cal:
                q = cal.ticks_to_q(ticks)
                lines.append(f"FK TCP (base frame, m; valid only if calibration is right): "
                             f"{np.round(kin.tcp_position(q), 3)}")
            out = "\n".join(lines)
            if a.once:
                print(out)
                append_jsonl("joint_probe.jsonl", {"ticks": ticks})
                return
            print("\033[2J\033[H" + out + "\n(Ctrl-C to quit; read-only)", flush=True)
            time.sleep(0.2)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
