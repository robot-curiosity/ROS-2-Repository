#!/usr/bin/env python3
"""The aiming session with as little typing as possible. Lay docs/placement_sheet.pdf in front of the arm first.

  $PY scripts/aim_session.py camera    arm power off. Item on spots 1 to 9, Enter at each. Fits and saves.
  $PY scripts/aim_session.py arm       12 V on, motors limp. Jaw tips on spots 1 to 9, Enter at each. Fits, then the jaw range.
                                       Says so and stops if the arm is already calibrated (--redo to do it again).
  $PY scripts/aim_session.py pick      dry run of a pickup the detector aims; then, only if you type yes, the real one.

It uses calibrate_camera.py, verify_fk.py, arm_tool.py and pickup.py; their limits and confirmations are unchanged, and it does not
open the servo lock. At a spot: Enter = save, r = redo the previous spot, q = stop.
"""
import argparse
import math
import os
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))

# (cm forward of the pan axis, cm left), numbered as on the sheet. Every third is held back as a check by both fits.
SPOTS = [(14, 9), (14, -9), (14, 0), (24, 9), (24, -9), (19, -9), (19, 9), (24, 0), (19, 0)]
DEPOSIT = ("16", "-10", "4")
MIN_MOVE_PX = 15.0
# The lean must vary, or the fit cannot tell the elbow from the wrist (simulated worst tip error 17 mm instead of 6).
LEANS = ["jaw tips on it, gripper as upright as it goes", "jaw tips on it, gripper leaned well over"]


def walk(prompts, save, undo, ask=input):
    """Visit every spot. save(i, spot) returns None when stored, else why not. False if stopped early."""
    i = 0
    while i < len(SPOTS):
        key = ask(f"Spot {i + 1} of {len(SPOTS)}: {prompts[i % len(prompts)]} [Enter / r / q] ").strip().lower()
        if key == "q":
            return False
        if key == "r":
            if i:
                undo()
                i -= 1
            continue
        if key:
            print("  Enter, r or q")
            continue
        problem = save(i, SPOTS[i])
        if problem:
            print(f"  NOT saved: {problem}. Try this spot again.")
        else:
            i += 1
    return True


def others(state, min_conf):
    """Centres of confident detections outside the selected box (parts of the item itself do not count)."""
    s = state["selection"]["detection"]
    centres = [((d["x1"] + d["x2"]) / 2, (d["y1"] + d["y2"]) / 2) for d in state.get("detections", []) if d["conf"] >= min_conf]
    return [(round(x), round(y)) for x, y in centres if not (s["x1"] <= x <= s["x2"] and s["y1"] <= y <= s["y2"])]


def set_aside(path):
    if path.exists():
        path.rename(path.with_name(f"{path.stem}.{time.strftime('%Y%m%d-%H%M%S')}{path.suffix}"))


def drop_last_line(path):
    path.write_text("".join(path.read_text().splitlines(keepends=True)[:-1]))


def camera(a):
    import calibrate_camera as cc
    env = dict(os.environ, LENS_POSITION=os.environ.get("LENS_POSITION", "1.5"))
    for script in ("start_camera.sh", "start_vision.sh"):
        subprocess.run([str(HERE / script)], env=env, check=True)
    set_aside(cc.PTS)
    print("Arm out of the picture, ONE item in view. Use a paper ball of 5 to 7 cm, or an empty can lying down.")
    last = []

    def save(i, spot):
        st, why = cc.fresh_stable_target()
        if st is None:
            return why
        px = st["selection"]["center_px"]
        extra = others(st, cc.CFG["pickup"]["min_confidence"])
        if extra:
            return f"the detector also sees something at pixel {extra}. Cover it or take it away"
        if last and math.dist(px, last[-1]) < MIN_MOVE_PX:
            return "the detector still sees the same place. Something else in view may look like litter"
        cc.save_point(px, spot, st["selection"]["detection"]["conf"])
        last.append(px)

    def undo():
        last.pop()
        drop_last_line(cc.PTS)

    if not walk(["item on it, hands away"], save, undo):
        sys.exit("stopped, nothing fitted")
    cc.fit()


def arm(a):
    import verify_fk as vf
    cal = vf.load_joint_cal()
    if cal.fully_validated and not a.redo:
        print(f"already calibrated ({cal.source}, {cal.created}); nothing to do")
        return
    if a.redo or not all(j.validated for j in cal.joints.values()):
        set_aside(vf.PTS)
        with vf.FeetechBus(vf.CFG["bus"]["port"], vf.CFG["bus"]["baudrate"]) as bus:
            if any(bus.read_u8(i, 40) for i in vf.IDS.values()):
                sys.exit("a motor is stiff. Support the arm, then: arm_tool.py release --execute")
            print("Jaws nearly closed. Hold the point between the two tips on the spot, touching the sheet.")
            done = walk(LEANS, lambda i, s: vf.add_point(bus, *s, 0), lambda: drop_last_line(vf.PTS))
        if not done:
            sys.exit("stopped, nothing fitted")
        vf.fit(vf.kinematics(), cal, vf.load_points())
        if not all(j.validated for j in vf.load_joint_cal().joints.values()):
            sys.exit("arm calibration NOT saved")
    if a.redo or not cal.gripper.validated:
        subprocess.run([sys.executable, str(HERE / "arm_tool.py"), "gripper-cal"], check=True)


def pick(a):
    cmd = [sys.executable, str(HERE / "pickup.py"), "--deposit", *DEPOSIT]
    if subprocess.run(cmd).returncode:
        sys.exit("dry run refused; the arm was not moved")
    print("\nCompare the target above with where the item really is (metres from the model origin: forward + 0.039, left).")
    if input("Real pickup now? Someone at the 12 V switch, everyone clear. Type 'yes': ").strip() != "yes":
        sys.exit("not executed")
    sys.exit(subprocess.run([*cmd, "--execute"]).returncode)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["camera", "arm", "pick"])
    ap.add_argument("--redo", action="store_true", help="arm: calibrate again even if already done")
    args = ap.parse_args()
    {"camera": camera, "arm": arm, "pick": pick}[args.cmd](args)
