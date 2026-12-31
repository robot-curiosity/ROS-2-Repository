#!/usr/bin/env python3
"""The aiming session with as little typing as possible. Lay docs/placement_sheet.pdf in front of the arm first.

  $PY scripts/aim_session.py camera    arm power off. Item on spots 1 to 9, Enter at each. Fits and saves.
  $PY scripts/aim_session.py tags      instead of `camera`, with docs/tag_sheet.pdf under the arm: one look, no item, arm power off.
                                       After that `pick` looks again by itself, so a moved camera needs nothing.
  $PY scripts/aim_session.py where     arm power off. Says where the camera thinks the item is, to compare with the sheet or a ruler.
  $PY scripts/aim_session.py arm       12 V on, motors limp. Jaw tips on spots 1 to 9, Enter at each. Fits, then the jaw range.
                                       Says so and stops if the arm is already calibrated (--redo to do it again).
  $PY scripts/aim_session.py pick      dry run of a pickup the detector aims; then, only if you type yes, the real one.

It uses calibrate_camera.py, verify_fk.py, arm_tool.py and pickup.py; their limits and confirmations are unchanged, and it does not
open the servo lock. At a spot: Enter = save, r = redo the previous spot, q = stop.
"""
import argparse
import json
import math
import os
import subprocess
import sys
import tempfile
import time
import urllib.request
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))

# (cm forward of the pan axis, cm left), numbered as on the sheet. Every third is held back as a check by both fits.
SPOTS = [(14, 9), (14, -9), (14, 0), (24, 9), (24, -9), (19, -9), (19, 9), (24, 0), (19, 0)]
DEPOSIT = ("16", "-10", "1.5")        # on Dec 30 the ball rolled 5 to 8 cm when let go at 4 cm, about 4 cm at 1.5
MIN_MOVE_PX = 15.0
MIN_TIP_CM = 0.9            # jaw tips above the table; lower has not been tried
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


def start_camera():
    env = dict(os.environ, LENS_POSITION=os.environ.get("LENS_POSITION", "1.5"))
    for script in ("start_camera.sh", "start_vision.sh"):
        subprocess.run([str(HERE / script)], env=env, check=True)


def camera(a):
    import calibrate_camera as cc
    start_camera()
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


def grab_frames(folder, count=6, timeout_s=10.0):
    """New pictures from the detector's preview. It repeats its last picture first, so that one is skipped."""
    from so101_pickup.runtime import CFG
    end = time.time() + timeout_s
    got = -1
    with urllib.request.urlopen(f"http://127.0.0.1:{CFG['vision']['http_port']}/stream.mjpg", timeout=timeout_s) as r:
        while got < count and time.time() < end:
            line = r.readline()
            if not line:
                break
            if line.lower().startswith(b"content-length:"):
                size = int(line.split(b":")[1])
                r.readline()
                jpg = r.read(size)
                got += 1
                if got:
                    (Path(folder) / f"{got:02d}.jpg").write_bytes(jpg)
    if got < count:
        raise OSError(f"only {max(got, 0)} new pictures in {timeout_s:.0f} s")


def see_tags():
    """(size, [{id: corners}, ...]). OpenCV is only in the vision container."""
    with tempfile.TemporaryDirectory() as d:
        os.chmod(d, 0o755)
        grab_frames(d)
        out = subprocess.run([str(HERE / "in_vision_container.sh"), "calib_tools.py", "tags", "/data"],
                             env=dict(os.environ, DATA=d), capture_output=True, text=True, timeout=180)
    if out.returncode:
        raise OSError(out.stderr.strip()[-300:] or "tag reader failed")
    r = json.loads(out.stdout.strip().splitlines()[-1])
    return r["size"], r["frames"]


def scan(item_cm):
    """One look at the sheet -> (calibration, details), or stop with the reason. Saves nothing."""
    import calibrate_camera as cc
    from so101_pickup import tag_sheet as ts
    item_cm = item_cm or cc.CFG["pickup"]["object_height_m"] * 100
    print(f"for an item {item_cm:g} cm high")
    try:
        size, frames = see_tags()
        cal, info = ts.calibrate(ts.combine(frames), size, cc.plane_z(), item_cm / 100)
    except (ts.TagError, OSError, subprocess.SubprocessError, ValueError) as exc:
        sys.exit(f"tags: {exc}. Whole sheet in view and lit? Arm out of the way? Nothing was changed")
    print(f"{len(info['used'])} tags used{', did not fit: ' + str(info['dropped']) if info['dropped'] else ''}. Camera: "
          f"{info['forward_cm']:.0f} cm forward of the arm's turning axis, {info['left_cm']:.0f} left, {info['up_cm']:.0f} above "
          f"the table, {info['down_deg']:.0f} degrees down. Tags left out of the fit are found within {cal.holdout_max_m * 1000:.1f} mm")
    if not cal.validated:
        sys.exit("NOT good enough: " + "; ".join(cal.notes[1:]) + ". Is the paper flat? Nothing was changed")
    cal.notes.append(ts.item_note(item_cm))
    return cal, info


def tags(a):
    import calibrate_camera as cc
    import numpy as np
    from so101_pickup import tag_sheet as ts
    start_camera()
    cal, _ = scan(a.item_cm)
    old = cc.load_camera_calibration(cc.CAMERA_CAL_PATH)
    if old is not None and not ts.is_from_tags(old):
        if cc.load_points():
            d = ts.compare(cal, cc.load_points())
            print("Against the item spots measured before (forward, left, mm):", np.round(d).astype(int).tolist())
            print(f"  average {d.mean(0)[0]:+.0f} forward, {d.mean(0)[1]:+.0f} left; largest {np.linalg.norm(d, axis=1).max():.0f} mm. "
                  "Only means something if camera and arm have not moved since; then expect under 10.")
        if input("Use the tags from now on? The old calibration is kept beside it. Type 'yes': ").strip() != "yes":
            sys.exit("not saved")
        set_aside(cc.CAMERA_CAL_PATH)
    cal.save(cc.CAMERA_CAL_PATH)
    print(f"saved {cc.CAMERA_CAL_PATH}")


def look_again(a):
    """If the camera was calibrated from tags, do it again now: the camera may have moved. Returns the item height in cm, if known."""
    import calibrate_camera as cc
    from so101_pickup import tag_sheet as ts
    old = cc.load_camera_calibration(cc.CAMERA_CAL_PATH)
    if ts.is_from_tags(old):
        cal = scan(a.item_cm or ts.item_cm_of(old))[0]
        cal.save(cc.CAMERA_CAL_PATH)
        return ts.item_cm_of(cal)
    return a.item_cm


def where(a):
    import calibrate_camera as cc
    from so101_pickup.pickup_checks import watch_reachable
    from so101_pickup.runtime import item_angle, vision_state
    look_again(a)
    cam = cc.load_camera_calibration(cc.CAMERA_CAL_PATH)
    if cam is None or not cam.validated:
        sys.exit("no camera calibration yet: run `tags` or `camera` first")
    while input("Item down, hands away, then Enter (q = stop): ").strip().lower() != "q":
        seen, why = watch_reachable(vision_state, cam, cc.CFG)
        if seen is None:
            print(f"  nothing to aim at: {why}")
            continue
        det, (x, y), _ = seen
        f, left = (x - cc.PAN_AXIS_X) * 100, y * 100
        n = min(range(len(SPOTS)), key=lambda i: math.dist((f, left), SPOTS[i]))
        print(f"  {f:.1f} cm forward, {abs(left):.1f} cm {'left' if left >= 0 else 'right'} (confidence {det.conf:.2f}). "
              f"Nearest printed spot is {n + 1}, {math.dist((f, left), SPOTS[n]):.1f} cm away")
        axis, no = item_angle(det.cx, det.cy, cam)
        print(f"  {axis or 'no direction: ' + no}")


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
    item_cm = look_again(a)
    cmd = [sys.executable, str(HERE / "pickup.py"), "--deposit", *DEPOSIT]
    if item_cm:             # the same height for the camera and the arm; tips 1 cm below the middle, as in the picks of Dec 30
        cmd += ["--item-cm", f"{item_cm:g}", "--lower-cm", f"{min(1.0, max(0.0, item_cm / 2 - MIN_TIP_CM)):g}"]
    cmd += ["--turn"] if a.turn else []
    if subprocess.run(cmd).returncode:
        sys.exit("dry run refused; the arm was not moved")
    print("\nCompare 'cm forward' and 'cm left' above with where the item really is. More than about 1 cm off: answer no.")
    if input("Real pickup now? Someone at the 12 V switch, everyone clear. Type 'yes': ").strip() != "yes":
        sys.exit("not executed")
    sys.exit(subprocess.run([*cmd, "--execute"]).returncode)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["camera", "tags", "where", "arm", "pick"])
    ap.add_argument("--item-cm", type=float, help="tags, where, pick: height of the item as it lies there "
                    "(default: what `tags` used, else object_height_m in the settings)")
    ap.add_argument("--turn", action="store_true", help="pick: turn the wrist to a long item (docs/WRIST_TURN.md)")
    ap.add_argument("--redo", action="store_true", help="arm: calibrate again even if already done")
    args = ap.parse_args()
    {"camera": camera, "tags": tags, "where": where, "arm": arm, "pick": pick}[args.cmd](args)
