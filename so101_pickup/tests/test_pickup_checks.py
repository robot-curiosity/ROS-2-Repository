"""pickup.py: choosing a reachable item, the checks before and after the lift, and whole runs on a simulated arm."""
import json
import math
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from so101_pickup import pickup_checks as pc
from so101_pickup.config import ARM_JOINTS, load_config
from so101_pickup.joints import ArmCalibration, GripperCal, JointCal
from so101_pickup.kinematics import SO101Kinematics
from so101_pickup.planner import PlanError, plan_pickup
from so101_pickup.selection import Detection, drop_parts

ROOT = Path(__file__).resolve().parents[1]
CFG = load_config()
CFG["deposit"] = {"x_m": 0.199, "y_m": -0.10, "z_m": 0.0376}


class Cam:
    """1 px = 1 mm: u is left (from 500), v is forward."""
    def pixel_to_table(self, u, v):
        return v / 1000, (500 - u) / 1000, 0.0


def box(x, y, conf=0.9, half=20):
    u, v = 500 - y * 1000, x * 1000
    return {"x1": u - half, "y1": v - half, "x2": u + half, "y2": v + half, "conf": conf, "cls": 0}


class Clock:
    t = 100.0

    def __call__(self):
        return self.t

    def sleep(self, s):
        self.t += s


def camera(clock, dets, fps=5.0):
    """A detector that publishes `dets(frame_id)` at `fps`."""
    def read():
        k = int(clock.t * fps)
        return {"frame_id": k, "frame_time": k / fps, "error": "", "detections": dets(k)}
    return read


def watch(dets, **kw):
    c = Clock()
    return pc.watch_reachable(camera(c, dets), Cam(), CFG, clock=c, sleep=c.sleep, **kw)


# ---------------------------------------------------------------- which item
def test_item_in_reach_wins_over_a_surer_hit_out_of_reach():
    seen, _ = watch(lambda k: [box(0.60, 0.30, conf=0.97), box(0.20, 0.03, conf=0.6)])
    assert seen[1] == pytest.approx((0.20, 0.03))


def test_item_at_the_drop_point_is_not_picked_again():
    seen, why = watch(lambda k: [box(0.20, -0.11)])
    assert seen is None and "at the drop point" in why


def test_refusal_says_what_was_seen_and_where():
    seen, why = watch(lambda k: [box(0.60, 0.30)])
    assert seen is None and "(60, 30) cm outside the reach box" in why


def test_the_sheet_under_the_ball_is_not_a_target_and_not_a_leftover():
    ball = box(0.20, 0.03)
    sheet = box(0.19, 0.0, conf=0.95, half=110)
    seen, _ = watch(lambda k: [sheet, ball])
    assert seen[1] == pytest.approx((0.20, 0.03))
    seen, why = watch(lambda k: [sheet])
    assert seen is None and "too big" in why
    c = Clock()
    px = ((sheet["x1"] + sheet["x2"]) / 2, (sheet["y1"] + sheet["y2"]) / 2)
    assert pc.left_on_table(camera(c, lambda k: [sheet]), px, CFG, Cam(), clock=c, sleep=c.sleep) == "no"


def test_moving_item_and_frozen_picture_are_refused():
    assert watch(lambda k: [box(0.15 + 0.03 * (k % 4), 0.0)])[0] is None
    c = Clock()
    frozen = {"frame_id": 1, "frame_time": 100.0, "error": "", "detections": [box(0.2, 0.0)]}
    assert pc.watch_reachable(lambda: frozen, Cam(), CFG, clock=c, sleep=c.sleep)[0] is None


def test_cap_inside_the_bottle_box_is_dropped_but_neighbours_stay():
    bottle, cap, other = Detection(0, 0, 100, 40, 0.8), Detection(85, 10, 102, 30, 0.95), Detection(90, 35, 150, 80, 0.7)
    assert drop_parts([cap, bottle, other]) == [bottle, other]
    assert drop_parts([bottle, bottle]) == [bottle, bottle]      # equal boxes do not remove each other


# ---------------------------------------------------------------- after the lift
@pytest.mark.parametrize("dets, answer", [
    (lambda k: [box(0.2, 0.0)], "yes"),
    (lambda k: [], "no"),
    (lambda k: [box(0.2, 0.0)] if k % 3 == 0 else [], "no"),            # one false hit is not an item
])
def test_left_on_table_needs_most_pictures(dets, answer):
    c = Clock()
    assert pc.left_on_table(camera(c, dets), (500, 200), CFG, clock=c, sleep=c.sleep) == answer


def test_left_on_table_ignores_pictures_from_before_the_lift_ended():
    c = Clock()
    old = {"frame_id": 1, "frame_time": 99.9, "error": "", "detections": [box(0.2, 0.0)]}
    assert pc.left_on_table(lambda: old, (500, 200), CFG, clock=c, sleep=c.sleep).startswith("unknown")


# ---------------------------------------------------------------- arm
def make_cal():
    """Limits 40 ticks (3.5 deg) inside the model's, as joint_probe.py writes them."""
    kin = SO101Kinematics(CFG["paths"]["urdf"])
    joints = {n: JointCal(n, i + 1, 2048, 1, round(2048 + math.degrees(kin.lower[i]) * 4096 / 360) + 40,
                          round(2048 + math.degrees(kin.upper[i]) * 4096 / 360) - 40, True)
              for i, n in enumerate(ARM_JOINTS)}
    return kin, ArmCalibration(joints, GripperCal(6, 2040, 3300, True), "test", "now")


def test_plan_uses_the_arms_own_limits():
    kin, cal = make_cal()
    target = (0.16 + 0.0388, 0.06, 0.0276)
    start = np.radians([0, 0, 0, 0, -90])        # wrist as on Dec 30
    with pytest.raises(PlanError, match="wrist_flex .* outside soft limits"):
        plan_pickup(target, start, 0.0, kin, cal, CFG)
    pc.limit_to_calibration(kin, cal)
    plan_pickup(target, start, 0.0, kin, cal, CFG)


def test_start_pose_and_moved_arm_are_named():
    kin, cal = make_cal()
    pc.limit_to_calibration(kin, cal)
    assert pc.outside_limits(np.zeros(5), kin) == []
    assert "elbow_flex is at 97 deg" in pc.outside_limits(np.radians([0, 0, 97, 0, 0]), kin)[0]
    here = {n: 2048 for n in ARM_JOINTS} | {"gripper": 2100}
    assert pc.arm_moved(here, dict(here, gripper=3000, elbow_flex=2060)) is None
    assert pc.arm_moved(here, dict(here, elbow_flex=2148)) == "elbow_flex by 8.8 deg"


# ---------------------------------------------------------------- whole program, simulated arm
RUN = """
import json, sys, time
sys.path[:0] = [{root!r}, {root!r} + '/scripts', {root!r} + '/tests']
import pickup as p
from test_pickup_checks import make_cal, Cam, box
SCENE, GRIP, LIVE = {scene!r}, {grip!r}, {live!r}
kin, cal = make_cal()
p.kinematics, p.load_joint_cal = lambda: kin, lambda: cal
p.CFG['paths']['log_dir'] = {tmp!r}
p.append_jsonl = lambda name, rec: print('RECORD', json.dumps(rec, default=float))
p.CFG['motion'].update(max_vel_deg_s=400.0, max_accel_deg_s2=4000.0, max_jerk_deg_s3=40000.0)
lifted = []
class Io(p.SimIO):
    gripper_block = property(lambda s: cal.gripper.to_ticks(GRIP), lambda s, v: None)
    def __init__(self, ids, start, **kw):
        super().__init__(ids, start, tau_s=0.02)
    def configure(self, *a): pass
p.SimIO = Io
class Bus:
    def __init__(self, *a): pass
    def close(self): pass
p.FeetechBus, p.confirm = Bus, lambda q: True
start = dict(cal.q_to_ticks([0] * 5), gripper=2100)
p.ServoIO = lambda bus, ids: Io(ids, start)
import builtins; builtins.input = lambda q='': 'seen'
class Cal(Cam):
    validated = True
p.load_camera_calibration = lambda path: Cal()
real = p.Executor
class Ex(real):
    def _stream(self, leg, res):
        if leg.name == 'lift': lifted.append(1)
        return super()._stream(leg, res)
p.Executor = Ex
def state():
    k = int(time.time() * 20)
    there = not lifted or SCENE == 'missed'
    return dict(frame_id=k, frame_time=k / 20, error='', detections=[box(0.2188, 0.0)] * there + [box(0.2188, 0.0, half=110)] * (SCENE == 'on the sheet'))
p.vision_state = state
sys.argv = ['pickup.py', '--deposit', '16', '-10', '1.5', '--item-cm', '3.8', '--lower-cm', '1'] + (['--execute'] if LIVE else [])
p.main()
"""


def run_program(scene, tmp_path, live=True, grip=0.018):
    r = subprocess.run([sys.executable, "-c", RUN.format(root=str(ROOT), scene=scene, tmp=str(tmp_path), live=live, grip=grip)], cwd=ROOT,
                       capture_output=True, text=True, timeout=100)
    rec = [json.loads(x[7:]) for x in r.stdout.splitlines() if x.startswith("RECORD")]
    assert rec, r.stderr
    return r, rec[-1]


def test_barely_held_ball_is_carried_not_dropped(tmp_path):
    r, rec = run_program("held", tmp_path)
    assert r.returncode == 0, r.stderr
    assert rec["grasp"] == "empty" and rec["left_on_table"] == "no"          # the jaw alone would have said "nothing"
    assert rec["completed_legs"][-1] == "retreat" and rec["auto_verdict"].startswith("candidate success")


def test_jaw_stopped_far_open_is_not_a_success(tmp_path):
    r, rec = run_program("held", tmp_path, grip=0.483)      # 53.5 degrees; the ball was pushed away, so it is gone from its spot
    assert rec["grasp"] == "too_wide" and rec["left_on_table"] == "no", r.stderr
    assert rec["auto_verdict"].startswith("NOT KNOWN") and rec["completed_legs"][-1] == "retreat"


def test_ball_on_the_sheet_is_carried_although_the_sheet_stays_in_view(tmp_path):
    r, rec = run_program("on the sheet", tmp_path)               # P19, with the sheet's middle exactly under the ball
    assert rec["left_on_table"] == "no" and rec["completed_legs"][-1] == "retreat", r.stderr


def test_dry_run_with_the_item_still_there_ends_well(tmp_path):
    r, rec = run_program("missed", tmp_path, live=False)        # P16: exited 3, so aim_session never went live
    assert r.returncode == 0, r.stderr
    assert rec["stopped_in"] is None and rec["left_on_table"] is None


def test_missed_item_opens_and_goes_up(tmp_path):
    r, rec = run_program("missed", tmp_path)
    assert rec["left_on_table"] == "yes" and rec["stopped_in"] == "lift"
    assert rec["recovery"] == "ok"


def test_recovery_can_be_planned_from_a_sagging_arm():
    code = f"""
import sys; sys.path[:0] = [{str(ROOT)!r}, {str(ROOT)!r} + '/scripts', {str(ROOT)!r} + '/tests']
import numpy as np, pickup as p
from test_pickup_checks import make_cal, pc
kin, cal = make_cal(); pc.limit_to_calibration(kin, cal)
up = kin.solve_with_tilt_fallback((0.22, 0.0, 0.13)).q
rng = np.random.default_rng(0)
for _ in range(20):
    t = cal.q_to_ticks(up + np.radians(rng.uniform(-5, 5, 5))); t['gripper'] = 2030
    p.recovery_plan(type('Io', (), dict(read_ticks=lambda s: t))(), kin, cal, up)
"""
    r = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, timeout=90)
    assert r.returncode == 0, r.stderr[-500:]


def test_live_gesture_page_is_not_on_the_network():
    code = f"import sys; sys.path[:0] = [{str(ROOT)!r}, {str(ROOT)!r} + '/scripts']\nimport gesture_service as g\n" \
           "print(g.listen_address(True), g.listen_address(False))"
    out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, timeout=60).stdout
    assert out.split() == ["127.0.0.1", "0.0.0.0"]
