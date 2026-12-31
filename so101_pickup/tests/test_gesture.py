"""Vision-triggered pickup gesture: trigger state machine, bounded plan, sim execution."""
import copy
import threading
import time

import pytest

from so101_pickup.arm_io import SimIO
from so101_pickup.config import JOINT_ORDER, load_config
from so101_pickup.executor import Executor
from so101_pickup.gesture import GestureError, GestureTrigger, Limits, plan_gesture

CFG = load_config()
G, M = CFG["gesture"], CFG["motion"]
IDS = {n: i + 1 for i, n in enumerate(JOINT_ORDER)}

# Made-up round numbers, not a reading of any arm.
SNAPS = {"shoulder_pan": (700, 3400), "shoulder_lift": (850, 3250), "elbow_flex": (850, 3050),
         "wrist_flex": (850, 3200), "wrist_roll": (0, 4095), "gripper": (1800, 3200)}
SNAPS = {n: {"min_angle_limit": a, "max_angle_limit": b} for n, (a, b) in SNAPS.items()}
START = {"shoulder_pan": 2048, "shoulder_lift": 2048, "elbow_flex": 1500, "wrist_flex": 1800,
         "wrist_roll": 2048, "gripper": 1800}


def trig():
    return GestureTrigger(trigger_hold_s=1.0, clear_hold_s=1.0, cooldown_s=2.0, min_confidence=0.5,
                          max_frame_age_s=0.5)


def feed(t, t0, t1, conf, dt=0.1, age=0.05, error=""):
    s = None
    x = t0
    while x <= t1 + 1e-9:
        s = t.observe(x, x - age, [conf] if conf else [], error)
        x += dt
    return s


# ---------------------------------------------------------------- trigger
def test_requires_sustained_detection():
    t = trig()
    assert feed(t, 0.0, 0.5, 0.9).state == "ARMING"
    assert feed(t, 0.6, 0.7, None).state == "IDLE"      # lost before hold time
    assert feed(t, 1.0, 2.1, 0.9).state == "TRIGGERED"


def test_low_confidence_never_triggers():
    t = trig()
    assert feed(t, 0, 5, 0.3).state == "IDLE"


def test_stale_frames_do_not_arm_or_clear():
    t = trig()
    assert feed(t, 0, 5, 0.9, age=2.0).state == "IDLE"   # stale detections never arm
    feed(t, 10, 11.2, 0.9)
    assert t.take()
    t.finished()
    assert feed(t, 12, 20, None, age=2.0).state == "WAIT_CLEAR"  # stale "absence" does not clear


def test_no_overlap_rearm_needs_clear_then_cooldown():
    t = trig()
    feed(t, 0, 1.2, 0.9)
    assert t.take() and not t.take()                       # one execution only
    assert feed(t, 1.3, 3.0, 0.9).state == "RUNNING"       # still running: ignored
    t.finished()
    assert feed(t, 3.1, 8.0, 0.9).state == "WAIT_CLEAR"    # object still present: no rearm
    assert feed(t, 8.1, 9.3, None).state == "COOLDOWN"     # gone for clear_hold_s
    assert feed(t, 9.4, 10.0, 0.9).state == "COOLDOWN"     # detections during cooldown ignored
    assert feed(t, 10.1, 11.6, None).state == "IDLE"
    assert feed(t, 11.7, 13.0, 0.9).state == "TRIGGERED"


def test_abandon_requires_clear():
    t = trig()
    feed(t, 0, 1.2, 0.9)
    assert t.take()
    t.abandon()
    assert feed(t, 1.3, 4, 0.9).state == "WAIT_CLEAR"


# ---------------------------------------------------------------- plan
def limits():
    return Limits.from_snapshots(SNAPS, G["limit_margin_ticks"])


def test_plan_bounded_and_returns_to_start():
    plan = plan_gesture(START, limits(), G, M)
    assert [leg.name for leg in plan.legs] == ["approach", "gripper_close", "lift", "gripper_open", "return"]
    cap = round(G["max_offset_deg"] / 360 * 4096)
    lim = limits()
    for leg in plan.legs:
        for wp in leg.waypoints_ticks:
            for n in JOINT_ORDER:
                if n != "gripper":
                    assert abs(wp[n] - START[n]) <= cap
                    assert lim.lo[n] <= wp[n] <= lim.hi[n]
    end = plan.legs[-1].waypoints_ticks[-1]
    assert all(end[n] == START[n] for n in JOINT_ORDER if n != "gripper")
    # pan, wrist flex and roll never move
    for n in ("shoulder_pan", "wrist_flex", "wrist_roll"):
        assert all(wp[n] == START[n] for leg in plan.legs for wp in leg.waypoints_ticks)


def test_plan_rejects_oversized_offset_and_out_of_range_start():
    g = dict(G, approach_shoulder_lift_deg=25.0)
    with pytest.raises(GestureError, match="max_offset"):
        plan_gesture(START, limits(), g, M)
    bad = dict(START, elbow_flex=850)  # below EEPROM min + margin
    with pytest.raises(GestureError, match="outside limits"):
        plan_gesture(bad, limits(), G, M)


def fast():
    m = dict(M, max_vel_deg_s=300.0, max_accel_deg_s2=3000.0, max_jerk_deg_s3=30000.0, command_rate_hz=200.0)
    cfg = copy.deepcopy(CFG)
    cfg["motion"] = m
    return cfg


def test_sim_gesture_completes_and_returns():
    cfg = fast()
    plan = plan_gesture(START, limits(), G, cfg["motion"])
    io = SimIO(IDS, START, tau_s=0.01)
    io.engage()
    res = Executor(io, None, cfg, log=lambda *_: None).run(plan)
    assert res.stopped_in is None and res.grasp is None   # no grasp classification for the gesture
    end = io.read_ticks()
    assert all(abs(end[n] - START[n]) <= 3 for n in JOINT_ORDER if n != "gripper")


def test_sim_gesture_cancel_holds():
    cfg = fast()
    cfg["motion"]["max_vel_deg_s"] = 20.0
    plan = plan_gesture(START, limits(), G, cfg["motion"])
    io = SimIO(IDS, START, tau_s=0.01)
    io.engage()
    cancel = threading.Event()
    threading.Timer(0.3, cancel.set).start()
    res = Executor(io, None, cfg, cancel, log=lambda *_: None).run(plan)
    assert "Cancelled" in res.reason and all(io.torque_enabled().values())
    n = len(io.log)
    time.sleep(0.1)
    assert len(io.log) == n


def test_hand_range_check():
    from so101_pickup.gesture import check_hand_range
    plan = plan_gesture(START, limits(), G, M)
    wide = {n: [0, 4095] for n in JOINT_ORDER}
    check_hand_range(plan, wide)
    narrow = dict(wide, elbow_flex=[START["elbow_flex"] - 5, START["elbow_flex"] + 5])
    with pytest.raises(GestureError, match="hand-verified"):
        check_hand_range(plan, narrow)
