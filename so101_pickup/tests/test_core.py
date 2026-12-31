"""Software tests: no hardware needed. Run: ~/robot-arm/.venv/bin/python -m pytest -q tests"""
import math
import threading
import time

import numpy as np
import pytest

from so101_pickup import feetech as ft
from so101_pickup.arm_io import SimIO
from so101_pickup.camera_calib import apply_homography, build_calibration, fit_homography
from so101_pickup.config import ARM_JOINTS, JOINT_ORDER, load_config
from so101_pickup.executor import Executor
from so101_pickup.joints import ArmCalibration, GripperCal, JointCal, hypothesis_from_eeprom
from so101_pickup.kinematics import SO101Kinematics
from so101_pickup.planner import PlanError, plan_pickup
from so101_pickup.selection import Detection, TargetSelector

CFG = load_config()


@pytest.fixture(scope="module")
def kin():
    return SO101Kinematics(CFG["paths"]["urdf"])


def make_cal(validated=True):
    joints = {n: JointCal(n, i + 1, 2048, +1, 900, 3200, validated) for i, n in enumerate(ARM_JOINTS)}
    return ArmCalibration(joints, GripperCal(6, 1800, 3100, validated), "test", "now")


def make_wide_cal():
    cal = make_cal()
    for j in cal.joints.values():
        j.min_ticks, j.max_ticks = 0, 4095
    return cal


def cfg_with_deposit():
    import copy
    c = copy.deepcopy(CFG)
    c["deposit"] = {"x_m": 0.15, "y_m": -0.10, "z_m": 0.04}
    return c


# ---------------------------------------------------------------- protocol / units
def test_packet_checksum_and_sign():
    pkt = ft.build_packet(1, ft.INST_READ, bytes([56, 2]))
    assert pkt == bytes([0xFF, 0xFF, 1, 4, 2, 56, 2, (~(1 + 4 + 2 + 56 + 2)) & 0xFF])
    assert ft.decode_signed(0x8005, 15) == -5 and ft.decode_signed(5, 15) == 5
    assert ft.decode_signed(0x0800 | 12, 11) == -12


def test_ticks_angle_roundtrip_and_sign():
    j = JointCal("x", 1, 2000.0, -1, 0, 4095)
    assert j.to_rad(2000) == 0
    assert j.to_rad(2000 + 1024) == pytest.approx(-math.pi / 2)
    for t in (100, 2000, 3999):
        assert j.to_ticks(j.to_rad(t)) == t


def test_eeprom_hypothesis_is_unvalidated():
    snaps = {n: {"id": i + 1, "min_angle_limit": 800, "max_angle_limit": 3200} for i, n in enumerate(JOINT_ORDER)}
    cal = hypothesis_from_eeprom(snaps)
    assert not cal.fully_validated and cal.joints["shoulder_pan"].zero_ticks == 2000


# ---------------------------------------------------------------- kinematics
def test_fk_zero_and_ik_roundtrip(kin):
    p0 = kin.tcp_position(np.zeros(5))
    assert np.allclose(p0, [0.3914, 0.0, 0.2265], atol=2e-3)  # upstream URDF, mid-range pose
    for p in [(0.2, 0.0, 0.03), (0.15, -0.1, 0.05), (0.25, 0.1, 0.02)]:
        r = kin.solve_with_tilt_fallback(p)
        assert r.ok, r.message
        assert np.linalg.norm(kin.tcp_position(r.q) - p) < 2e-3
        assert kin.within_limits(r.q)


def test_ik_rejects_unreachable(kin):
    assert not kin.solve_with_tilt_fallback((0.8, 0.0, 0.0)).ok


# ---------------------------------------------------------------- selection / staleness
def D(cx, cy, conf=0.9):
    return Detection(cx - 10, cy - 10, cx + 10, cy + 10, conf)


def test_selection_needs_consecutive_stable_frames():
    s = TargetSelector(min_stable_frames=3, max_jitter_px=5, min_confidence=0.5, max_frame_age_s=0.5)
    now = 100.0
    assert not s.update([D(100, 100)], now, now).stable
    assert not s.update([D(101, 100)], now, now).stable
    assert s.update([D(102, 101)], now, now).stable


def test_stale_frame_resets_and_is_rejected():
    s = TargetSelector(2, 5, 0.5, 0.5)
    s.update([D(100, 100)], 10.0, 10.0)
    sel = s.update([D(100, 100)], 10.0, 11.0)   # 1 s old
    assert not sel.stable and sel.detection is None and "stale" in sel.reason
    assert not s.update([D(100, 100)], 11.0, 11.0).stable  # counting restarted


def test_jump_and_low_confidence_restart():
    s = TargetSelector(2, 5, 0.5, 0.5)
    s.update([D(100, 100)], 1, 1)
    assert not s.update([D(200, 100)], 1, 1).stable       # jumped
    assert not s.update([D(200, 100, conf=0.2)], 1, 1).stable  # below confidence


# ---------------------------------------------------------------- camera calibration
def _synthetic(H_true, pts_px):
    return [[u, v, *apply_homography(H_true, u, v)] for u, v in pts_px]


def test_homography_fit_and_holdout_validation():
    H_true = np.array([[0.0, -0.0005, 0.35], [-0.0005, 0.0, 0.16], [0.0, 0.00001, 1.0]])
    rng = np.random.default_rng(0)
    fit = _synthetic(H_true, rng.uniform(50, 600, (8, 2)))
    hold = _synthetic(H_true, rng.uniform(50, 600, (4, 2)))
    cal = build_calibration(fit, hold, plane_z_m=0.02)
    assert cal.validated and cal.holdout_rms_m < 1e-6
    H = fit_homography(np.array(fit)[:, :2], np.array(fit)[:, 2:])
    assert np.allclose(H, H_true / H_true[2, 2], atol=1e-6)


def test_calibration_rejected_when_holdout_disagrees_or_too_few():
    H_true = np.array([[0.0, -0.0005, 0.35], [-0.0005, 0.0, 0.16], [0.0, 0.0, 1.0]])
    rng = np.random.default_rng(1)
    fit = _synthetic(H_true, rng.uniform(50, 600, (8, 2)))
    hold = _synthetic(H_true, rng.uniform(50, 600, (3, 2)))
    hold[0][2] += 0.05  # camera bumped / bad measurement: 5 cm off
    assert not build_calibration(fit, hold, 0.02).validated
    assert not build_calibration(fit[:4], hold, 0.02).validated  # too few fit points


# ---------------------------------------------------------------- planning bounds
def test_plan_requires_deposit(kin):
    with pytest.raises(PlanError, match="deposit"):
        plan_pickup((0.2, 0.0, 0.015), np.zeros(5), 0.0, kin, make_cal(), CFG)


def test_plan_rejects_target_outside_workspace(kin):
    with pytest.raises(PlanError, match="outside the workspace"):
        plan_pickup((0.40, 0.0, 0.015), np.zeros(5), 0.0, kin, make_cal(), cfg_with_deposit())


def test_plan_rejects_ticks_outside_soft_limits(kin):
    cal = make_cal()
    cal.joints["wrist_flex"].max_ticks = 2100  # pretend wrist flex range is tiny
    with pytest.raises(PlanError, match="soft limits"):
        plan_pickup((0.2, 0.0, 0.015), np.zeros(5), 0.0, kin, cal, cfg_with_deposit())


def test_plan_ok_and_every_waypoint_in_bounds(kin):
    cfg = cfg_with_deposit()
    plan = plan_pickup((0.2, 0.05, 0.015), np.zeros(5), 0.0, kin, make_cal(), cfg)
    assert [leg.name for leg in plan.legs][:4] == ["open", "approach", "descend", "close"]
    for leg in plan.legs:
        assert leg.waypoints_ticks
        for wp in leg.waypoints_ticks:
            assert set(wp) == set(JOINT_ORDER)


def test_fixed_jaw_goes_beside_the_object_not_onto_it(kin):
    cfg, target = cfg_with_deposit(), np.array([0.22, 0.03, 0.015])
    cfg["deposit"]["x_m"] = 0.20        # 0.15 is out of reach with the wrist turned
    for roll_deg in (0, -90):
        start = np.array([0, 0, 0, 0, math.radians(roll_deg)])
        plan = plan_pickup(target, start, 0.0, kin, make_wide_cal(), cfg)
        q = next(leg for leg in plan.legs if leg.name == "close").q_to
        tip, side = kin.tcp_position(q), kin.jaw_side(q)
        gap = cfg["pickup"]["jaw_offset_m"]
        assert np.linalg.norm((tip - target)[:2]) == pytest.approx(gap, abs=0.003)
        assert np.linalg.norm((tip + gap * side - target)[:2]) < 0.004   # object is centred between the jaws


def test_jaw_side_points_to_the_moving_jaw(kin):
    for roll_deg in (-90, 0, 90):
        q = kin.solve(np.array([0.2, 0.0, 0.03]), wrist_roll=math.radians(roll_deg)).q
        pivot = (kin.frames(q)["gripper_link"] @ kin.joints["gripper"].T_origin)[:3, 3]
        assert (pivot - kin.tcp_position(q)) @ kin.jaw_side(q) > 0.01


# ---------------------------------------------------------------- execution / cancellation
def _sim_for(plan, cal, **kw):
    ids = {n: i + 1 for i, n in enumerate(JOINT_ORDER)}
    start = dict(plan.legs[0].waypoints_ticks[0])
    io = SimIO(ids, start, tau_s=0.02, **kw)
    io.engage()
    return io


def fast_cfg():
    cfg = cfg_with_deposit()
    cfg["motion"] = dict(cfg["motion"], max_vel_deg_s=400.0, max_accel_deg_s2=4000.0, max_jerk_deg_s3=40000.0,
                         command_rate_hz=200.0)
    return cfg


def test_engage_adopts_measured_position():
    ids = {n: i + 1 for i, n in enumerate(JOINT_ORDER)}
    io = SimIO(ids, {n: 1500 + i for i, n in enumerate(JOINT_ORDER)})
    io.goal = {n: 0.0 for n in JOINT_ORDER}  # like the real servos: stale goal 0
    present = io.engage()
    time.sleep(0.05)
    assert io.read_ticks() == present  # did not move toward the stale goal


def test_cancel_stops_and_holds_without_releasing_torque(kin):
    cfg = fast_cfg()
    cal = make_cal()
    plan = plan_pickup((0.2, 0.0, 0.015), np.zeros(5), 0.0, kin, cal, cfg)
    io = _sim_for(plan, cal, gripper_block_ticks=2300)
    cancel = threading.Event()
    threading.Timer(0.15, cancel.set).start()
    res = Executor(io, cal, cfg, cancel, log=lambda *_: None).run(plan)
    assert res.stopped_in is not None and "Cancelled" in res.reason
    assert all(io.torque_enabled().values())
    n_before = len(io.log)
    time.sleep(0.1)
    assert len(io.log) == n_before            # no further commands after cancel


def test_tracking_fault_on_stuck_joint(kin):
    cfg = fast_cfg()
    cal = make_cal()
    plan = plan_pickup((0.2, 0.0, 0.015), np.zeros(5), 0.0, kin, cal, cfg)
    io = _sim_for(plan, cal, stuck_joint="shoulder_lift")
    res = Executor(io, cal, cfg, log=lambda *_: None).run(plan)
    assert "TrackingFault" in res.reason and all(io.torque_enabled().values())


def test_grip_classification_empty_vs_stalled(kin):
    cfg = fast_cfg()
    cal = make_cal()
    plan = plan_pickup((0.2, 0.0, 0.015), np.zeros(5), 0.0, kin, cal, cfg)
    stop_after_close = lambda leg, res: leg.name != "close"  # noqa: E731
    io = _sim_for(plan, cal)  # nothing in the jaws
    res = Executor(io, cal, cfg, on_leg_done=stop_after_close, log=lambda *_: None).run(plan)
    assert res.grasp == "empty"
    io = _sim_for(plan, cal, gripper_block_ticks=2300)  # object stops the jaw
    res = Executor(io, cal, cfg, on_leg_done=stop_after_close, log=lambda *_: None).run(plan)
    assert res.grasp == "stalled"


@pytest.mark.parametrize("gap_deg, grasp", [
    (1.7, "empty"), (1.8, "empty"),                                        # misses on the real arm, Dec 30
    (4.8, "stalled"), (6.9, "stalled"), (8.1, "stalled"), (16.2, "stalled"),   # carried
    (53.5, "too_wide"),                                                    # a miss that was called a candidate success
])
def test_grip_check_agrees_with_the_real_gaps(kin, gap_deg, grasp):
    cfg, cal = fast_cfg(), make_cal()
    plan = plan_pickup((0.2, 0.0, 0.015), np.zeros(5), 0.0, kin, cal, cfg)
    block = 1800 + round(gap_deg * 4096 / 360)
    io = _sim_for(plan, cal, gripper_block_ticks=block)
    res = Executor(io, cal, cfg, on_leg_done=lambda leg, r: leg.name != "lift", log=lambda *_: None).run(plan)
    assert res.grasp == grasp and res.grip_gap_deg == pytest.approx(gap_deg, abs=0.3)
    lift = next(leg for leg in plan.legs if leg.name == "lift")
    pull = block - lift.waypoints_ticks[-1]["gripper"]
    assert pull <= 58                                       # never pulls harder than the squeeze, also when jammed


def test_grip_limit_comes_from_the_settings(kin):
    cfg, cal = fast_cfg(), make_cal()
    cfg["gripper"]["max_grip_gap_deg"] = 60.0
    plan = plan_pickup((0.2, 0.0, 0.015), np.zeros(5), 0.0, kin, cal, cfg)
    io = _sim_for(plan, cal, gripper_block_ticks=1800 + round(53.5 * 4096 / 360))
    res = Executor(io, cal, cfg, on_leg_done=lambda leg, r: leg.name != "close", log=lambda *_: None).run(plan)
    assert res.grasp == "stalled"


def test_squeeze_is_kept_after_closing(kin):
    cfg, cal = fast_cfg(), make_cal()
    plan = plan_pickup((0.2, 0.0, 0.015), np.zeros(5), 0.0, kin, cal, cfg)
    io = _sim_for(plan, cal, gripper_block_ticks=2300)      # closed is 1800, so tighter is lower
    res = Executor(io, cal, cfg, on_leg_done=lambda leg, r: leg.name != "lift", log=lambda *_: None).run(plan)
    lift = next(leg for leg in plan.legs if leg.name == "lift")
    assert res.grasp == "stalled"
    commanded = {wp["gripper"] for wp in lift.waypoints_ticks}
    assert len(commanded) == 1 and 2300 - commanded.pop() == pytest.approx(57, abs=2)    # 5 degrees tighter


def test_jaws_stay_open_after_letting_go(kin):
    cfg, cal = fast_cfg(), make_cal()
    plan = plan_pickup((0.2, 0.0, 0.015), np.zeros(5), 0.0, kin, cal, cfg)
    io = _sim_for(plan, cal, gripper_block_ticks=2300)
    res = Executor(io, cal, cfg, log=lambda *_: None).run(plan)
    assert res.stopped_in is None and res.grasp == "stalled"
    opened = cal.gripper.to_ticks(1.0)
    release, retreat = plan.legs[-2:]
    assert release.waypoints_ticks[-1]["gripper"] == opened
    assert {wp["gripper"] for wp in retreat.waypoints_ticks} == {opened}


@pytest.mark.parametrize("deposit_y, aside", [(-0.05, 0.04), (0.10, 0.02)])     # 0.10: the full offset leaves the box
def test_item_and_not_the_jaw_goes_to_the_drop_point(kin, deposit_y, aside):
    cfg = cfg_with_deposit()
    cfg["deposit"] = {"x_m": 0.199, "y_m": deposit_y, "z_m": 0.0126}
    plan = plan_pickup((0.215, -0.05, 0.015), np.radians([0, 0, 0, 0, -90]), 0.0, kin, make_wide_cal(), cfg)
    q = next(leg for leg in plan.legs if leg.name == "lower").q_to
    item = kin.tcp_position(q) + aside * kin.jaw_side(q)
    assert np.linalg.norm((item - plan.deposit_xyz)[:2]) < 0.004
