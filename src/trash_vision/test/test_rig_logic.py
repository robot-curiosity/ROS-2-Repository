"""Unit tests for the standalone arm and camera rig (rig_logic)."""
import os

import pytest
import yaml

from trash_vision import config_logic as cl
from trash_vision import rig_logic as rl
from trash_vision import trial_log as tl

PKG = os.path.join(os.path.dirname(__file__), '..')


def load_yaml():
    with open(os.path.join(PKG, 'config', 'robot.yaml')) as f:
        return yaml.safe_load(f)


def measured_rig(**kw):
    """Rig 0.15 m behind the arm, 0.40 m up, 45 deg down: image centre is
    0.25 m ahead of the arm base (inside the 0.093-0.293 m rig zone)."""
    rig = dict(rl.RIG_DEFAULTS)
    rig.update(camera_x_m=-0.15, camera_y_m=0.0, camera_height_m=0.40,
               camera_pitch_deg=45.0, camera_pose_measured=True)
    rig.update(kw)
    return rig


def detection(u=0.5, v=0.5, base=None, **kw):
    t = {'detected': True, 'confidence': 0.8, 'class_name': 'can',
         'floor_point_normalized': {'x': u, 'y': v}}
    if base is not None:
        t['base_x'], t['base_y'] = base
    t.update(kw)
    return t


def setup_plan(rig=None, target=None):
    rig = rig or measured_rig()
    cam = rl.rig_camera(rig)
    cfg = rl.pick_config(cl.node_params(load_yaml(), 'arm'), rig)
    target = target or detection()
    return target, rl.plan_pick(target, cam, cfg)


# --- robot.yaml rig: group -------------------------------------------------

def test_shipped_rig_is_unset_and_says_so():
    rig = rl.rig_params(load_yaml())
    problems = rl.rig_problems(rig)
    text = '\n'.join(problems)
    assert 'rig.camera_height_m' in text
    assert 'rig.camera_pitch_deg' in text
    assert 'camera_pose_measured' in text


def test_shipped_rig_has_every_default_with_the_same_type():
    params = cl.node_params(load_yaml(), 'rig')
    assert set(params) == set(rl.RIG_DEFAULTS)
    for name, default in rl.RIG_DEFAULTS.items():
        assert type(params[name]) is type(default), name


def test_measured_rig_has_no_problems():
    assert rl.rig_problems(measured_rig()) == []
    bad = measured_rig(zone_min_x_m=0.5, zone_max_x_m=0.4)
    assert any('zone_min_x_m' in p for p in rl.rig_problems(bad))


def test_launch_overrides_are_declared_parameters_with_matching_types():
    cfg = load_yaml()
    rig = measured_rig()
    for node, over in (('detector', rl.detector_overrides(rig)),
                       ('arm', rl.arm_overrides(rig))):
        params = cl.node_params(cfg, node)
        for name, value in over.items():
            assert name in params, (node, name)
            assert type(value) is type(params[name]), (node, name)


def test_overrides_put_the_arm_at_the_frame_origin():
    rig = measured_rig(arm_base_height_m=0.02)
    arm = rl.arm_overrides(rig)
    assert arm['ik_enabled'] is True
    assert (arm['ik_mount_x'], arm['ik_mount_y']) == (0.0, 0.0)
    assert arm['ik_mount_height'] == 0.02
    det = rl.detector_overrides(rig)
    assert det['camera_x_m'] == -0.15 and det['camera_height_m'] == 0.40


def test_pick_config_keeps_the_arm_calibration_values():
    arm = {'ik_joint_sign': [-1.0, 1.0, 1.0, -1.0], 'gripper_open': 42.0,
           'ik_grasp_height': 0.025}
    cfg = rl.pick_config(arm, measured_rig())
    assert cfg.joint_sign == (-1.0, 1.0, 1.0, -1.0)
    assert cfg.gripper_open == 42.0
    assert cfg.grasp_height == 0.025
    assert cfg.mount_x == 0.0 and cfg.zone_min_x == 0.093


# --- planning with scripted detections ------------------------------------

def test_plan_for_a_can_in_front_of_the_arm():
    target, plan = setup_plan()
    assert plan['ok'], plan['reason']
    assert plan['arm_xy'] == pytest.approx((0.25, 0.0))
    assert set(plan['poses']) == {'pre_grasp', 'grasp', 'lift'}
    for pose in plan['poses'].values():
        assert len(pose) == 6
    text = rl.format_plan(plan, target)
    assert 'x 0.250 m' in text
    assert 'grasp' in text and 'can' in text


def test_detector_in_rig_mode_agrees():
    _, plan = setup_plan(target=detection(base=(0.25, 0.0)))
    assert plan['ok']
    assert plan['mismatch_m'] == pytest.approx(0.0, abs=1e-6)


def test_detector_with_robot_camera_pose_is_refused():
    target, plan = setup_plan(target=detection(base=(0.70, -0.15)))
    assert not plan['ok']
    assert plan['reason'] == 'detector_frame_mismatch'
    assert 'rig.launch.py' in rl.format_plan(plan, target)


def test_no_detection_or_above_horizon():
    _, plan = setup_plan(target={'detected': False})
    assert plan['reason'] == 'no_detection'
    _, plan = setup_plan(target=detection(v=0.0),
                         rig=measured_rig(camera_pitch_deg=10.0))
    assert plan['reason'] == 'not_on_floor'


def test_can_outside_the_zone_is_not_planned():
    # Image bottom edge is closer than zone_min_x.
    _, plan = setup_plan(rig=measured_rig(zone_min_x_m=0.31))
    assert not plan['ok']
    assert plan['reason'].startswith('plan: outside pick zone')


# --- attempt flow -----------------------------------------------------------

class FakeArm:
    def __init__(self, replies=None):
        self.calls = []
        self.replies = replies or {}

    def __call__(self, seq):
        self.calls.append(seq)
        return self.replies.get(seq, (True, seq + ' done'))


def clock_from(*times):
    it = iter(times)
    return lambda: next(it)


def attempt(arm, confirm=True, dry_run=False, target=None, rig=None):
    target, plan = setup_plan(rig=rig, target=target)
    logs = []
    rec = rl.run_attempt(target, plan, arm, lambda: confirm,
                         clock_from(10.0, 25.5), 'rig_test', dry_run,
                         logs.append)
    return rec, logs


def test_dry_run_never_calls_the_arm():
    arm = FakeArm()
    rec, logs = attempt(arm, dry_run=True)
    assert arm.calls == []
    assert rec['failure_reason'] == 'dry_run'
    assert rec['approached'] and not rec['picked'] and not rec['success']
    assert any('dry run' in m for m in logs)


def test_skipped_attempt_never_calls_the_arm():
    arm = FakeArm()
    rec, _ = attempt(arm, confirm=False)
    assert arm.calls == []
    assert rec['failure_reason'] == 'skipped'


def test_successful_attempt_picks_deposits_and_stows():
    arm = FakeArm()
    rec, _ = attempt(arm)
    assert arm.calls == ['pick', 'deposit', 'stow']
    assert rec['success'] and rec['picked']
    assert rec['failure_reason'] is None
    assert (rec['t_start'], rec['t_end']) == (10.0, 25.5)
    assert rec['mode'] == 'rig' and rec['run'] == 'rig_test'
    assert rec['litter_type'] == 'can' and rec['arm_x'] == 0.25


def test_failed_pick_stows_and_skips_deposit():
    arm = FakeArm({'pick': (False, 'pick finished, nothing in gripper')})
    rec, _ = attempt(arm)
    assert arm.calls == ['pick', 'stow']
    assert not rec['picked'] and not rec['success']
    assert rec['failure_reason'].startswith('pick_failed')


def test_failed_deposit_still_stows():
    arm = FakeArm({'deposit': (False, 'arm error: timeout')})
    rec, _ = attempt(arm)
    assert arm.calls == ['pick', 'deposit', 'stow']
    assert rec['picked'] and not rec['success']
    assert rec['failure_reason'].startswith('deposit_failed')


def test_unplanned_attempt_is_logged_without_arm_calls():
    arm = FakeArm()
    rec, _ = attempt(arm, target={'detected': False})
    assert arm.calls == []
    assert rec['detected'] is False
    assert rec['failure_reason'] == 'no_detection'


def test_records_go_through_the_trial_log(tmp_path):
    path = str(tmp_path / 'logs' / 'rig_x.jsonl')
    writer = tl.JsonlWriter(path)
    writer(attempt(FakeArm())[0])
    writer(attempt(FakeArm({'pick': (False, 'no')}))[0])
    writer.close()
    summary = tl.summarize(tl.read_records(tl.find_logs([str(tmp_path /
                                                             'logs')])))
    assert summary['overall']['attempts'] == 2
    assert summary['overall']['successes'] == 1
    assert summary['by_type']['can']['picked'] == 1


# --- launch file and entry point --------------------------------------------

def test_rig_launch_starts_only_detector_and_arm():
    with open(os.path.join(PKG, 'launch', 'rig.launch.py')) as f:
        src = f.read()
    assert "executable='detector'" in src and "executable='arm'" in src
    for other in ('drive', 'pico_bridge', 'ultrasonic', 'behavior',
                  'gps_imu'):
        assert "executable='%s'" % other not in src
    assert 'detector_overrides' in src and 'arm_overrides' in src


def test_rig_pick_is_a_console_script():
    with open(os.path.join(PKG, 'setup.py')) as f:
        assert "'rig_pick = trash_vision.rig_pick:main'" in f.read()
