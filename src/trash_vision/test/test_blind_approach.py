"""Item 54: the camera cannot see the pick zone; blind approach tests."""
import copy
import math
import os
import sys

import yaml

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from trash_vision import arm_logic as al  # noqa: E402
from trash_vision import behavior_logic as bl  # noqa: E402
from trash_vision import calibrate  # noqa: E402
from trash_vision import camera_footprint as cf  # noqa: E402
from trash_vision import ground_projection as gp  # noqa: E402
from trash_vision import hardware_check_logic as hl  # noqa: E402
from trash_vision import preflight_logic as pl  # noqa: E402
from trash_vision import sim_logic as sl  # noqa: E402
from trash_vision import sim_mission as sm  # noqa: E402
from trash_vision import trial_log as tl  # noqa: E402

CAD = gp.CameraModel()
ROBOT_YAML = os.path.join(os.path.dirname(__file__), '..', 'config',
                          'robot.yaml')
CLEAR = [3.0, 3.0]
BLIND_ON = {'blind_approach_enabled': True}


def _config():
    with open(ROBOT_YAML) as fh:
        return yaml.safe_load(fh)


def _target(base_x, base_y=0.0, floor_y=0.95, err=0.0):
    return {'detected': True, 'confidence': 0.9, 'horizontal_error': err,
            'floor_point_normalized': {'x': 0.5, 'y': floor_y},
            'base_x': base_x, 'base_y': base_y}


# --- footprint -------------------------------------------------------------

def test_cad_camera_nearest_visible_floor_point_is_0_68_m():
    # 0.627 m lens height (90 mm wheels, docs/ROBOT_GEOMETRY.md)
    near, far = cf.visible_floor_range(CAD)
    assert abs(near - 0.68) < 0.005
    assert 2.5 < far < 3.0


def test_footprint_inverse_round_trip():
    for u, v in ((0.5, 0.5), (0.3, 0.8), (0.9, 0.2), (0.1, 0.99)):
        x, y = gp.floor_point_to_base(u, v, CAD)
        got = cf.floor_point_to_image(x, y, CAD)
        assert abs(got[0] - u) < 1e-9 and abs(got[1] - v) < 1e-9


def test_pick_zone_is_blind_with_cad_pose_but_visible_when_pitched_down():
    overlap, text = cf.blind_gap(CAD, 0.36, 0.56)
    assert not overlap and 'blind gap' in text and '0.68' in text
    steep = gp.camera_from_degrees(0.248, -0.1575, 0.627, 60.0, 66.0, 41.0)
    assert cf.blind_gap(steep, 0.36, 0.56)[0]


# --- sim shows the bug, then the fix --------------------------------------

def test_sim_camera_has_a_near_limit():
    world = sl.SimWorld(litter=[(2.5, 2.0), (3.5, 2.0)], camera=CAD)
    seen = world.nearest_visible()
    assert abs(seen[0] - 1.5) < 1e-9       # 0.5 m item is inside the gap...
    world = sl.SimWorld(litter=[(2.5, 2.0)], camera=CAD)
    assert world.nearest_visible() is None  # ...and not visible
    assert not world.target(1)['detected']


def test_current_behavior_never_picks_with_the_real_camera_footprint():
    result = sm.run_mission(sm.OPEN_LITTER, duration=300.0,
                            arm=al.PickConfig(), camera=CAD,
                            params={'blind_approach_enabled': False})
    assert result['collected'] == 0          # the bug
    assert 'BLIND' not in result['states']


def test_blind_approach_collects_with_the_real_camera_footprint():
    result = sm.run_mission(sm.OPEN_LITTER, duration=600.0,
                            arm=al.PickConfig(), camera=CAD)
    print('blind approach collected %d/%d' % (result['collected'],
                                              result['total']))
    assert result['fraction'] >= 0.8
    assert result['states']['BLIND'] >= result['collected']


def test_blind_approach_with_noise_and_arm():
    for seed in (1, 2):
        result = sm.run_mission(sm.TYPED_LITTER, duration=900.0,
                                arm=al.PickConfig(), camera=CAD,
                                noise=sl.SimNoise(seed=seed))
        assert result['fraction'] >= 0.7


def test_sim_pick_uses_the_position_given_not_the_nearest_litter():
    world = sl.SimWorld(litter=[(2.4, 2.0)], camera=CAD, arm=al.PickConfig())
    assert world.pick((0.40, 0.0))[0]
    world = sl.SimWorld(litter=[(2.4, 2.0)], camera=CAD, arm=al.PickConfig())
    ok, why = world.pick((0.40, 0.10))     # 0.10 m off: grasps air
    assert not ok and 'nothing' in why
    ok, why = world.pick((0.9, 0.0))       # outside the pick zone
    assert not ok and 'outside pick zone' in why


# --- behavior unit tests ----------------------------------------------------

def _machine(**params):
    return bl.BehaviorMachine(dict(BLIND_ON, **params))


def _run_to_blind(m, pose=(0.0, 0.0, 0.0), base=(0.75, 0.0)):
    tgt = _target(*base, floor_y=0.95)
    # SEARCH -> APPROACH -> BLIND within one tick (target already low).
    m.step(0.0, tgt, CLEAR, CLEAR, pose=pose)
    return tgt


def test_blind_starts_when_target_nears_image_bottom_and_passes_xy():
    m = _machine()
    _run_to_blind(m)
    assert m.state == bl.BLIND
    cmd = m.step(0.2, None, CLEAR, CLEAR, pose=(0.0, 0.0, 0.0))
    assert cmd.linear > 0 and cmd.arm_action is None
    assert cmd.target_xy == (0.75, 0.0)
    # Robot has driven 0.35 m: the stored target is 0.40 m ahead.
    cmd = m.step(1.0, None, CLEAR, CLEAR, pose=(0.35, 0.0, 0.0))
    assert m.state == bl.PICK
    assert cmd.arm_action == 'pick'
    assert abs(cmd.target_xy[0] - 0.40) < 1e-9
    # While the arm works the position stays available to publish.
    again = m.step(1.1, None, CLEAR, CLEAR, pose=(0.35, 0.0, 0.0))
    assert again.target_xy is not None and again.arm_action is None


def test_blind_stores_position_in_odometry_frame_when_robot_is_rotated():
    m = _machine()
    pose = (1.0, 2.0, math.pi / 2)         # facing +y
    _run_to_blind(m, pose=pose)
    assert m.state == bl.BLIND
    wx, wy = m._target_world
    assert abs(wx - 1.0) < 1e-9 and abs(wy - 2.75) < 1e-9


def test_blind_not_started_above_trigger_and_old_pick_path_is_off():
    m = _machine()
    m.step(0.0, _target(1.2, floor_y=0.7), CLEAR, CLEAR, pose=(0, 0, 0))
    m.step(0.1, _target(1.2, floor_y=0.86), CLEAR, CLEAR, pose=(0, 0, 0))
    assert m.state == bl.APPROACH          # 0.86 >= pick_floor_y, no PICK


def test_old_pick_path_unchanged_when_blind_is_off():
    m = bl.BehaviorMachine()
    cmd = m.step(0.0, _target(1.2, floor_y=0.9), CLEAR, CLEAR)
    assert m.state == bl.PICK and cmd.arm_action == 'pick'
    assert cmd.target_xy is None


def test_blind_without_odometry_falls_back_to_search_with_reason():
    m = _machine()
    m.step(0.0, _target(0.75), CLEAR, CLEAR, pose=None)
    assert m.state == bl.SEARCH and m.reason == 'blind_no_odometry'
    # The same target is ignored for a while, no immediate re-approach.
    m.step(0.2, _target(0.75), CLEAR, CLEAR, pose=None)
    assert m.state == bl.SEARCH


def test_blind_loses_odometry_midway():
    m = _machine()
    _run_to_blind(m)
    m.step(0.2, None, CLEAR, CLEAR, pose=(0.05, 0.0, 0.0))
    m.step(0.3, None, CLEAR, CLEAR, pose=None)
    assert m.state == bl.SEARCH and m.reason == 'blind_no_odometry'


def test_blind_target_without_base_xy_gives_up_with_reason():
    m = _machine()
    bad = _target(0.75)
    bad['base_x'] = None
    m.step(0.0, bad, CLEAR, CLEAR, pose=(0, 0, 0))
    assert m.state == bl.SEARCH and m.reason == 'blind_no_position'


def test_blind_timeout_distance_and_blocked_limits():
    m = _machine(blind_timeout=2.0)
    _run_to_blind(m)
    m.step(2.5, None, CLEAR, CLEAR, pose=(0.01, 0.0, 0.0))
    assert m.state == bl.SEARCH and m.reason == 'blind_timeout'

    m = _machine(blind_max_distance=0.2)
    _run_to_blind(m)
    m.step(0.5, None, CLEAR, CLEAR, pose=(0.25, 0.0, 0.0))
    # Moved 0.25 m > 0.2 limit before reaching the stand-off (needs 0.35).
    assert m.state == bl.SEARCH and m.reason == 'blind_too_far'

    m = _machine()
    _run_to_blind(m)
    cmd = m.step(0.3, None, [0.1, 0.1], CLEAR, pose=(0.0, 0.0, 0.0))
    assert m.state == bl.SEARCH and m.reason == 'blind_blocked'
    assert cmd.linear == 0.0


def test_blind_slows_for_obstacle_and_never_exceeds_blind_speed():
    m = _machine(blind_speed=0.12)
    _run_to_blind(m)
    fast = m.step(0.2, None, CLEAR, CLEAR, pose=(0.0, 0.0, 0.0))
    slow = m.step(0.3, None, [0.4, 0.4], CLEAR, pose=(0.0, 0.0, 0.0))
    assert 0 < slow.linear < fast.linear <= 0.12 + 1e-9


def test_blind_start_when_target_left_the_view_low_in_image():
    m = _machine()
    m.step(0.0, _target(0.9, floor_y=0.80), CLEAR, CLEAR, pose=(0, 0, 0))
    m.step(0.1, _target(0.9, floor_y=0.80), CLEAR, CLEAR, pose=(0, 0, 0))
    assert m.state == bl.APPROACH
    # Detector goes quiet; after blind_lost_after the stored position is used.
    m.step(0.3, None, CLEAR, CLEAR, pose=(0.04, 0.0, 0.0))
    assert m.state == bl.APPROACH
    m.step(0.7, None, CLEAR, CLEAR, pose=(0.08, 0.0, 0.0))
    assert m.state == bl.BLIND


def test_blind_sideways_target_turns_then_picks():
    m = _machine()
    _run_to_blind(m, base=(0.5, 0.2))
    assert m.state == bl.BLIND
    cmd = m.step(0.2, None, CLEAR, CLEAR, pose=(0.0, 0.0, 0.0))
    assert cmd.angular > 0                 # target is on the left
    assert m.state == bl.BLIND


def test_failed_pick_clears_stored_position():
    m = _machine()
    _run_to_blind(m)
    m.step(1.0, None, CLEAR, CLEAR, pose=(0.35, 0.0, 0.0))
    assert m.state == bl.PICK
    m.arm_result(False, 2.0, 'pick')
    assert m.state == bl.SEARCH
    assert m._pick_xy is None


# --- arm side ---------------------------------------------------------------

def test_choose_pick_target_prefers_fresh_stored_position():
    got = al.choose_pick_target((0.9, 0.0), 0.1, (0.4, 0.0), 0.2, 1.5)
    assert got == ((0.4, 0.0), 0.2, 'stored')
    got = al.choose_pick_target((0.9, 0.0), 0.1, (0.4, 0.0), 3.0, 1.5)
    assert got[2] == 'vision'
    assert al.choose_pick_target(None, 0.0, None, 0.0, 1.5)[0] is None


# --- config checks and tools -------------------------------------------------

def test_hardware_check_camera_prints_visible_range_and_blind_gap():
    config = _config()
    res = hl.run_checks(config, ['camera'])['camera']
    text = ' '.join(res['notes'])
    assert '0.68 m' in text and 'blind gap' in text
    assert 'WARNING' not in text           # blind approach is on in robot.yaml
    config['behavior']['ros__parameters']['blind_approach_enabled'] = False
    text = ' '.join(hl.run_checks(config, ['camera'])['camera']['notes'])
    assert 'WARNING' in text


def test_preflight_flags_blind_gap_when_blind_approach_is_off():
    config = _config()
    assert not [r for r in pl.config_reasons(config, 'robot')
                if 'camera' in r and 'blind' in r]
    config['behavior']['ros__parameters']['blind_approach_enabled'] = False
    reasons = pl.config_reasons(config, 'robot')
    assert any('blind gap' in r for r in reasons)


def test_pitched_down_camera_has_no_warning():
    config = copy.deepcopy(_config())
    config['detector']['ros__parameters']['camera_pitch_deg'] = 60.0
    config['behavior']['ros__parameters']['blind_approach_enabled'] = False
    text = ' '.join(hl.run_checks(config, ['camera'])['camera']['notes'])
    assert 'overlap' in text and 'WARNING' not in text


def test_calibrate_pick_zone_refuses_when_zone_is_not_visible(capsys):
    code = calibrate.pick_zone(['--config', ROBOT_YAML])
    out = capsys.readouterr().out
    assert code == 1
    assert 'cannot see' in out and 'blind_pick_x' in out


def test_blind_state_is_part_of_the_logged_approach():
    records = []
    m = _machine()
    rec = tl.TrialRecorder(m, records.append, 'test')
    tgt = _target(0.75)
    m.step(0.0, tgt, CLEAR, CLEAR, pose=(0, 0, 0))
    rec.update(0.0, tgt)
    assert m.state == bl.BLIND and not records
    m.step(1.0, None, CLEAR, CLEAR, pose=(0.35, 0.0, 0.0))
    rec.update(1.0)
    assert m.state == bl.PICK
    m.arm_result(True, 2.0, 'pick')
    rec.update(2.0)
    m.arm_result(True, 3.0, 'deposit')
    rec.update(3.0)
    assert records and records[0]['approached'] and records[0]['picked']
    assert records[0]['success']


# --- camera delay (audit, Dec 25) -----------------------------------------

def test_pose_at_picks_the_pose_of_the_picture():
    history = [(1.0, (0.0, 0.0, 0.0)), (1.1, (0.02, 0.0, 0.0)),
               (1.2, (0.04, 0.0, 0.0))]
    assert bl.pose_at(history, 1.11) == (0.02, 0.0, 0.0)
    assert bl.pose_at(history, 0.5) is None
    assert bl.pose_at([], 1.0) is None


def test_stored_target_uses_the_pose_of_the_picture():
    machine = bl.BehaviorMachine(BLIND_ON)
    late = dict(_target(0.9, floor_y=0.7), seen_pose=(0.0, 0.0, 0.0))
    machine.step(0.0, late, CLEAR, CLEAR, pose=(0.07, 0.0, 0.0))
    assert machine._target_world == (0.9, 0.0)      # not 0.97


def test_mission_still_works_with_the_measured_camera_delay(monkeypatch):
    # 2 cm: a loose jaw tolerance. Without the pose of the picture the arm
    # aimed 5 to 7 cm too far and collected 2 of 8.
    monkeypatch.setattr(sl, 'GRASP_TOLERANCE', 0.02)
    result = sm.run_mission(sm.OPEN_LITTER, duration=600.0, camera=CAD,
                            arm=al.PickConfig(), camera_delay_s=0.3)
    assert result['collected'] == result['total']
