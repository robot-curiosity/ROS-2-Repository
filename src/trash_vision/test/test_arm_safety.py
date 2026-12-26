"""Tests for arm_safety (item 45: arm safety hardening)."""
import math
import os

import pytest
import yaml

from trash_vision import arm_logic as al
from trash_vision import arm_safety as asf

HERE = os.path.dirname(__file__)
LIMITS = list(zip(*asf.urdf_limits(True)))
STOW = list(al.DEFAULT_POSES['stow'])
HOVER = list(al.DEFAULT_POSES['hover'])


class FakeClock:
    """Clock whose time only advances when sleep is called."""

    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t

    def sleep(self, dt):
        self.t += dt


class FakeArm:
    """Backend that reaches every commanded pose at once."""

    def __init__(self, pose=None):
        self.pose = list(STOW if pose is None else pose)
        self.writes = []

    def read(self):
        return list(self.pose)

    def write(self, pose):
        self.writes.append(list(pose))
        self.pose = list(pose)


class StuckArm(FakeArm):
    """Backend whose joints never move after the first n writes."""

    def __init__(self, moving_writes):
        super().__init__()
        self.left = moving_writes

    def write(self, pose):
        self.writes.append(list(pose))
        if self.left > 0:
            self.pose = list(pose)
            self.left -= 1


class FailingArm(FakeArm):
    """Backend whose write raises after n writes, once."""

    def __init__(self, ok_writes):
        super().__init__()
        self.left = ok_writes
        self.failed = False

    def write(self, pose):
        if self.left == 0 and not self.failed:
            self.failed = True
            raise IOError('servo bus error')
        self.left -= 1
        super().write(pose)


def cfg(**kw):
    base = dict(limits=LIMITS, stow=STOW, hover=HOVER, max_speed=30.0,
                max_accel=60.0, period=0.05, move_timeout_s=10.0,
                reach_tolerance=4.0, stow_tolerance=5.0)
    base.update(kw)
    return asf.MotionConfig(**base)


def run(arm, targets, dry_run=False, **kw):
    clock = FakeClock()
    logs = []
    ok, msg = asf.run_moves(arm, targets, cfg(**kw), dry_run, logs.append,
                            clock=clock, sleep=clock.sleep)
    return ok, msg, logs, clock


# --- joint limits from the URDF ------------------------------------------

def test_urdf_limits_degrees_match_xacro():
    lo, hi = asf.urdf_limits(True)
    assert lo == [-110.0, -100.0, -96.83, -95.0, -157.21, -10.0]
    assert hi == [110.0, 100.0, 96.83, 95.0, 162.79, 100.0]


def test_urdf_limits_radians_unchanged():
    lo, hi = asf.urdf_limits(False)
    assert lo[0] == -1.91986 and hi[4] == 2.84121


def test_robot_yaml_limits_are_the_urdf_defaults():
    with open(os.path.join(HERE, '..', 'config', 'robot.yaml')) as f:
        params = yaml.safe_load(f)['arm']['ros__parameters']
    lo, hi = asf.urdf_limits(True)
    assert params['joint_min'] == lo and params['joint_max'] == hi
    assert params['dry_run'] is True


def test_default_poses_inside_urdf_limits():
    for name, pose in al.DEFAULT_POSES.items():
        assert asf.check_pose(pose, LIMITS) is None, name


def test_limits_from_params_rejects_bad_values():
    assert asf.limits_from_params([0] * 5, [1] * 5)[0] is None
    assert asf.limits_from_params([0] * 6, [0] * 6)[0] is None
    assert asf.limits_from_params([float('nan')] * 6, [1] * 6)[0] is None
    pairs, err = asf.limits_from_params([-1] * 6, [1] * 6)
    assert err is None and pairs[0] == (-1.0, 1.0)


def test_check_pose_refuses_outside_and_nan():
    assert 'shoulder_pan' in asf.check_pose([120, 0, 0, 0, 0, 0], LIMITS)
    assert 'not a finite' in asf.check_pose(
        [0, float('nan'), 0, 0, 0, 0], LIMITS)
    assert 'needs 6' in asf.check_pose([0] * 5, LIMITS)
    assert asf.check_pose([110.0, 0, 0, 0, 0, 0], LIMITS) is None


# --- hover waypoint ------------------------------------------------------

def test_leaving_stow_goes_up_then_turns_then_down():
    target = [40.0, -30.0, 60.0, 30.0, 0.0, 50.0]
    route = asf.route_via_hover(STOW, target, STOW, HOVER, 5.0)
    assert len(route) == 3
    # Up first, pan unchanged, gripper unchanged.
    assert route[0][0] == STOW[0] and route[0][1:5] == HOVER[1:5]
    assert route[0][-1] == STOW[-1]
    # Pan turns at hover height.
    assert route[1][0] == 40.0 and route[1][1:5] == HOVER[1:5]
    assert route[2] == target


def test_returning_to_stow_goes_through_hover_with_gripper_kept():
    start = [0.0, -40.0, 60.0, 30.0, 0.0, 12.0]
    route = asf.route_via_hover(start, STOW, STOW, HOVER, 5.0)
    assert route[0][1:5] == HOVER[1:5] and route[0][-1] == 12.0
    assert route[-1] == STOW
    assert len(route) == 2  # pan already at the stow pan


def test_other_moves_are_direct():
    a = [0.0, -30.0, 60.0, 30.0, 0.0, 50.0]
    b = [0.0, 0.0, 45.0, 20.0, 0.0, 50.0]
    assert asf.route_via_hover(a, b, STOW, HOVER, 5.0) == [b]
    assert asf.route_via_hover(STOW, STOW, STOW, HOVER, 5.0) == [STOW]
    assert asf.route_via_hover(STOW, b, STOW, None, 5.0) == [b]


def test_pick_sequence_first_move_from_stow_is_hover():
    targets = al.plan_sequence('pick', al.DEFAULT_POSES, 50.0, 0.0)
    wps, err = asf.plan_waypoints(STOW, targets, cfg())
    assert err is None
    assert wps[0][1:5] == HOVER[1:5]
    # It ends holding the item up in front, not folded.
    assert wps[-1][:5] == al.DEFAULT_POSES['carry'][:5]


def test_plan_refuses_hover_outside_limits():
    bad = list(HOVER)
    bad[2] = 150.0
    targets = [al.DEFAULT_POSES['pre_grasp']]
    wps, err = asf.plan_waypoints(STOW, targets, cfg(hover=bad))
    assert wps is None and err.startswith('refused: elbow_flex')


# --- speed and acceleration profile ----------------------------------------

def _steps(start, end, v, a, h):
    poses = asf.trapezoid_steps(start, end, v, a, h)
    path = [list(start)] + poses
    deltas = [max(abs(q - p) for p, q in zip(x, y))
              for x, y in zip(path, path[1:])]
    return poses, deltas


def test_trapezoid_respects_speed_and_accel():
    v, a, h = 30.0, 60.0, 0.05
    start, end = [0.0] * 6, [90.0, -45.0, 0, 0, 0, 10.0]
    poses, deltas = _steps(start, end, v, a, h)
    assert poses[-1] == end
    assert max(deltas) <= v * h + 1e-9
    # Change of step size bounded by a*h^2 (2x at the shortened last step).
    for d0, d1 in zip(deltas, deltas[1:]):
        assert abs(d1 - d0) <= 2 * a * h * h + 1e-9
    assert deltas[0] <= a * h * h
    # Duration: D/v + v/a = 3.0 + 0.5 s.
    assert len(poses) == pytest.approx(3.5 / h, abs=1)


def test_trapezoid_joints_arrive_together():
    poses = asf.trapezoid_steps([0.0] * 6, [60.0, 30.0, 0, 0, 0, 0],
                                30.0, 60.0, 0.05)
    for p in poses:
        assert p[1] == pytest.approx(p[0] / 2)


def test_trapezoid_short_move_is_triangular():
    poses, deltas = _steps([0.0] * 6, [3.0] + [0.0] * 5, 30.0, 60.0, 0.05)
    # Peak speed sqrt(D*a) = sqrt(180) < 30 deg/s.
    assert max(deltas) <= math.sqrt(180.0) * 0.05 + 1e-9
    assert poses[-1][0] == 3.0


def test_trapezoid_zero_move_and_bad_limits():
    assert asf.trapezoid_steps([1.0] * 6, [1.0] * 6, 30, 60, 0.05) == [
        [1.0] * 6]
    with pytest.raises(ValueError):
        asf.trapezoid_steps([0] * 6, [1] * 6, 0, 60, 0.05)
    with pytest.raises(ValueError):
        asf.trapezoid_steps([0] * 6, [1] * 6, 30, 60, 0)


# --- pick zone -------------------------------------------------------------

def test_target_problem():
    zone = (0.35, 0.56, 0.30)
    assert asf.target_problem((0.4, 0.0), 0.1, 1.5, *zone) is None
    assert 'no fresh' in asf.target_problem(None, 0.0, 1.5, *zone)
    assert 'no fresh' in asf.target_problem((0.4, 0.0), 2.0, 1.5, *zone)
    assert '(x 0.70' in asf.target_problem((0.7, 0.0), 0.1, 1.5, *zone)
    assert '(x 0.20' in asf.target_problem((0.2, 0.0), 0.1, 1.5, *zone)
    assert '(y -0.40' in asf.target_problem((0.4, -0.4), 0.1, 1.5, *zone)


# --- executor: dry run, refusal, timeout, stow-on-error ------------------

def test_dry_run_logs_waypoints_and_sends_nothing():
    arm = FakeArm()
    targets = al.plan_sequence('pick', al.DEFAULT_POSES, 50.0, 0.0)
    ok, msg, logs, _ = run(arm, targets, dry_run=True)
    assert ok and msg.startswith('dry run:')
    assert arm.writes == []
    assert logs and all(line.startswith('dry_run: waypoint') for line in logs)


def test_out_of_limits_target_refused_without_motion():
    arm = FakeArm()
    bad = list(al.DEFAULT_POSES['grasp'])
    bad[0] = 150.0
    ok, msg, _, _ = run(arm, [al.DEFAULT_POSES['pre_grasp'], bad])
    assert not ok and msg.startswith('refused: shoulder_pan')
    assert arm.writes == []


def test_nan_target_refused_without_motion():
    arm = FakeArm()
    ok, msg, _, _ = run(arm, [[0.0, float('nan'), 0, 0, 0, 0]])
    assert not ok and 'not a finite' in msg and arm.writes == []


def test_full_pick_and_deposit_run_and_end_at_stow():
    arm = FakeArm()
    for name in ('pick', 'deposit'):
        targets = al.plan_sequence(name, al.DEFAULT_POSES, 50.0, 0.0)
        ok, msg, _, _ = run(arm, targets)
        assert ok and msg == 'done'
    assert arm.pose == STOW
    for pose in arm.writes:
        assert asf.check_pose(pose, LIMITS) is None


def test_arm_that_stops_moving_times_out_and_reports():
    arm = StuckArm(moving_writes=15)
    targets = [al.DEFAULT_POSES['pre_grasp']]
    ok, msg, _, clock = run(arm, targets, move_timeout_s=2.0)
    assert not ok and 'did not reach' in msg
    # Stow was attempted but the arm is stuck, so that also fails.
    assert 'stow failed' in msg
    assert clock.t < 20.0


def test_streaming_longer_than_timeout_aborts_then_stows():
    arm = FakeArm()
    far = [100.0, -30.0, 60.0, 30.0, 0.0, 50.0]
    ok, msg, _, _ = run(arm, [far], max_speed=5.0, move_timeout_s=3.0)
    assert not ok and 'timed out' in msg
    # Stow-on-error ran with the same limits and also timed out (slow).
    assert 'stow' in msg


def test_error_mid_pick_stows_the_arm():
    arm = FailingArm(ok_writes=40)
    targets = al.plan_sequence('pick', al.DEFAULT_POSES, 50.0, 0.0)
    ok, msg, _, _ = run(arm, targets)
    assert not ok
    assert msg.startswith('arm error: servo bus error')
    assert msg.endswith('; stowed')
    assert arm.pose == STOW


def test_read_failure_is_reported():
    class NoRead(FakeArm):
        def read(self):
            raise IOError('no arm')

    ok, msg, _, _ = run(NoRead(), [STOW])
    assert not ok and 'cannot read arm' in msg


# --- item 56: a stalled gripper must keep its commanded squeeze ----------------

class HoldingArm(FakeArm):
    """Backend whose jaws stall on an object at 15 when told to close."""

    STALL = 15.0

    def write(self, pose):
        self.writes.append(list(pose))
        measured = list(pose)
        if pose[-1] < self.STALL:
            measured[-1] = self.STALL
        self.pose = measured


def _commanded_grips_after_close(arm, closed=0.0):
    """Commanded gripper values from the first close after the jaws opened."""
    grips = [w[-1] for w in arm.writes]
    opened = next(i for i, g in enumerate(grips) if g >= 50.0)
    first = next(i for i in range(opened, len(grips)) if grips[i] <= closed)
    return grips[first:]


def test_squeeze_stays_closed_through_lift_and_stow():
    arm = HoldingArm()
    targets = al.plan_sequence('pick', al.DEFAULT_POSES, 50.0, 0.0)
    ok, msg, _, _ = run(arm, targets)
    assert ok and msg == 'done'
    after = _commanded_grips_after_close(arm)
    assert len(after) > 20               # lift and stow were driven
    assert max(after) <= 0.0             # never relaxed to the stall value
    assert arm.pose[-1] == HoldingArm.STALL   # jaws still on the object


def test_squeeze_stays_closed_when_a_move_fails_and_stows():
    pick = al.plan_sequence('pick', al.DEFAULT_POSES, 50.0, 0.0)
    clean = HoldingArm()
    run(clean, pick)
    fail_at = len(clean.writes) - 40      # during the final move to stow

    class Dies(HoldingArm):
        died = False

        def write(self, pose):
            if len(self.writes) == fail_at and not self.died:
                self.died = True
                raise IOError('servo bus error')
            super().write(pose)

    arm = Dies()
    clock = FakeClock()
    ok, msg = asf.run_moves(arm, pick, cfg(), False, lambda m: None,
                            clock=clock, sleep=clock.sleep)
    assert not ok and 'stowed' in msg
    assert max(_commanded_grips_after_close(arm)) <= 0.0


def test_gripper_still_follows_a_new_command_to_open():
    arm = HoldingArm()
    targets = al.plan_sequence('deposit', al.DEFAULT_POSES, 50.0, 0.0)
    arm.pose = list(al.DEFAULT_POSES['stow'])
    arm.pose[-1] = HoldingArm.STALL
    ok, _, _, _ = run(arm, targets)
    assert ok
    assert max(w[-1] for w in arm.writes) == 50.0   # opened at the drop
    assert arm.writes[-1][-1] == 0.0                # closed again at stow


# --- contact while going down, and stop (Dec 25) ----------------------------

class FloorArm(FakeArm):
    """The shoulder cannot go past a limit: the hand rests on the item."""

    def write(self, pose):
        self.writes.append(list(pose))
        self.pose = [pose[0], min(pose[1], -10.0)] + list(pose[2:])


GRASP = [0.0, 0.0, 45.0, 20.0, 0.0, 100.0]


def test_contact_while_going_down_closes_there_instead_of_failing():
    arm = FloorArm([0.0, -30.0, 45.0, 20.0, 0.0, 100.0])
    clock = FakeClock()
    close, up = GRASP[:-1] + [0.0], [0.0, -30.0, 45.0, 20.0, 0.0, 0.0]
    ok, msg = asf.run_moves(arm, [GRASP, close, up], cfg(), False, print,
                            clock=clock, sleep=clock.sleep, touch_pose=GRASP)
    assert ok, msg
    shut = [w for w in arm.writes if w[-1] == 0.0][0]
    assert shut[1] == -10.0                 # closed where it rested
    assert clock.t < 10.0


def test_the_same_contact_anywhere_else_is_an_error():
    arm = FloorArm([0.0, -30.0, 45.0, 20.0, 0.0, 100.0])
    clock = FakeClock()
    ok, msg = asf.run_moves(arm, [GRASP], cfg(), False, print,
                            clock=clock, sleep=clock.sleep)
    assert not ok and 'did not reach' in msg


def test_stop_holds_in_place_and_keeps_the_grip():
    arm = FakeArm([0.0, -30.0, 45.0, 20.0, 0.0, 0.0])
    clock = FakeClock()
    target = [60.0, -30.0, 45.0, 20.0, 0.0, 0.0]
    ok, msg = asf.run_moves(arm, [target], cfg(), False, print, clock=clock,
                            sleep=clock.sleep,
                            should_stop=lambda: clock.t > 0.5)
    assert not ok and 'holding' in msg
    assert 0.0 < arm.pose[0] < 30.0 and arm.pose[-1] == 0.0
    assert arm.pose != STOW                 # it did not go on to stow
