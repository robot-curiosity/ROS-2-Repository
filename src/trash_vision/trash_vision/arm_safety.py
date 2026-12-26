"""Arm safety helpers (no ROS or LeRobot needed).

URDF joint limits, a raised hover waypoint around stow, a speed and
acceleration limited joint profile, pick-zone checks, and a move executor
with a per-move timeout, stow-on-error and a dry run. The arm node only
wires these to parameters and the backend, so CI can test all of it.
"""
from dataclasses import dataclass
import math
import time

from trash_vision import arm_logic as al

# SO-101 joint limits in radians, copied from the SO-101 URDF on the
# `URDF-arm` branch: src/so101_description/urdf/so101_arm_macro.xacro
# (<limit lower=... upper=...> of each revolute joint).
# These are relative to the URDF model's zero; the LeRobot calibration
# zero may differ, and LeRobot reports the gripper as 0..100 rather than
# an angle. TODO: Bryan to check them against the calibrated arm.
URDF_LIMITS_RAD = {
    'shoulder_pan': (-1.91986, 1.91986),
    'shoulder_lift': (-1.74533, 1.74533),
    'elbow_flex': (-1.69, 1.69),
    'wrist_flex': (-1.65806, 1.65806),
    'wrist_roll': (-2.74385, 2.84121),
    'gripper': (-0.174533, 1.74533),
}


def urdf_limits(use_degrees=True):
    """Return (joint_min, joint_max) lists in backend units, JOINT_NAMES order.

    Degrees are rounded to 0.01 so they read cleanly in robot.yaml.
    """
    lo, hi = [], []
    for name in al.JOINT_NAMES:
        a, b = URDF_LIMITS_RAD[name]
        if use_degrees:
            a, b = round(math.degrees(a), 2), round(math.degrees(b), 2)
        lo.append(a)
        hi.append(b)
    return lo, hi


def limits_from_params(joint_min, joint_max, n=len(al.JOINT_NAMES)):
    """Return (limits, error) with limits a list of (low, high) pairs.

    error is a string (and limits None) for a wrong length, a non-finite
    value or a low that is not below its high.
    """
    joint_min, joint_max = list(joint_min), list(joint_max)
    if len(joint_min) != n or len(joint_max) != n:
        return None, 'joint_min and joint_max need %d values each' % n
    pairs = []
    for name, a, b in zip(al.JOINT_NAMES, joint_min, joint_max):
        a, b = float(a), float(b)
        if not (math.isfinite(a) and math.isfinite(b)) or a >= b:
            return None, 'bad limits for %s: %r..%r' % (name, a, b)
        pairs.append((a, b))
    return pairs, None


def check_pose(pose, limits):
    """Return an error string if pose is non-finite or outside limits.

    Unlike clamping, this refuses the move: a pose outside the limits
    means the plan is wrong, and moving to a clamped pose is a different
    pose from the one that was planned.
    """
    pose = list(pose)
    if len(pose) != len(limits):
        return 'pose needs %d values, got %d' % (len(limits), len(pose))
    for name, value, (lo, hi) in zip(al.JOINT_NAMES, pose, limits):
        if not math.isfinite(value):
            return '%s is not a finite number' % name
        if value < lo or value > hi:
            return '%s %.2f outside limits %.2f..%.2f' % (name, value, lo, hi)
    return None


def near(a, b, tol, include_gripper=False):
    """True if every joint of a is within tol of b.

    The gripper is skipped by default: closing on a can stops it early.
    """
    n = len(a) if include_gripper else len(a) - 1
    return all(abs(x - y) <= tol for x, y in zip(a[:n], b[:n]))


def _hover_at(hover, pan, grip):
    pose = list(hover)
    pose[0] = pan
    pose[-1] = grip
    return pose


def route_via_hover(start, target, stow, hover, tol):
    """Return the waypoints to go from start to target.

    A move that leaves stow or returns to stow goes through the raised
    hover pose: first up to hover without turning the pan joint, then the
    pan joint turns at hover height, then down to the target. So the arm
    never sweeps a straight joint-space line from stow (folded next to
    the bag hoop and camera mast) to a low pose. The gripper keeps its
    starting value until the final waypoint. Any other move is direct.
    hover None disables the detour.
    """
    target = list(target)
    if hover is None:
        return [target]
    leaving = near(start, stow, tol) and not near(target, stow, tol)
    arriving = near(target, stow, tol) and not near(start, stow, tol)
    if not (leaving or arriving):
        return [target]
    grip = start[-1]
    first = _hover_at(hover, start[0], grip)
    second = _hover_at(hover, target[0], grip)
    route = [first]
    if second != first:
        route.append(second)
    route.append(target)
    return route


def trapezoid_steps(start, end, max_speed, max_accel, period):
    """Return poses sampled every period from start to end.

    All joints move together along the straight joint-space line. The
    joint with the largest change follows a trapezoidal speed profile
    (speed <= max_speed, acceleration <= max_accel, in backend units per
    second); the others are scaled so they arrive together. The last pose
    is exactly end. Raises ValueError for non-positive limits or period.
    """
    if not (max_speed > 0 and max_accel > 0 and period > 0):
        raise ValueError('max_speed, max_accel and period must be > 0')
    start, end = list(start), list(end)
    delta = [e - s for s, e in zip(start, end)]
    dist = max(abs(d) for d in delta) if delta else 0.0
    if dist == 0:
        return [end]
    t_acc = max_speed / max_accel
    d_acc = 0.5 * max_accel * t_acc ** 2
    if 2 * d_acc >= dist:
        t_acc = math.sqrt(dist / max_accel)
        d_acc = 0.5 * dist
        v_peak = max_accel * t_acc
        t_cruise = 0.0
    else:
        v_peak = max_speed
        t_cruise = (dist - 2 * d_acc) / max_speed
    total = 2 * t_acc + t_cruise

    def travelled(t):
        if t < t_acc:
            return 0.5 * max_accel * t ** 2
        if t < t_acc + t_cruise:
            return d_acc + v_peak * (t - t_acc)
        left = max(0.0, total - t)
        return dist - 0.5 * max_accel * left ** 2

    steps = max(1, int(math.ceil(total / period - 1e-9)))
    poses = []
    for k in range(1, steps):
        f = travelled(k * period) / dist
        poses.append([s + d * f for s, d in zip(start, delta)])
    poses.append(end)
    return poses


def target_problem(target, age, max_age, zone_min_x, zone_max_x,
                   zone_max_abs_y):
    """Return why a pick target must be refused, or None if it is fine.

    target is (base_x, base_y) in base_link metres or None; age is its
    age in seconds.
    """
    if target is None or age > max_age:
        return 'no fresh target with base_x/base_y'
    x, y = target
    if not (zone_min_x <= x <= zone_max_x):
        return 'outside pick zone (x %.2f m)' % x
    if abs(y) > zone_max_abs_y:
        return 'outside pick zone (y %.2f m)' % y
    return None


TOUCH_WAIT_S = 0.7   # still this long short of a touch pose = resting on something


class StopRequested(Exception):
    """Someone asked the arm to stop: hold here, do not go to stow."""


class MoveError(Exception):
    """A move did not finish (timeout or arm not reaching the pose)."""


@dataclass
class MotionConfig:
    """Limits for executing arm moves (backend units, seconds).

    Speed and acceleration defaults are conservative agent choices, not
    measured: TODO: Bryan to tune on the real arm.
    """

    limits: list
    stow: list
    hover: list = None
    max_speed: float = 30.0       # units/s for the fastest joint
    max_accel: float = 60.0       # units/s^2
    period: float = 0.05          # s between commanded poses
    move_timeout_s: float = 10.0  # s allowed per waypoint, incl. settling
    reach_tolerance: float = 4.0  # units, arm counts as at the waypoint
    stow_tolerance: float = 5.0   # units, pose counts as stow (for hover)


def plan_waypoints(current, targets, cfg):
    """Return (waypoints, error) for a list of targets from current.

    Each target is routed through hover where needed and every waypoint
    (hover included) is checked against the limits before anything moves.
    """
    waypoints = []
    prev = list(current)
    for target in targets:
        for wp in route_via_hover(prev, target, cfg.stow, cfg.hover,
                                  cfg.stow_tolerance):
            err = check_pose(wp, cfg.limits)
            if err:
                return None, 'refused: ' + err
            waypoints.append(wp)
            prev = wp
    return waypoints, None


def _move(backend, waypoint, cfg, clock, sleep, commanded=None, touch=False):
    """Move to waypoint and return it (the last COMMANDED pose).

    The profile starts from the measured joints, but its gripper value is the
    last commanded one (commanded, when given). A gripper stalled on an
    object measures more open than it was told to close; starting from the
    measured value would command it back to the stall position and drop the
    squeeze at the start of every move (item 56).

    touch: the arm may be stopped by the object or the floor here (going down
    to grasp). It then stops pushing and carries on from where it is, as on
    the real arm on Dec 24. Anywhere else that is an error.
    """
    start = backend.read()
    if commanded is not None:
        start[-1] = commanded[-1]
    t0 = clock()
    for pose in trapezoid_steps(start, waypoint, cfg.max_speed,
                                cfg.max_accel, cfg.period):
        if clock() - t0 > cfg.move_timeout_s:
            raise MoveError('move timed out after %.1f s'
                            % cfg.move_timeout_s)
        backend.write(pose)
        sleep(cfg.period)
    sent = clock()
    while not near(backend.read(), waypoint, cfg.reach_tolerance):
        if touch and clock() - sent > TOUCH_WAIT_S:
            rest = list(backend.read())
            rest[-1] = waypoint[-1]
            backend.write(rest)
            return rest
        if clock() - t0 > cfg.move_timeout_s:
            raise MoveError('arm did not reach %s within %.1f s'
                            % (_fmt(waypoint), cfg.move_timeout_s))
        sleep(cfg.period)
    return list(waypoint)


def _fmt(pose):
    return '[' + ', '.join('%.1f' % v for v in pose) + ']'


def stow(backend, cfg, clock=time.monotonic, sleep=time.sleep,
         commanded=None):
    """Move to stow (through hover). Raises on failure.

    commanded is the last commanded pose, if any (see _move).
    """
    current = backend.read()
    if commanded is not None:
        current[-1] = commanded[-1]
    waypoints, err = plan_waypoints(current, [cfg.stow], cfg)
    if err:
        raise MoveError(err)
    for wp in waypoints:
        commanded = _move(backend, wp, cfg, clock, sleep, commanded)


def run_moves(backend, targets, cfg, dry_run, log,
              clock=time.monotonic, sleep=time.sleep, touch_pose=None,
              should_stop=None):
    """Plan and execute targets. Return (ok, message).

    Nothing moves if any waypoint is outside the limits. With dry_run the
    planned waypoints are only passed to log and nothing is written to
    the backend. If a move fails or times out, the arm is sent to stow
    (stow-on-error) and the message says whether that worked.
    touch_pose (the grasp pose): contact there is expected, see _move. If the
    arm rests on something, the jaws close where it stopped.
    should_stop() is asked before every step. Once it is true the arm holds
    where it is, the jaws keep their last command, and nothing else moves.
    """
    def step(seconds):
        if should_stop is not None and should_stop():
            raise StopRequested()
        sleep(seconds)

    try:
        current = backend.read()
    except Exception as exc:
        return False, 'arm error: cannot read arm: %s' % exc
    waypoints, err = plan_waypoints(current, targets, cfg)
    if err:
        return False, err
    if dry_run:
        for i, wp in enumerate(waypoints):
            log('dry_run: waypoint %d/%d %s' % (i + 1, len(waypoints),
                                                _fmt(wp)))
        return True, ('dry run: %d waypoints planned, nothing sent'
                      % len(waypoints))
    commanded = None      # last commanded pose; keeps a held grip closed
    try:
        rest = None       # where the arm stopped short of touch_pose, if it did
        for wp in waypoints:
            touch = touch_pose is not None and list(wp[:-1]) == list(
                touch_pose[:-1])
            if touch and rest is not None:
                wp = rest[:-1] + [wp[-1]]       # close there, do not push on
            commanded = _move(backend, wp, cfg, clock, step, commanded, touch)
            if touch and rest is None and commanded != list(wp):
                rest = commanded
    except StopRequested:
        held = list(backend.read())
        if commanded is not None:
            held[-1] = commanded[-1]
        backend.write(held)
        return False, 'stopped, holding here'
    except Exception as exc:
        message = 'arm error: %s' % exc
        try:
            stow(backend, cfg, clock, step, commanded)
            message += '; stowed'
        except StopRequested:
            message += '; stopped on the way to stow, holding here'
        except Exception as stow_exc:
            message += '; stow failed: %s' % stow_exc
        return False, message
    return True, 'done'
