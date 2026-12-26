"""
Pure-Python behavior state machine (no ROS): search/approach/pick/deposit.

All distances in metres, speeds in m/s and rad/s, times in seconds.
"""
import math

from dev_snapshot import search_pattern as sp

SEARCH = 'SEARCH'
APPROACH = 'APPROACH'
PICK = 'PICK'
DEPOSIT = 'DEPOSIT'
STOW = 'STOW'
RECOVER = 'RECOVER'
BLIND = 'BLIND'

DEFAULTS = {
    'search_turn_speed': 0.5,
    'approach_speed': 0.2,
    'max_turn_speed': 0.8,
    'turn_gain': 2.0,
    'min_confidence': 0.3,
    # Target floor point (normalized image y, 0=top, 1=bottom) at which the
    # item is within arm reach. TODO: Bryan to calibrate on the robot.
    'pick_floor_y': 0.85,
    'pick_center_tolerance': 0.12,
    'target_lost_timeout': 1.5,
    'stop_distance': 0.25,
    'slow_distance': 0.6,
    'avoid_turn_speed': 0.6,
    'recover_backup_speed': 0.1,
    'recover_backup_time': 1.5,
    'rear_stop_distance': 0.25,
    # Pure rotation in place swings the robot's corners sideways. Refuse to
    # spin toward a side whose sonar reads closer than this. Working value,
    # TODO: Bryan to tune once the side sonars are mounted.
    'side_clearance': 0.20,
    'pick_failures_before_recover': 2,
    'arm_timeout': 30.0,
    # APPROACH must reach the pick zone within this time or give up (blocked
    # by an obstacle, unreachable target, never centering).
    'approach_timeout': 30.0,
    # After an approach timeout, ignore detections this long so the robot
    # spins away instead of re-entering APPROACH on the same target.
    'approach_cooldown': 3.0,
    # Detections older than this are treated as absent (detector died).
    'target_stale_timeout': 1.0,
    # A sonar that reported before but has been silent this long counts as
    # blocked (range 0). One full round of 8 sensors takes about 0.7 s.
    'sonar_stale_timeout': 2.0,
    # Review finding #12 (item 49; defaults set by agent, Bryan may
    # override). SEARCH whose spin is refused (front and both sides blocked)
    # for this long enters RECOVER and backs out. 0 disables (old behavior:
    # wait at 0,0 until something moves).
    'boxed_in_reverse_after': 2.0,
    # Review finding #11: true makes a rear sonar that never reported read
    # as blocked, so RECOVER (and the boxed-in reverse) never backs up
    # blind. False treats it as not installed (old behavior).
    'recover_requires_rear': True,
    # Item 54, camera blind gap. With the CAD camera the nearest visible
    # floor point is ~0.69 m ahead of base_link but the arm picks at
    # 0.36-0.56 m, so a can is never visible in the pick zone. True: when a
    # confirmed target nears the bottom of the image, remember its position
    # in the odometry frame, drive a last blind stretch to blind_pick_x, stop
    # and give that stored position (not /vision/target) to the arm. PICK is
    # then only entered this way (pick_floor_y is unused). Needs odometry.
    # Off here so the plain logic is unchanged; config/robot.yaml turns it on.
    'blind_approach_enabled': False,
    # Normalized image y of the target's floor point at which the blind
    # stretch starts (1.0 = bottom edge of the image).
    'blind_trigger_floor_y': 0.90,
    # A target that vanished (left the view) after being seen at least this
    # low in the image also starts the blind stretch, from its stored
    # position, once it has been missing for blind_lost_after seconds.
    'blind_lost_floor_y': 0.75,
    'blind_lost_after': 0.5,
    # Stand-off: metres ahead of base_link where the target ends up. Inside
    # the pick zone 0.36-0.56 m (ROBOT_GEOMETRY.md) and inside the reach band of the
    # placeholder arm. TODO: Bryan to calibrate with the real arm.
    'blind_pick_x': 0.48,
    'blind_tolerance': 0.03,        # m, forward error that counts as arrived
    'blind_lateral_tolerance': 0.05,  # m, sideways error to start the pick
    'blind_speed': 0.12,            # m/s during the blind stretch
    'blind_max_distance': 0.60,     # m, give up after driving this far
    'blind_timeout': 10.0,          # s, give up after this long
}
# Search pattern parameters live in search_pattern.DEFAULTS (same flat
# namespace, so the node declares them together with the ones above).
DEFAULTS.update(sp.DEFAULTS)


def fresh_target(target, stamp, now, max_age):
    """Return target if it was received within max_age seconds, else None."""
    if target is None or stamp is None or now - stamp > max_age:
        return None
    return target


class Command:
    """Velocity command plus an optional arm action request.

    target_xy is set during the blind stretch and the pick that follows it:
    the stored target position in base_link (x forward, y left, metres) that
    the node must give the arm instead of /vision/target.
    """

    def __init__(self, linear=0.0, angular=0.0, arm_action=None,
                 target_xy=None):
        self.linear = linear
        self.angular = angular
        self.arm_action = arm_action
        self.target_xy = target_xy


def min_range(values):
    """Smallest finite-or-inf range; -inf (too close) counts as 0."""
    best = math.inf
    for v in values:
        if v is None or math.isnan(v):
            continue
        best = min(best, 0.0 if v == -math.inf else v)
    return best


def split_halves(values):
    """Return (left_min, right_min), sensors ordered left to right."""
    half = len(values) // 2
    return min_range(values[:half]), min_range(values[half:])


def clamp(value, limit):
    return max(-limit, min(limit, value))


def _finite(value):
    """Return the float value, or None if it is missing, not a number or NaN."""
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def to_world(pose, bx, by):
    """Base_link point (bx forward, by left) -> odometry frame (x, y)."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return x + bx * c - by * s, y + bx * s + by * c


def to_base(pose, wx, wy):
    """Odometry-frame point -> base_link (x forward, y left)."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = wx - x, wy - y
    return dx * c + dy * s, -dx * s + dy * c


def pose_at(history, stamp, max_error=0.15):
    """Return the pose recorded closest to stamp, or None.

    history holds (time, (x, y, yaw)), oldest first. None if nothing was
    recorded within max_error seconds of stamp.
    """
    best = min(history, key=lambda h: abs(h[0] - stamp), default=None)
    if best is None or abs(best[0] - stamp) > max_error:
        return None
    return best[1]


def valid_target(target, min_confidence):
    """Return True if a /vision/target dict is a usable detection.

    Every number the state machine later reads must be finite, so a NaN or a
    missing key from the detector can never reach the steering code.
    """
    if not isinstance(target, dict) or not target.get('detected'):
        return False
    confidence = _finite(target.get('confidence', 0.0))
    if confidence is None or confidence < min_confidence:
        return False
    if _finite(target.get('horizontal_error')) is None:
        return False
    floor = target.get('floor_point_normalized')
    if not isinstance(floor, dict):
        return False
    return _finite(floor.get('y')) is not None


class BehaviorMachine:
    """search -> approach -> pick -> deposit -> stow, with avoidance."""

    def __init__(self, params=None):
        self.p = dict(DEFAULTS)
        if params:
            self.p.update(params)
        self.state = SEARCH
        self.items_collected = 0
        self._last_seen = -math.inf
        self._last_target = None
        self._state_start = 0.0
        self._pick_failures = 0
        self._requested = False
        self._avoid_dir = 1.0
        self._ignore_until = -math.inf
        self._last_front_min = math.inf
        # Why the last attempt ended badly (read by trial_log.TrialRecorder).
        self.reason = None
        self._search = sp.LawnmowerSearch(self.p)
        self._pattern_active = False
        self._was_searching = False
        self._pose = None
        self._boxed_since = None
        # Blind approach (item 54): target in the odometry frame, the
        # message it came from, and the blind stretch's start.
        self._target_world = None
        self._world_source = None
        self._blind_start = None
        self._blind_pose = None
        self._pick_xy = None

    def set_param(self, name, value):
        """Change one parameter while running (live tuning)."""
        self.p[name] = value
        self._search.set_param(name, value)

    @property
    def search(self):
        """The LawnmowerSearch (waypoints, laps, skipped) for logs/tests."""
        return self._search

    _ARM_STATE = {'pick': PICK, 'deposit': DEPOSIT, 'stow': STOW}

    def _enter(self, state, now):
        self.state = state
        self._state_start = now
        self._requested = False
        self._boxed_since = None
        if state not in (BLIND, PICK):
            self._pick_xy = None
        if state == SEARCH:
            self._target_world = None
            self._world_source = None

    def arm_result(self, success, now, action=None):
        """
        Report the result of the arm service requested earlier.

        If action is given and does not belong to the current state, the
        result is stale (the state already timed out) and is ignored, so a
        late reply cannot advance or count a different phase.
        """
        if action is not None and self._ARM_STATE.get(action) != self.state:
            return
        if self.state == PICK:
            if success:
                self._pick_failures = 0
                self._enter(DEPOSIT, now)
            else:
                self._pick_failures += 1
                self.reason = 'pick_failed'
                if self._pick_failures >= self.p['pick_failures_before_recover']:
                    self._pick_failures = 0
                    self._enter(RECOVER, now)
                else:
                    self._enter(SEARCH, now)
        elif self.state == DEPOSIT:
            self.items_collected += 1 if success else 0
            self.reason = None if success else 'deposit_failed'
            self._enter(STOW, now)
        elif self.state == STOW:
            self._enter(SEARCH, now)

    def _obstacle_scale(self, front):
        """Return (speed scale 0..1, avoid turn rate) for front ranges."""
        nearest = min_range(front)
        if nearest <= self.p['stop_distance']:
            left, right = split_halves(front)
            # Turn away from the closer side (sensors ordered left->right).
            self._avoid_dir = -1.0 if left < right else 1.0
            return 0.0, self._avoid_dir * self.p['avoid_turn_speed']
        slow, stop = self.p['slow_distance'], self.p['stop_distance']
        if nearest < slow:
            return (nearest - stop) / (slow - stop), 0.0
        return 1.0, 0.0

    def step(self, now, target, front, rear, left=None, right=None,
             pose=None):
        """
        Advance one tick and return a Command.

        front/rear/left/right are lists of sonar ranges (front ordered left to
        right). left/right default to "nothing seen" so older callers work.
        pose is odometry (x, y, yaw); without it SEARCH just spins.
        """
        if pose is not None and not all(math.isfinite(v) for v in pose):
            pose = None  # bad odometry: SEARCH falls back to spinning
        self._pose = pose
        cmd = self._step(now, target, front, rear)
        limited = self._limit_spin(cmd, left, right)
        return self._check_boxed_in(now, cmd, limited)

    def _check_boxed_in(self, now, wanted, cmd):
        """
        Back out of SEARCH when every spin is refused for too long.

        ``wanted`` is the command before ``_limit_spin``; a refused spin is a
        wanted rotation that came back as (0, 0). After
        ``boxed_in_reverse_after`` seconds of that, RECOVER backs up (it
        still stops for the rear sonars).
        """
        refused = (self.state == SEARCH and wanted.angular != 0.0
                   and cmd.linear == 0.0 and cmd.angular == 0.0)
        limit = self.p['boxed_in_reverse_after']
        if not refused or limit <= 0:
            self._boxed_since = None
            return cmd
        if self._boxed_since is None:
            self._boxed_since = now
        if now - self._boxed_since >= limit:
            self.reason = 'boxed_in'
            self._enter(RECOVER, now)
        return cmd

    def _limit_spin(self, cmd, left, right):
        """
        Refuse pure rotation toward a side that has no clearance.

        Counter-clockwise (angular > 0) swings into the left side, clockwise
        into the right. In SEARCH the spin direction is flipped if the other
        side is clear and nothing is in front; otherwise the spin is zeroed.
        """
        if cmd.arm_action or cmd.angular == 0.0 or abs(cmd.linear) >= 0.02:
            return cmd
        clearance = self.p['side_clearance']
        left_min = min_range(left or [])
        right_min = min_range(right or [])
        into = left_min if cmd.angular > 0 else right_min
        if into >= clearance:
            return cmd
        away = right_min if cmd.angular > 0 else left_min
        front_ok = self._last_front_min > self.p['stop_distance']
        can_flip = away >= clearance and front_ok
        if self.state == SEARCH and can_flip and not self._pattern_active:
            self._avoid_dir = -1.0 if cmd.angular > 0 else 1.0
            return Command(0.0, -cmd.angular)
        return Command(0.0, 0.0)

    def _step(self, now, target, front, rear):
        p = self.p
        self._last_front_min = min_range(front)
        if self.state in (PICK, DEPOSIT, STOW):
            return self._arm_step(now)
        if self.state == BLIND:
            return self._blind_step(now, front)
        if self.state == RECOVER:
            return self._recover_step(now, rear)

        if now < self._ignore_until:
            target = None
        if valid_target(target, p['min_confidence']):
            self._last_seen = now
            self._last_target = target
            self._remember_world(target)
        seen = now - self._last_seen <= p['target_lost_timeout']

        scale, avoid_turn = self._obstacle_scale(front)
        if self.state == SEARCH and seen:
            self._enter(APPROACH, now)
        if self.state == APPROACH and p['blind_approach_enabled']:
            if self._blind_due(now):
                self._start_blind(now)
                if self.state == BLIND:
                    return self._blind_step(now, front)
        if self.state == APPROACH and not seen:
            self.reason = 'target_lost'
            self._enter(SEARCH, now)
        elif self.state == APPROACH and (
                now - self._state_start > p['approach_timeout']):
            self._ignore_until = now + p['approach_cooldown']
            self.reason = 'approach_timeout'
            self._last_seen = -math.inf
            self._enter(SEARCH, now)

        self._pattern_active = False
        if self.state != SEARCH:
            self._was_searching = False
        if self.state == SEARCH:
            if scale == 0.0:
                self._search.note_blocked(now)
                return Command(0.0, avoid_turn)
            if p['search_pattern'] == 'lawnmower' and self._pose:
                if not self._was_searching:
                    self._search.reset_progress(now)
                self._was_searching = True
                self._pattern_active = True
                lin, ang = self._search.step(self._pose, now)
                return Command(lin * scale, ang)
            # Spin to look around; obstacle ahead slows nothing (no motion).
            return Command(0.0, p['search_turn_speed'] * self._avoid_dir)

        # APPROACH
        tgt = self._last_target
        err = float(tgt['horizontal_error'])
        floor_y = float(tgt['floor_point_normalized']['y'])
        in_reach = floor_y >= p['pick_floor_y']
        centred = abs(err) <= p['pick_center_tolerance']
        # With the blind approach on, PICK is only entered from BLIND: the
        # detector cannot see the pick zone (item 54).
        if (in_reach and centred and now - self._last_seen < 0.5
                and not p['blind_approach_enabled']):
            self._enter(PICK, now)
            return self._arm_step(now)
        if scale == 0.0:
            return Command(0.0, avoid_turn)
        angular = clamp(-err * p['turn_gain'], p['max_turn_speed'])
        # Turn first when the target is far off-center.
        align = max(0.0, 1.0 - abs(err) / 0.5)
        return Command(p['approach_speed'] * scale * align, angular)

    def _arm_step(self, now):
        action = {PICK: 'pick', DEPOSIT: 'deposit', STOW: 'stow'}[self.state]
        xy = self._pick_xy if self.state == PICK else None
        if not self._requested:
            self._requested = True
            return Command(0.0, 0.0, action, target_xy=xy)
        if now - self._state_start > self.p['arm_timeout']:
            self.arm_result(False, now)
            self.reason = 'arm_timeout'
            return Command()
        return Command(target_xy=xy)

    # Blind approach (item 54) -------------------------------------------

    def _remember_world(self, target):
        """Store the target's position in the odometry frame (new message)."""
        if not self.p['blind_approach_enabled']:
            return
        if target is self._world_source:
            return                       # same message, pose has moved on
        self._world_source = target
        self._target_world = None
        x, y = _finite(target.get('base_x')), _finite(target.get('base_y'))
        if self._pose is None or x is None or y is None:
            return
        # base_x/base_y are true for where the robot was when the picture was
        # taken (seen_pose, set by the node), not for where it is now.
        self._target_world = to_world(
            target.get('seen_pose') or self._pose, x, y)

    def _blind_due(self, now):
        """True when the target is low enough in the image (or just left it)."""
        p = self.p
        floor = self._last_target.get('floor_point_normalized') or {}
        floor_y = _finite(floor.get('y'))
        if floor_y is None:
            return False
        if self._last_seen == now:
            return floor_y >= p['blind_trigger_floor_y']
        return (now - self._last_seen >= p['blind_lost_after']
                and floor_y >= p['blind_lost_floor_y'])

    def _give_up_blind(self, now, reason):
        """Back to SEARCH, ignoring this target for a while."""
        self.reason = reason
        self._ignore_until = now + self.p['approach_cooldown']
        self._last_seen = -math.inf
        self._enter(SEARCH, now)
        return Command()

    def _start_blind(self, now):
        if self._pose is None:
            self._give_up_blind(now, 'blind_no_odometry')
        elif self._target_world is None:
            self._give_up_blind(now, 'blind_no_position')
        else:
            self._blind_pose = self._pose
            self._enter(BLIND, now)

    def _blind_step(self, now, front):
        """Drive the stored target to blind_pick_x, stop, then PICK."""
        p = self.p
        if self._pose is None or self._target_world is None:
            return self._give_up_blind(now, 'blind_no_odometry')
        if now - self._state_start > p['blind_timeout']:
            return self._give_up_blind(now, 'blind_timeout')
        x0, y0, _ = self._blind_pose
        if math.hypot(self._pose[0] - x0, self._pose[1] - y0) \
                > p['blind_max_distance']:
            return self._give_up_blind(now, 'blind_too_far')
        tx, ty = to_base(self._pose, *self._target_world)
        self._pick_xy = (tx, ty)
        scale, _ = self._obstacle_scale(front)
        if scale == 0.0:
            return self._give_up_blind(now, 'blind_blocked')
        remaining = tx - p['blind_pick_x']
        heading = math.atan2(ty, max(tx, 0.05))
        angular = clamp(heading * p['turn_gain'], p['max_turn_speed'])
        if remaining <= p['blind_tolerance']:
            if abs(ty) <= p['blind_lateral_tolerance']:
                self._enter(PICK, now)
                return self._arm_step(now)
            return Command(0.0, angular, target_xy=self._pick_xy)
        align = max(0.0, 1.0 - abs(heading) / 0.5)
        speed = min(p['blind_speed'], remaining) * scale * align
        return Command(speed, angular, target_xy=self._pick_xy)

    def _recover_step(self, now, rear):
        p = self.p
        if now - self._state_start >= p['recover_backup_time']:
            self._enter(SEARCH, now)
            return Command()
        if min_range(rear) <= p['rear_stop_distance']:
            self._enter(SEARCH, now)
            return Command()
        return Command(-p['recover_backup_speed'], 0.0)
