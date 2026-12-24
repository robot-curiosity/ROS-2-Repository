"""Grasp test runner logic (no ROS, LeRobot, serial port or camera needed).

Runs grasp trials on the SO-101 arm and writes ``curiosity.grasp_trial/1``
records through ``grasp_log.dumps`` (docs/GRASP_LOG_FORMAT.md). Everything
that touches hardware sits behind two tiny interfaces (an arm backend and a
camera) so the dry backend, the limits and the batch logic run in CI.

Safety rules that plans and commands can NOT change (see ``Limits``): joint
limits, a workspace box above the table, max speed, gripper torque at 50
percent, load and temperature stops, a move timeout, a camera-lost stop, and
a stop file / Ctrl-C that both lead to a safe stop. Going live needs the
unlock in robot.yaml, ``--live`` and a typed confirmation (``live_gate``).
"""
import csv
from dataclasses import dataclass, field
import datetime
import math
import os
import subprocess

from trash_vision import arm_kinematics as ak
from trash_vision import arm_logic as al
from trash_vision import arm_safety as asf
from trash_vision import config_logic as cl
from trash_vision import grasp_log as gl

MAX_TRIALS = 20                 # per batch, then stop and summarise
MAX_ATTEMPTS = 3                # attempts per trial (retries use the same trial_id)
MAX_GRIPPER_TORQUE = 0.5        # the gripper is never allowed more than this
CONFIRM_PHRASE = 'MOVE THE ARM'
AIM_ERRORS_MM = (0, 5, 10, 20, 30)
BATCH_TYPES = ('reach_map', 'object_fit', 'grip_hold', 'repeatability',
               'pick_reset', 'aim_error')
PICK_TYPES = ('grip_hold', 'pick_reset', 'aim_error')   # lift and hold
RETRY_FAILURES = ('missed', 'slipped', 'pushed_away')
MAX_HOLD_S = 30.0
SCHEMA_ENGINE = 'grasp_runner 1'

# Used ONLY in dry runs when robot.yaml has no value yet. Live mode refuses
# to start while any of the real values is unset. Not measured.
DRY_FALLBACK = {
    'arm_base_height_m': 0.2005,    # CAD, docs/ROBOT_GEOMETRY.md, not measured
    'workspace_x_min_m': 0.093,     # rig zone (0.36 - 0.267, ROBOT_GEOMETRY), not measured
    'workspace_x_max_m': 0.293,
    'workspace_y_abs_max_m': 0.30,
    'workspace_z_max_m': 0.25,      # agent placeholder for dry runs
    'load_stop': 700.0,             # agent placeholder for dry runs
    'temp_stop_c': 55.0,            # agent placeholder for dry runs
}
UNSET_NAMES = ('arm_base_height_m', 'workspace_x_min_m', 'workspace_x_max_m',
               'workspace_y_abs_max_m', 'workspace_z_max_m', 'load_stop',
               'temp_stop_c', 'camera_source')


class RunnerError(Exception):
    """A command was refused before anything moved."""


class Stop(Exception):
    """A safety stop. ``failure`` is the grasp_log failure code."""

    def __init__(self, reason, failure):
        """Keep the reason text and the log failure code."""
        super().__init__(reason)
        self.reason = reason
        self.failure = failure


# ------------------------------------------------------------------ limits

@dataclass
class Limits:
    """Everything a command or a plan file cannot change."""

    joint_limits: list
    box: tuple                  # xmin, xmax, ymin, ymax, zmin, zmax (arm base frame)
    arm_base_height_m: float
    stow: list
    hover: list
    max_speed: float
    max_accel: float
    period: float
    move_timeout_s: float
    reach_tolerance: float
    stow_tolerance: float
    gripper_open: float
    gripper_closed: float
    grasp_min_gap: float
    gripper_torque: float
    load_stop: float
    temp_stop_c: float
    unset: list = field(default_factory=list)
    from_fallback: list = field(default_factory=list)

    def motion(self, slow=1.0):
        """Return an arm_safety.MotionConfig.

        slow < 1 scales the speed down and the move timeout up.
        """
        return asf.MotionConfig(
            limits=self.joint_limits, stow=self.stow, hover=self.hover,
            max_speed=self.max_speed * slow, max_accel=self.max_accel * slow,
            period=self.period, move_timeout_s=self.move_timeout_s / slow,
            reach_tolerance=self.reach_tolerance,
            stow_tolerance=self.stow_tolerance)


def build_limits(config):
    """Return Limits from a loaded robot.yaml (``arm`` + ``grasp_runner``).

    Real values that are unset are listed in ``unset``; a dry run uses the
    DRY_FALLBACK value for them (listed in ``from_fallback``). A value out
    of range raises RunnerError.
    """
    arm = cl.node_params(config, 'arm')
    run = cl.node_params(config, 'grasp_runner')
    urdf_min, urdf_max = asf.urdf_limits(True)
    pairs, err = asf.limits_from_params(
        arm.get('joint_min') or urdf_min, arm.get('joint_max') or urdf_max)
    if err:
        raise RunnerError(err)
    values, unset, fallback = {}, [], []
    for name in UNSET_NAMES:
        if name == 'camera_source':
            if cl.is_unset(run.get(name)):
                unset.append(name)
            continue
        raw = run.get(name)
        if raw is None or cl.is_unset(raw):
            unset.append(name)
            fallback.append(name)
            values[name] = DRY_FALLBACK[name]
        else:
            values[name] = float(raw)
    height = values['arm_base_height_m']
    margin = float(run.get('table_margin_m', 0.01))
    y = values['workspace_y_abs_max_m']
    box = (values['workspace_x_min_m'], values['workspace_x_max_m'], -y, y,
           -height + margin, -height + values['workspace_z_max_m'])
    if not (box[0] < box[1] and box[4] < box[5]):
        raise RunnerError('workspace box is empty: %s' % (box,))
    torque = min(float(run.get('gripper_torque_fraction',
                               MAX_GRIPPER_TORQUE)), MAX_GRIPPER_TORQUE)
    if not torque > 0:
        raise RunnerError('gripper_torque_fraction must be above 0')
    poses, _ = al.build_poses({
        n: arm['pose_' + n] for n in al.DEFAULT_POSES
        if ('pose_' + n) in arm})
    return Limits(
        joint_limits=pairs, box=box, arm_base_height_m=height,
        stow=poses['stow'], hover=poses['hover'],
        max_speed=min(float(arm.get('max_speed', 30.0)),
                      float(run.get('max_speed', 20.0))),
        max_accel=float(arm.get('max_accel', 60.0)),
        period=float(arm.get('step_period_s', 0.05)),
        move_timeout_s=float(arm.get('move_timeout_s', 10.0)),
        reach_tolerance=float(arm.get('reach_tolerance', 4.0)),
        stow_tolerance=float(arm.get('stow_tolerance', 5.0)),
        gripper_open=float(arm.get('gripper_open', 50.0)),
        gripper_closed=float(arm.get('gripper_closed', 0.0)),
        grasp_min_gap=float(arm.get('grasp_min_gap', 5.0)),
        gripper_torque=torque, load_stop=values['load_stop'],
        temp_stop_c=values['temp_stop_c'], unset=unset,
        from_fallback=fallback)


def box_problem(xyz, box):
    """Return why xyz (arm base frame, m) is outside the workspace, or None."""
    if len(xyz) != 3 or not all(
            isinstance(v, (int, float)) and math.isfinite(v) for v in xyz):
        return 'point needs three finite numbers'
    names = ('x', 'y', 'z')
    for i, name in enumerate(names):
        lo, hi = box[2 * i], box[2 * i + 1]
        if not lo <= xyz[i] <= hi:
            return '%s %.3f m outside workspace %.3f..%.3f' % (
                name, xyz[i], lo, hi)
    return None


@dataclass
class IkConfig:
    """Joint mapping for IK (same parameters as the arm node)."""

    approach_deg: tuple = (-90.0, -75.0, -60.0)
    joint_sign: tuple = (1.0, 1.0, 1.0, 1.0)
    joint_offset: tuple = (0.0, 0.0, 0.0, 0.0)
    use_degrees: bool = True


def ik_config(config):
    """Return IkConfig from the arm parameters in robot.yaml."""
    arm = cl.node_params(config, 'arm')
    base = IkConfig()
    return IkConfig(
        approach_deg=tuple(arm.get('ik_approach_deg', base.approach_deg)),
        joint_sign=tuple(arm.get('ik_joint_sign', base.joint_sign)),
        joint_offset=tuple(arm.get('ik_joint_offset', base.joint_offset)),
        use_degrees=bool(arm.get('use_degrees', True)))


def ik_pose(xyz, ik, gripper):
    """Return the 6-value pose that puts the gripper tip at xyz, or None.

    xyz is in the arm base frame of docs/GRASP_LOG_FORMAT.md (the same frame
    ``arm_kinematics`` uses). Tries the approach angles steepest first,
    never clamps.
    """
    for deg in ik.approach_deg:
        sol = ak.solve(ak.SO101, tuple(xyz), math.radians(deg))
        if sol is None:
            continue
        joints = (sol.shoulder_pan, sol.shoulder_lift, sol.elbow_flex,
                  sol.wrist_flex)
        out = [al._to_backend(j, ik.joint_sign[i], ik.joint_offset[i],
                              ik.use_degrees) for i, j in enumerate(joints)]
        return out + [0.0, gripper]
    return None


# ------------------------------------------------------------ live gating

def live_gate(config, live_flag, backend_name, tty, ask):
    """Return (ok, message). ALL gates must pass to go live.

    1. ``grasp_runner.live_unlocked`` is exactly true in robot.yaml (only
       Bryan or Christopher edit it; nothing here ever writes it).
    2. the ``--live`` flag.
    3. ``MOVE THE ARM`` typed at a terminal (``tty`` is True and ``ask``
       reads a line); a pipe or script cannot answer it.
    Then the real limit values must all be filled in.
    """
    run = cl.node_params(config, 'grasp_runner')
    if backend_name != 'lerobot':
        return False, 'not live: backend is %s' % backend_name
    if run.get('live_unlocked') is not True:
        return False, ('refused: grasp_runner.live_unlocked is not true in '
                       'robot.yaml (only Bryan or Christopher set it)')
    if not live_flag:
        return False, 'refused: the lerobot backend needs --live'
    if not tty:
        return False, 'refused: the typed confirmation needs a terminal'
    limits = build_limits(config)
    if limits.unset:
        return False, ('refused: TODO: Bryan to measure, unset: '
                       + ', '.join(limits.unset))
    typed = ask('Arm will MOVE. Hand on the power switch, area clear. '
                'Type "%s" to continue: ' % CONFIRM_PHRASE)
    if typed.strip() != CONFIRM_PHRASE:
        return False, 'refused: confirmation not typed'
    return True, 'live'


# --------------------------------------------------------------- backends

class VirtualClock:
    """A clock that only moves when slept on (dry runs never wait)."""

    def __init__(self):
        """Start at zero."""
        self.t = 0.0

    def now(self):
        """Return the virtual time in seconds."""
        return self.t

    def sleep(self, seconds):
        """Advance the virtual time."""
        self.t += max(0.0, seconds)


class DryBackend:
    """Arm backend that only remembers the pose. Opens nothing."""

    name = 'dry'
    live = False

    def __init__(self, pose=None):
        """Start at the given pose (stow by default)."""
        self.pose = list(al.DEFAULT_POSES['stow'] if pose is None else pose)
        self.load = None
        self.temp_c = None
        self.voltage_v = None
        self.gripper_floor = None   # a fake object that stalls the gripper

    def read(self):
        """Return the stored pose."""
        return list(self.pose)

    def write(self, pose):
        """Store the commanded pose (the gripper stops at an object)."""
        pose = list(pose)
        if self.gripper_floor is not None:
            pose[-1] = max(pose[-1], self.gripper_floor)
        self.pose = pose

    def telemetry(self):
        """Return load, temperature and voltage (None = not reported)."""
        return {'load': self.load, 'temp_c': self.temp_c,
                'voltage_v': self.voltage_v}

    def set_gripper_torque(self, fraction):
        """Nothing to limit."""

    def close(self):
        """Nothing to release."""


class LeRobotArm:
    """Live backend: arm_node's LeRobotBackend plus servo telemetry.

    ``inner`` is an ``arm_node.LeRobotBackend`` (it owns the connection).
    The LeRobot register names below are from memory of the Feetech
    STS3215 table and need checking on the Pi: TODO: Bryan to verify
    against the installed LeRobot version (a hardware test row covers it).
    Anything the servo does not report comes back as None.
    """

    name = 'lerobot'
    live = True

    def __init__(self, inner):
        """Wrap a connected LeRobotBackend."""
        self.inner = inner

    def read(self):
        """Return the measured joint positions."""
        return self.inner.read()

    def write(self, pose):
        """Send a pose to the servos."""
        self.inner.write(pose)

    def _bus(self):
        return self.inner._robot.bus

    def _read_register(self, register):
        try:
            values = self._bus().sync_read(register, normalize=False)
            return [float(v) for v in values.values()]
        except Exception:
            return None

    def telemetry(self):
        """Return the worst load and temperature and the lowest voltage."""
        load = self._read_register('Present_Load')
        temp = self._read_register('Present_Temperature')
        volt = self._read_register('Present_Voltage')
        return {
            'load': max(abs(v) for v in load) if load else None,
            'temp_c': max(temp) if temp else None,
            # Present_Voltage is in 0.1 V steps on Feetech servos.
            'voltage_v': min(volt) / 10.0 if volt else None,
        }

    def set_gripper_torque(self, fraction):
        """Limit the gripper torque (0..1 of the servo maximum) and read back.

        Raises RunnerError when the limit cannot be set and confirmed, so
        live mode never runs with an unknown gripper torque.
        """
        value = int(round(fraction * 1000))
        try:
            bus = self._bus()
            bus.write('Torque_Limit', 'gripper', value)
            back = bus.read('Torque_Limit', 'gripper', normalize=False)
        except Exception as exc:
            raise RunnerError('cannot set the gripper torque limit: %s'
                              % exc)
        if int(back) > value:
            raise RunnerError('gripper torque limit reads back %s, wanted %s'
                              % (back, value))

    def close(self):
        """Disconnect (releases servo torque on LeRobot's defaults)."""
        self.inner.close()


class DryCamera:
    """Camera that opens nothing and saves nothing."""

    live = False

    def __init__(self):
        """Count the photos asked for, so tests can see them."""
        self.requested = []
        self.fail = False

    def capture(self, path):
        """Return True; nothing is written."""
        if self.fail:
            return False
        self.requested.append(path)
        return True

    def close(self):
        """Nothing to release."""


class CvCamera:
    """Live camera: one frame per photo through OpenCV (lazy import)."""

    live = True

    def __init__(self, source):
        """Open the camera source (device number or URL)."""
        import cv2
        self._cv2 = cv2
        self._cap = cv2.VideoCapture(
            int(source) if str(source).isdigit() else source)
        if not self._cap.isOpened():
            raise RunnerError('cannot open camera %s' % source)

    def capture(self, path):
        """Save one frame to path; False if the camera gave none."""
        ok, frame = self._cap.read()
        if not ok or frame is None:
            return False
        os.makedirs(os.path.dirname(path), exist_ok=True)
        return bool(self._cv2.imwrite(path, frame))

    def close(self):
        """Release the camera."""
        self._cap.release()


# ---------------------------------------------------------------- context

class Context:
    """One run: backend, limits, clock and the safety checks."""

    def __init__(self, backend, camera, limits, ik, out_dir, clock=None,
                 stop_file='', interrupted=None, sample_period_s=0.1):
        """Bundle everything a move needs; ``clock`` has now() and sleep()."""
        self.backend = backend
        self.camera = camera
        self.limits = limits
        self.ik = ik
        self.out_dir = out_dir
        self.clock = clock if clock is not None else VirtualClock()
        self.stop_file = stop_file
        self.interrupted = interrupted or (lambda: False)
        self.sample_period_s = sample_period_s
        self.commanded = list(backend.read())
        self.samples = []
        self.max_load = None
        self.max_temp = None
        self._last_sample = None
        self.ignore_stops = False
        self.phase = ''

    # -- safety checks, run before every commanded step
    def check_safe(self):
        """Raise Stop for a stop file, Ctrl-C, load or temperature."""
        if self.ignore_stops:
            return
        if self.interrupted():
            raise Stop('interrupted (Ctrl-C)', 'stopped_by_human')
        if self.stop_file and os.path.exists(self.stop_file):
            raise Stop('stop file present', 'stopped_by_human')
        tele = self.backend.telemetry()
        load, temp = tele.get('load'), tele.get('temp_c')
        if load is not None:
            self.max_load = max(self.max_load or 0.0, abs(load))
            if abs(load) > self.limits.load_stop:
                raise Stop('servo load %.0f above stop %.0f'
                           % (abs(load), self.limits.load_stop), 'overload')
        if temp is not None:
            self.max_temp = max(self.max_temp or 0.0, temp)
            if temp > self.limits.temp_stop_c:
                raise Stop('servo temperature %.0f C above stop %.0f C'
                           % (temp, self.limits.temp_stop_c), 'overheat')

    def sample(self, force=False):
        """Record time, commanded and measured joints and telemetry."""
        now = self.clock.now()
        if (not force and self._last_sample is not None
                and now - self._last_sample < self.sample_period_s):
            return
        self._last_sample = now
        tele = self.backend.telemetry()
        self.samples.append({
            't_s': round(now, 3), 'phase': self.phase,
            'cmd': list(self.commanded), 'meas': self.backend.read(),
            'load': tele.get('load'), 'temp_c': tele.get('temp_c'),
            'voltage_v': tele.get('voltage_v')})


def _step(ctx, pose, t0, timeout):
    if ctx.clock.now() - t0 > timeout:
        raise Stop('move timed out after %.1f s' % timeout, 'timeout')
    ctx.check_safe()
    err = asf.check_pose(pose, ctx.limits.joint_limits)
    if err:
        raise RunnerError('refused: ' + err)
    ctx.backend.write(pose)
    ctx.commanded = list(pose)
    ctx.sample()
    ctx.clock.sleep(ctx.limits.period)


def move_to_pose(ctx, target, slow=1.0):
    """Move the arm to a 6-value pose, through hover when leaving stow.

    Every waypoint is checked against the joint limits BEFORE anything
    moves, every step against the safety stops. The gripper value stays
    what was last COMMANDED (not what the servo measures), so a stalled
    gripper never loosens while the arm moves.
    """
    target = list(target)
    cfg = ctx.limits.motion(slow)
    waypoints, err = asf.plan_waypoints(ctx.commanded, [target], cfg)
    if err:
        raise RunnerError(err)
    for wp in waypoints:
        t0 = ctx.clock.now()
        for pose in asf.trapezoid_steps(ctx.commanded, wp, cfg.max_speed,
                                        cfg.max_accel, cfg.period):
            _step(ctx, pose, t0, cfg.move_timeout_s)
        while not asf.near(ctx.backend.read(), wp, cfg.reach_tolerance):
            if ctx.clock.now() - t0 > cfg.move_timeout_s:
                raise Stop('arm did not reach the waypoint within %.1f s'
                           % cfg.move_timeout_s, 'timeout')
            ctx.check_safe()
            ctx.clock.sleep(cfg.period)
    ctx.sample(force=True)


def move_gripper(ctx, value):
    """Move only the gripper to value (clamped to open/closed by refusal)."""
    lo = min(ctx.limits.gripper_closed, ctx.limits.gripper_open)
    hi = max(ctx.limits.gripper_closed, ctx.limits.gripper_open)
    if not lo <= value <= hi:
        raise RunnerError('gripper %.1f outside %.1f..%.1f' % (value, lo, hi))
    pose = list(ctx.commanded)
    pose[-1] = value
    move_to_pose(ctx, pose)


def move_to_xyz(ctx, xyz, gripper=None):
    """Move the gripper tip to xyz (arm base frame) with the workspace box."""
    problem = box_problem(xyz, ctx.limits.box)
    if problem:
        raise RunnerError('refused: ' + problem)
    grip = ctx.commanded[-1] if gripper is None else gripper
    pose = ik_pose(xyz, ctx.ik, grip)
    if pose is None:
        raise RunnerError('refused: target not reachable by the arm')
    move_to_pose(ctx, pose)
    return pose


def safe_stop(ctx):
    """Stop commanding, then try one slow stow. Return a message.

    The gripper keeps its commanded value, so a held object is not dropped.
    If the stow fails the message says to hold the arm.
    """
    ctx.ignore_stops = True
    try:
        move_to_pose(ctx, list(ctx.limits.stow[:-1]) + [ctx.commanded[-1]],
                     slow=0.5)
        return 'safe stop: stowed'
    except Exception as exc:
        return 'safe stop: stow failed (%s); hold the arm' % exc
    finally:
        ctx.ignore_stops = False


def take_photo(ctx, name):
    """Save a photo into out_dir/photos; return its path, or raise Stop.

    A camera that gives no frame is a camera-lost stop. The dry camera
    writes nothing and the path comes back as None.
    """
    path = os.path.join(ctx.out_dir, 'photos', name + '.jpg')
    if not ctx.camera.capture(path):
        raise Stop('camera lost', 'other')
    return path if getattr(ctx.camera, 'live', False) else None


# ------------------------------------------------------------------ plans

def _xyz(value, label, errors):
    if (isinstance(value, list) and len(value) == 3 and all(
            isinstance(v, (int, float)) and not isinstance(v, bool)
            and math.isfinite(v) for v in value)):
        return [float(v) for v in value]
    errors.append('%s: needs [x, y, z] in metres' % label)
    return None


def _int(plan, key, default, lo, hi, errors):
    value = plan.get(key, default)
    if (isinstance(value, bool) or not isinstance(value, int)
            or not lo <= value <= hi):
        errors.append('%s: whole number %d..%d' % (key, lo, hi))
        return default
    return value


def parse_plan(plan):
    """Return (specs, meta, errors) from a plan dict.

    specs is the list of trial specs (at most MAX_TRIALS; a longer plan is
    refused, not cut). meta has the batch type, run_id, object, attempts.
    """
    errors = []
    if not isinstance(plan, dict):
        return [], {}, ['plan must be a JSON object']
    kind = plan.get('type')
    if kind not in BATCH_TYPES:
        return [], {}, ['type must be one of %s' % ', '.join(BATCH_TYPES)]
    obj = plan.get('object') or {}
    meta = {
        'type': kind, 'run_id': plan.get('run_id'),
        'object': {
            'type': obj.get('type', 'can'),
            'orientation': obj.get('orientation', 'lying'),
            'size_m': obj.get('size_m', [0.121, 0.066, 0.066]),
            'mass_kg': obj.get('mass_kg')},
        'max_attempts': _int(plan, 'max_attempts', 1, 1, MAX_ATTEMPTS,
                             errors),
        'hold_s': gl.HOLD_GOAL_S + 0.5}
    if kind == 'grip_hold':
        meta['hold_s'] = plan.get('hold_s', 10.0)
    if kind == 'grip_hold' and not (
            isinstance(meta['hold_s'], (int, float))
            and gl.HOLD_GOAL_S <= meta['hold_s'] <= MAX_HOLD_S):
        errors.append('hold_s: %.0f..%.0f seconds'
                      % (gl.HOLD_GOAL_S, MAX_HOLD_S))
    specs = []
    if kind in ('reach_map', 'object_fit'):
        key = 'points' if kind == 'reach_map' else 'spots'
        raw = plan.get(key)
        if not isinstance(raw, list) or not raw:
            errors.append('%s: a list of [x, y, z]' % key)
            raw = []
        for i, p in enumerate(raw):
            xyz = _xyz(p, '%s[%d]' % (key, i), errors)
            if xyz:
                specs.append({'xyz': xyz})
    else:
        spot = _xyz(plan.get('spot'), 'spot', errors) if kind != 'pick_reset' \
            else None
        if kind == 'pick_reset':
            raw = plan.get('spots')
            if not isinstance(raw, list) or len(raw) < 2:
                errors.append('spots: at least two [x, y, z] spots')
                raw = []
            spots = [_xyz(p, 'spots[%d]' % i, errors)
                     for i, p in enumerate(raw)]
            count = _int(plan, 'trials', len(spots), 1, MAX_TRIALS, errors)
            if all(spots) and spots:
                for n in range(count):
                    specs.append({'xyz': spots[n % len(spots)],
                                  'place_xyz': spots[(n + 1) % len(spots)]})
        elif spot:
            if kind == 'aim_error':
                errs = plan.get('errors_mm', list(AIM_ERRORS_MM))
                if (not isinstance(errs, list) or not errs
                        or any(e not in AIM_ERRORS_MM for e in errs)):
                    errors.append('errors_mm: values from %s'
                                  % (AIM_ERRORS_MM,))
                    errs = []
                axis = plan.get('direction', 'y')
                if axis not in ('x', 'y'):
                    errors.append("direction: 'x' or 'y'")
                    axis = 'y'
                repeats = _int(plan, 'repeats', 1, 1, MAX_TRIALS, errors)
                for e in errs:
                    for _ in range(repeats):
                        if axis == 'x':
                            est = [spot[0] + e / 1000.0, spot[1], spot[2]]
                        else:
                            est = [spot[0], spot[1] + e / 1000.0, spot[2]]
                        specs.append({'xyz': spot, 'est_xyz': est,
                                      'error_mm': float(e)})
            else:
                repeats = _int(plan, 'repeats', 3, 1, MAX_TRIALS, errors)
                specs = [{'xyz': spot} for _ in range(repeats)]
    if len(specs) > MAX_TRIALS:
        errors.append('at most %d trials per batch, plan has %d'
                      % (MAX_TRIALS, len(specs)))
    if not specs and not errors:
        errors.append('plan has no trials')
    for n, spec in enumerate(specs, 1):
        spec['trial_id'] = '%04d' % n
    return specs, meta, errors


# ---------------------------------------------------------------- trials

def _record(ctx, meta, spec, attempt, run_id, outcome, files, source,
            commit, camera_id):
    obj = meta['object']
    est = spec.get('est_xyz', spec['xyz'])
    kind = meta['type']
    if kind == 'reach_map':
        obj = {'type': 'other', 'orientation': 'unknown', 'size_m': None,
               'mass_kg': None}
    true_xyz = None if kind == 'reach_map' else spec['xyz']
    grasp_xyz = None
    if outcome.get('grasp_xyz') is not None:
        grasp_xyz = outcome['grasp_xyz']
    record = {
        'schema': gl.SCHEMA, 'run_id': run_id,
        'trial_id': spec['trial_id'], 'attempt': attempt,
        'time_utc': datetime.datetime.now(datetime.timezone.utc).strftime(
            '%Y-%m-%dT%H:%M:%SZ'),
        'source': source, 'engine': SCHEMA_ENGINE + ' ' + ctx.backend.name,
        'code_commit': commit,
        'planner': {'name': 'grasp_runner', 'version': '1',
                    'params': {'batch_type': kind,
                               'error_mm': spec.get('error_mm')}},
        'setup': {'arm_base_height_m': ctx.limits.arm_base_height_m,
                  'gripper_torque_fraction': ctx.limits.gripper_torque,
                  'camera_id': camera_id, 'seed': None},
        'object': {'type': obj['type'], 'orientation': obj['orientation'],
                   'size_m': obj['size_m'], 'mass_kg': obj['mass_kg'],
                   'friction': None, 'true_xyz_m': true_xyz,
                   'true_yaw_rad': None},
        'estimate': {'xyz_m': None if kind == 'reach_map' else est,
                     'yaw_rad': None,
                     'error_model': ('per_trial' if 'error_mm' in spec
                                     else 'none'),
                     'error_sigma_m': (spec['error_mm'] / 1000.0
                                       if 'error_mm' in spec else None),
                     'frames_averaged': None},
        'command': {'grasp_xyz_m': grasp_xyz, 'pitch_deg': None,
                    'roll_deg': None,
                    'gripper_open': ctx.limits.gripper_open},
        'result': {'attempted': outcome['attempted'],
                   'success': outcome['success'],
                   'failure': outcome['failure'],
                   'max_rise_m': outcome.get('rise'),
                   'hold_s': outcome.get('hold_s'),
                   'duration_s': outcome.get('duration_s'),
                   'gripper_final': outcome.get('gripper_final'),
                   'max_load': ctx.max_load, 'max_temp_c': ctx.max_temp},
        'files': files,
        'notes': outcome.get('notes')}
    return record


def _code_commit():
    try:
        out = subprocess.run(
            ['git', 'rev-parse', '--short', 'HEAD'], capture_output=True,
            text=True, timeout=5, cwd=os.path.dirname(__file__))
        return out.stdout.strip() or 'unknown'
    except Exception:
        return 'unknown'


def _refused(failure, why):
    return {'attempted': False, 'success': False, 'failure': failure,
            'notes': why}


def _above(xyz, lift):
    return [xyz[0], xyz[1], xyz[2] + lift]


def _release(ctx, xyz, clearance):
    """Lower to xyz, open the gripper, come back up (self reset)."""
    move_to_xyz(ctx, xyz)
    move_gripper(ctx, ctx.limits.gripper_open)
    move_to_xyz(ctx, _above(xyz, clearance))


def _held(ctx):
    return al.grasp_held(ctx.backend.read()[-1], ctx.limits.gripper_closed,
                         ctx.limits.grasp_min_gap)


def _measure(ctx, kind, spec, params, dry):
    """Run one attempt; return the outcome dict (may raise Stop)."""
    clearance, lift_m, settle = (params['clearance_m'], params['lift_m'],
                                 params['close_settle_s'])
    target = spec.get('est_xyz', spec['xyz'])
    if kind == 'reach_map':
        ctx.phase = 'reach'
        move_to_xyz(ctx, _above(target, clearance))
        move_to_xyz(ctx, target)
        err = max(abs(a - b) for a, b in zip(
            ctx.backend.read()[:-1], ctx.commanded[:-1]))
        move_to_xyz(ctx, _above(target, clearance))
        return {'attempted': not dry, 'success': False,
                'failure': 'dry_run' if dry else 'other',
                'grasp_xyz': target,
                'notes': 'reach map point, no lift tried; reached with '
                         'largest joint error %.2f' % err}
    if kind == 'repeatability':
        ctx.phase = 'approach'
        side = [target[0], target[1] + 0.05, target[2] + clearance]
        move_to_xyz(ctx, side)
        ctx.phase = 'reach'
        move_to_xyz(ctx, target)
        arrival = ctx.backend.read()
        params['arrivals'].append(arrival)
        first = params['arrivals'][0]
        spread = max(abs(a - b) for a, b in zip(arrival[:-1], first[:-1]))
        move_to_xyz(ctx, _above(target, clearance))
        return {'attempted': not dry, 'success': False,
                'failure': 'dry_run' if dry else 'other',
                'grasp_xyz': target,
                'notes': 'repeatability, no lift tried; arrival differs '
                         'from the first arrival by %.2f in the largest '
                         'joint' % spread}
    ctx.phase = 'approach'
    move_to_xyz(ctx, _above(target, clearance), ctx.limits.gripper_open)
    ctx.phase = 'descend'
    move_to_xyz(ctx, target)
    ctx.phase = 'close'
    move_gripper(ctx, ctx.limits.gripper_closed)
    ctx.clock.sleep(settle)
    ctx.sample(force=True)
    gripper_final = ctx.backend.read()[-1]
    base = {'attempted': not dry, 'grasp_xyz': target,
            'gripper_final': None if dry else gripper_final}
    if kind == 'object_fit':
        move_gripper(ctx, ctx.limits.gripper_open)
        move_to_xyz(ctx, _above(target, clearance))
        base.update({'success': False,
                     'failure': 'dry_run' if dry else 'other',
                     'notes': 'object fit, no lift tried; gripper stopped '
                              'at %.1f (closed %.1f)' % (
                                  gripper_final, ctx.limits.gripper_closed)})
        return base
    if not dry and not _held(ctx):
        move_gripper(ctx, ctx.limits.gripper_open)
        move_to_xyz(ctx, _above(target, clearance))
        base.update({'success': False, 'failure': 'missed',
                     'notes': 'gripper closed fully, nothing held'})
        return base
    ctx.phase = 'lift'
    move_to_xyz(ctx, _above(target, lift_m))
    ctx.phase = 'hold'
    hold_goal = params['hold_s']
    held_for, t0 = 0.0, ctx.clock.now()
    while ctx.clock.now() - t0 < hold_goal:
        ctx.check_safe()
        if not dry and not _held(ctx):
            break
        ctx.clock.sleep(ctx.limits.period)
        held_for = ctx.clock.now() - t0
    ctx.sample(force=True)
    held = dry or _held(ctx)
    if not dry and not held:
        base.update({'success': False, 'failure': 'slipped',
                     'rise': lift_m, 'hold_s': round(held_for, 2),
                     'notes': 'grip lost during the hold; the rise is the '
                              'commanded lift, not a measured object height'})
    else:
        base.update({
            'success': (not dry) and held_for >= gl.HOLD_GOAL_S
            and lift_m >= gl.LIFT_GOAL_M,
            'failure': None, 'rise': None if dry else lift_m,
            'hold_s': None if dry else round(held_for, 2),
            'notes': 'rise is the commanded lift while the grip read as '
                     'held, not a measured object height'})
        if dry:
            base['failure'] = 'dry_run'
        elif not base['success']:
            base['failure'] = 'other'
    ctx.phase = 'return'
    if kind == 'pick_reset':
        _release(ctx, spec['place_xyz'], clearance)
    else:
        _release(ctx, target, clearance)
    return base


def run_attempt(ctx, meta, spec, attempt, run_id, params, source, commit):
    """Run one attempt and return (record, stop). stop is a Stop or None.

    A refused move (outside the workspace, unreachable, over a limit) is
    logged as a failed attempt; a safety stop is logged and returned so the
    batch can stop. Photos are taken before and after.
    """
    kind = meta['type']
    dry = source == 'dry_run'
    start = ctx.clock.now()
    ctx.samples = []
    ctx.max_load = ctx.max_temp = None
    ctx._last_sample = None
    files = {'photo_before': None, 'photo_after': None, 'samples': None}
    stop = None
    try:
        files['photo_before'] = take_photo(
            ctx, 'trial%s_a%d_before' % (spec['trial_id'], attempt))
        outcome = _measure(ctx, kind, spec, params, dry)
        files['photo_after'] = take_photo(
            ctx, 'trial%s_a%d_after' % (spec['trial_id'], attempt))
    except Stop as exc:
        stop = exc
        outcome = _refused(exc.failure, 'stopped: ' + exc.reason)
        outcome['attempted'] = True
        outcome['grasp_xyz'] = spec.get('est_xyz', spec['xyz'])
    except RunnerError as exc:
        text = str(exc)
        failure = ('unreachable' if 'not reachable' in text
                   or 'outside workspace' in text else 'plan_rejected')
        outcome = _refused(failure, text)
    outcome.setdefault('grasp_xyz', None)
    if not dry:
        outcome['duration_s'] = round(ctx.clock.now() - start, 2)
    if ctx.samples:
        path = os.path.join(ctx.out_dir, 'samples_%s_a%d.csv'
                            % (spec['trial_id'], attempt))
        write_samples(path, ctx.samples)
        files['samples'] = path
    record = _record(ctx, meta, spec, attempt, run_id, outcome, files,
                     source, commit, params.get('camera_id'))
    return record, stop


SAMPLE_COLUMNS = (['t_s', 'phase'] + ['cmd_' + n for n in al.JOINT_NAMES]
                  + ['meas_' + n for n in al.JOINT_NAMES]
                  + ['load', 'temp_c', 'voltage_v'])


def write_samples(path, rows):
    """Write the per-sample CSV named in ``files.samples``."""
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w', newline='', encoding='utf-8') as f:
        writer = csv.writer(f)
        writer.writerow(SAMPLE_COLUMNS)
        for r in rows:
            writer.writerow(
                [r['t_s'], r['phase']]
                + ['%.3f' % v for v in r['cmd']]
                + ['%.3f' % v for v in r['meas']]
                + ['' if r[k] is None else r[k]
                   for k in ('load', 'temp_c', 'voltage_v')])


def default_run_id(kind, now=None):
    """Return a run id like 2026-12-26-1015-pick_reset."""
    now = now or datetime.datetime.now()
    return '%s-%s' % (now.strftime('%Y-%m-%d-%H%M'), kind)


def run_batch(ctx, plan, source, params, out_file=None, now=None):
    """Run a whole batch plan; return the summary dict.

    Stops at MAX_TRIALS, at the first safety stop (after a safe stop of the
    arm) and never lets the plan loosen a limit. Every line written passes
    ``grasp_log.dumps``.
    """
    specs, meta, errors = parse_plan(plan)
    if errors:
        raise RunnerError('plan refused: ' + '; '.join(errors))
    run_id = meta['run_id'] or default_run_id(meta['type'], now)
    out_file = out_file or os.path.join(ctx.out_dir, 'trials.jsonl')
    os.makedirs(os.path.dirname(out_file), exist_ok=True)
    params = dict(params)
    params['hold_s'] = meta['hold_s']
    params['arrivals'] = []
    commit = _code_commit()
    records, aborted, safe_msg = [], None, None
    with open(out_file, 'a', encoding='utf-8') as f:
        for spec in specs:
            for attempt in range(1, meta['max_attempts'] + 1):
                rec, stop = run_attempt(ctx, meta, spec, attempt, run_id,
                                        params, source, commit)
                f.write(gl.dumps(rec) + '\n')
                f.flush()
                records.append(rec)
                if stop is not None:
                    aborted = stop.reason
                    safe_msg = safe_stop(ctx)
                    break
                res = rec['result']
                if res['success'] or res['failure'] not in RETRY_FAILURES:
                    break
            if aborted:
                break
    return summarize(records, meta['type'], source, aborted, safe_msg,
                     out_file, run_id, len(specs))


def summarize(records, kind, source, aborted, safe_msg, out_file, run_id,
              planned):
    """Return the batch summary: first-try and with-retries kept apart."""
    out = {'run_id': run_id, 'batch_type': kind, 'mode': source,
           'trials_planned': planned,
           'attempts_logged': len(records), 'file': out_file,
           'aborted': aborted, 'safe_stop': safe_msg}
    trials = {r['trial_id'] for r in records}
    out['trials_run'] = len(trials)
    if source == 'dry_run':
        out['dry_run_ok'] = len([
            r for r in records if r['result']['failure'] == 'dry_run'])
        out['refused'] = len([
            r for r in records
            if r['result']['failure'] in ('unreachable', 'plan_rejected')])
        out['success'] = None
        return out
    if kind in PICK_TYPES:
        s = gl.summary(records)
        out.update({'first_try_success': s['first_try'],
                    'with_retries_success': s['with_retries'],
                    'trials_counted': s['trials']})
    else:
        out['measurements_completed'] = len([
            r for r in records if r['result']['attempted']
            and r['result']['failure'] == 'other'])
        out['success'] = None
    return out
