"""Logic for the standalone arm and camera rig (pure Python, no ROS).

The rig is the arm and camera on the bench before they are mounted on the
base. Its camera pose is the ``rig:`` group in config/robot.yaml, measured
relative to the ARM BASE (not base_link). ``rig.launch.py`` starts the
detector and the arm with overrides from that group so the detector's
``base_x``/``base_y`` are arm-base coordinates; ``rig_pick`` (rig_pick.py)
plans and runs one pick per detection using the functions here.
"""
import math

from trash_vision import arm_logic as al
from trash_vision import config_logic as cl
from trash_vision import frame_transform as ft
from trash_vision import trial_log as tl

# Defaults for the rig: group. 0.0 camera height/pitch = not measured yet.
# Zone defaults: pick zone 0.36-0.56 m ahead of base_link minus the arm base
# 0.267 m ahead of base_link (docs/ROBOT_GEOMETRY.md, from CAD, not
# measured). TODO: Bryan to confirm.
RIG_DEFAULTS = {
    'camera_x_m': 0.0,
    'camera_y_m': 0.0,
    'camera_height_m': 0.0,
    'camera_pitch_deg': 0.0,
    'camera_pose_measured': False,
    'arm_base_height_m': 0.0,
    'zone_min_x_m': 0.093,
    'zone_max_x_m': 0.293,
    'zone_max_abs_y_m': 0.30,
    'target_max_age_s': 1.5,
    'trial_log_dir': '~/curiosity_trials',
}

# Parameters that must be measured before the rig can project anything.
RIG_REQUIRED = ['camera_height_m', 'camera_pitch_deg']

# The arm-base and camera-projection mismatch above which rig_pick warns
# that the detector was not started with rig.launch.py (metres).
MISMATCH_WARN_M = 0.01


def rig_params(config):
    """rig: parameters from a loaded robot.yaml, filled with defaults."""
    out = dict(RIG_DEFAULTS)
    out.update(cl.node_params(config or {}, 'rig'))
    return out


def rig_problems(rig):
    """Reasons the rig pose cannot be used yet (empty list = ready)."""
    out = ['unset: rig.%s (TODO: Bryan to measure)' % n
           for n in RIG_REQUIRED if cl.is_unset(rig.get(n))]
    if not rig.get('camera_pose_measured'):
        out.append('rig.camera_pose_measured is false: measure camera_x_m, '
                   'camera_y_m, camera_height_m, camera_pitch_deg from the '
                   'arm base, then set it true')
    if not rig['zone_min_x_m'] < rig['zone_max_x_m']:
        out.append('rig.zone_min_x_m must be below rig.zone_max_x_m')
    if rig['zone_max_abs_y_m'] <= 0.0:
        out.append('rig.zone_max_abs_y_m must be above 0')
    return out


def rig_camera(rig, detector_params=None):
    """RigCamera from the rig: group (FOV from the detector section)."""
    det = detector_params or {}
    return ft.RigCamera(
        x=float(rig['camera_x_m']), y=float(rig['camera_y_m']),
        height=float(rig['camera_height_m']),
        pitch_deg=float(rig['camera_pitch_deg']),
        yaw_deg=0.0,
        hfov_deg=float(det.get('camera_hfov_deg', 66.0)),
        vfov_deg=float(det.get('camera_vfov_deg', 41.0)))


def detector_overrides(rig):
    """Detector parameters that make its base_x/base_y arm-base metres."""
    return {
        'camera_x_m': float(rig['camera_x_m']),
        'camera_y_m': float(rig['camera_y_m']),
        'camera_height_m': float(rig['camera_height_m']),
        'camera_pitch_deg': float(rig['camera_pitch_deg']),
    }


def arm_overrides(rig):
    """Arm parameters for the rig: IK on, mount at the frame origin."""
    return {
        'ik_enabled': True,
        'ik_mount_x': 0.0,
        'ik_mount_y': 0.0,
        'ik_mount_height': float(rig['arm_base_height_m']),
        'ik_zone_min_x': float(rig['zone_min_x_m']),
        'ik_zone_max_x': float(rig['zone_max_x_m']),
        'ik_zone_max_abs_y': float(rig['zone_max_abs_y_m']),
        'target_max_age_s': float(rig['target_max_age_s']),
    }


def pick_config(arm_params, rig):
    """PickConfig for the rig from the arm section plus the rig overrides."""
    arm = dict(arm_params or {})
    arm.update(arm_overrides(rig))
    base = al.PickConfig()

    def get(name, default):
        return arm.get(name, default)

    return al.PickConfig(
        mount_x=float(arm['ik_mount_x']),
        mount_y=float(arm['ik_mount_y']),
        mount_height=float(arm['ik_mount_height']),
        grasp_height=float(get('ik_grasp_height', base.grasp_height)),
        clearance=float(get('ik_clearance', base.clearance)),
        zone_min_x=float(arm['ik_zone_min_x']),
        zone_max_x=float(arm['ik_zone_max_x']),
        zone_max_abs_y=float(arm['ik_zone_max_abs_y']),
        approach_deg=tuple(get('ik_approach_deg', base.approach_deg)),
        use_degrees=bool(get('use_degrees', base.use_degrees)),
        joint_sign=tuple(get('ik_joint_sign', base.joint_sign)),
        joint_offset=tuple(get('ik_joint_offset', base.joint_offset)),
        gripper_open=float(get('gripper_open', base.gripper_open)))


def target_floor_uv(target):
    """Normalized (u, v) floor point of a /vision/target dict, or None."""
    if not isinstance(target, dict) or not target.get('detected'):
        return None
    fp = target.get('floor_point_normalized') or {}
    try:
        u, v = float(fp['x']), float(fp['y'])
    except (KeyError, TypeError, ValueError):
        return None
    if not (math.isfinite(u) and math.isfinite(v)):
        return None
    return u, v


def plan_pick(target, cam, cfg):
    """Plan one rig pick for a detection.

    Returns a dict: ok, reason, arm_xy (arm base metres or None),
    detector_xy (the detector's own base_x/base_y or None), mismatch_m,
    poses (IK waypoints or None).
    """
    plan = {'ok': False, 'reason': None, 'arm_xy': None,
            'detector_xy': None, 'mismatch_m': None, 'poses': None}
    uv = target_floor_uv(target)
    if uv is None:
        plan['reason'] = 'no_detection'
        return plan
    xy = ft.image_to_arm_base(uv[0], uv[1], cam)
    if xy is None:
        plan['reason'] = 'not_on_floor'
        return plan
    plan['arm_xy'] = xy
    bx, by = target.get('base_x'), target.get('base_y')
    if isinstance(bx, (int, float)) and isinstance(by, (int, float)):
        plan['detector_xy'] = (float(bx), float(by))
        plan['mismatch_m'] = math.hypot(xy[0] - bx, xy[1] - by)
        if plan['mismatch_m'] > MISMATCH_WARN_M:
            # The arm node picks at the detector's base_x/base_y, so a
            # detector running with the robot camera pose would send the
            # arm somewhere else.
            plan['reason'] = 'detector_frame_mismatch'
            return plan
    poses, why = al.plan_pick_poses(xy[0], xy[1], cfg)
    if poses is None:
        plan['reason'] = 'plan: ' + why
        return plan
    plan['poses'] = poses
    plan['ok'] = True
    plan['reason'] = 'ok'
    return plan


def _fmt_pose(pose):
    return '[' + ', '.join('%7.2f' % v for v in pose) + ']'


def format_plan(plan, target=None):
    """Human-readable planned pick for the terminal."""
    lines = []
    if isinstance(target, dict) and target.get('detected'):
        lines.append('detected: %s  confidence %s' % (
            tl.litter_type(target), target.get('confidence')))
    xy = plan.get('arm_xy')
    if xy is not None:
        lines.append('target in arm base frame: x %.3f m  y %+.3f m  '
                     '(range %.3f m)' % (xy[0], xy[1], math.hypot(*xy)))
    mismatch = plan.get('mismatch_m')
    if mismatch is not None and mismatch > MISMATCH_WARN_M:
        dx, dy = plan['detector_xy']
        lines.append('WARNING: detector base_x/base_y (%.3f, %+.3f) differ '
                     'by %.3f m: start the detector with rig.launch.py'
                     % (dx, dy, mismatch))
    if plan.get('poses'):
        lines.append('joint targets (%s):' % ', '.join(al.JOINT_NAMES))
        for name in ('pre_grasp', 'grasp', 'lift'):
            lines.append('  %-9s %s' % (name, _fmt_pose(plan['poses'][name])))
    else:
        lines.append('no pick planned: %s' % plan.get('reason'))
    return '\n'.join(lines)


def new_record(run_id, now, target, plan):
    """Trial-log record (same fields as trial_log.TrialRecorder + rig ones)."""
    conf = target.get('confidence') if isinstance(target, dict) else None
    xy = plan.get('arm_xy')
    return {
        'run': run_id, 'mode': 'rig', 't_start': round(now, 3),
        't_end': None,
        'detected': target_floor_uv(target) is not None,
        # No driving on the rig: "approached" = target inside the pick zone
        # and reachable by IK.
        'approached': bool(plan.get('ok')),
        'picked': False, 'success': False,
        'litter_type': tl.litter_type(target), 'confidence': conf,
        'arm_x': None if xy is None else round(xy[0], 4),
        'arm_y': None if xy is None else round(xy[1], 4),
        'failure_reason': None}


def run_attempt(target, plan, call, confirm, clock, run_id='rig',
                dry_run=False, log=print):
    """Run one rig attempt and return its trial-log record.

    call(sequence) -> (ok, message) calls the arm service arm/<sequence>.
    confirm() -> True to execute the pick, False to skip it.
    dry_run: plan and log only, never call the arm.
    """
    rec = new_record(run_id, clock(), target, plan)

    def finish(success, reason):
        rec['t_end'] = round(clock(), 3)
        rec['success'] = bool(success)
        rec['failure_reason'] = None if success else reason
        return rec

    if not plan.get('ok'):
        return finish(False, plan.get('reason') or 'unknown')
    if dry_run:
        log('dry run: nothing sent to the arm')
        return finish(False, 'dry_run')
    if not confirm():
        return finish(False, 'skipped')
    ok, msg = call('pick')
    log('arm/pick: %s' % msg)
    if not ok:
        _, smsg = call('stow')
        log('arm/stow: %s' % smsg)
        return finish(False, 'pick_failed: %s' % msg)
    rec['picked'] = True
    ok, msg = call('deposit')
    log('arm/deposit: %s' % msg)
    _, smsg = call('stow')
    log('arm/stow: %s' % smsg)
    if not ok:
        return finish(False, 'deposit_failed: %s' % msg)
    return finish(True, None)
