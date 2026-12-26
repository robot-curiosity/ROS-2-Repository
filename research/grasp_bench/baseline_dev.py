"""Baseline policy: dev's pick sequence, run by dev's own arm code.

Uses (from research/dev_snapshot, a pinned copy of dev): ``plan_pick_poses``
for the waypoints, ``plan_sequence`` for the pick sequence and
``arm_safety.run_moves`` for hover routing, the speed profile, timeouts and
the touch rule at the grasp pose. This follows ``arm_node._run`` from dev
commit 22d5af4 (#119): jaws open on the way down, the item between the jaws
(``jaw_offset`` 5 cm, the fixed jaw lands on the arm's side of the item),
contact at the grasp pose means close there, then ``lift`` and ``carry``
instead of folding to stow. Parameters come from the snapshot of
``config/robot.yaml`` (``arm`` group), as the node would read them.

Joint sign +1 and offset 0 (the model and the IK use the same convention,
checked against forward kinematics). The gripper value 0-100 is mapped
linearly onto the jaw joint range, see ``scene.gripper_deg`` (an assumption:
the real calibration is Bryan's).

Version 1 of this file (to Dec 24) used the old sequence: no touch pose, no
jaw offset, open value 50, ending in stow. Rows made with it are not the
current dev grab.
"""
from pathlib import Path

import yaml

from dev_snapshot import arm_logic as al
from dev_snapshot import arm_safety as asf

CONFIG = Path(__file__).resolve().parents[1] / 'dev_snapshot/robot.yaml'

# Values of the Dec 24 snapshot, kept for ``positive_control``, ``ik`` and
# ``shelf_tolerance``, which are not the dev baseline (the control must not
# change when dev's grab does). The baseline itself reads robot.yaml.
JOINT_MIN = [-110.0, -100.0, -96.83, -95.0, -157.21, -10.0]
JOINT_MAX = [110.0, 100.0, 96.83, 95.0, 162.79, 100.0]
GRIPPER_OPEN = 50.0
GRIPPER_CLOSED = 0.0
GRASP_MIN_GAP = 5.0


def load_arm_params(path=CONFIG):
    """The ``arm`` parameters of the pinned robot.yaml."""
    cfg = yaml.safe_load(Path(path).read_text())
    return dict(cfg['arm']['ros__parameters'])


def pick_config(params, jaw_offset=None, wrist_roll=None):
    """``PickConfig`` as ``arm_node._pick_poses`` builds it (ik_* values)."""
    cfg = al.PickConfig(
        mount_x=float(params['ik_mount_x']),
        mount_y=float(params['ik_mount_y']),
        mount_height=float(params['ik_mount_height']),
        grasp_height=float(params['ik_grasp_height']),
        clearance=float(params['ik_clearance']),
        zone_min_x=float(params['ik_zone_min_x']),
        zone_max_x=float(params['ik_zone_max_x']),
        zone_max_abs_y=float(params['ik_zone_max_abs_y']),
        approach_deg=tuple(params['ik_approach_deg']),
        use_degrees=bool(params['use_degrees']),
        joint_sign=tuple(params['ik_joint_sign']),
        joint_offset=tuple(params['ik_joint_offset']),
        gripper_open=float(params['gripper_open']))
    if jaw_offset is not None:
        cfg = al.PickConfig(**{**cfg.__dict__, 'jaw_offset': jaw_offset})
    return cfg


def motion_config():
    """Legacy MotionConfig (library defaults) for ``positive_control``."""
    limits, error = asf.limits_from_params(JOINT_MIN, JOINT_MAX)
    if error:
        raise ValueError(error)
    poses = al.DEFAULT_POSES
    return asf.MotionConfig(
        limits=limits,
        stow=list(poses['stow']), hover=list(poses['hover']))


def motion_config_from(params):
    """MotionConfig with robot.yaml values (speed 30 deg/s, accel 60...)."""
    poses = al.DEFAULT_POSES
    limits, error = asf.limits_from_params(
        params['joint_min'], params['joint_max'])
    if error:
        raise ValueError(error)
    return asf.MotionConfig(
        limits=limits,
        stow=list(poses['stow']), hover=list(poses['hover']),
        max_speed=float(params['max_speed']),
        max_accel=float(params['max_accel']),
        period=float(params['step_period_s']),
        move_timeout_s=float(params['move_timeout_s']),
        reach_tolerance=float(params['reach_tolerance']),
        stow_tolerance=float(params['stow_tolerance']))


class DevBaseline:
    """Dev's waypoints from plan_pick_poses, executed by arm_safety."""

    name = 'dev_baseline'

    def __init__(self, params=None):
        """``params`` override the yaml ``arm`` values (variants only)."""
        self.params = load_arm_params()
        if params:
            self.params.update(params)
        self.cfg = motion_config_from(self.params)
        self.pick_cfg = pick_config(self.params)

    def run(self, sim):
        """Run one pick on `sim`. Returns a dict of policy-side facts."""
        ep = sim.ep
        grip_open = float(self.params['gripper_open'])
        grip_closed = float(self.params['gripper_closed'])
        poses, reason = al.plan_pick_poses(ep.est_x, ep.est_y, self.pick_cfg)
        if poses is None:
            return {'attempted': 0, 'reason': reason}
        merged = dict(al.DEFAULT_POSES)
        merged.update(poses)
        targets = al.plan_sequence('pick', merged, grip_open, grip_closed)
        ok, message = asf.run_moves(
            sim, targets, self.cfg, False, lambda text: None,
            clock=sim.clock, sleep=sim.sleep, touch_pose=merged['grasp'])
        held = al.grasp_held(sim.read()[-1], grip_closed,
                             float(self.params['grasp_min_gap']))
        return {'attempted': 1, 'reason': 'ok' if ok else message,
                'dev_says_held': int(held),
                'grasp_q': [float(v) for v in poses['grasp'][:5]],
                'grip_open': float(poses['grasp'][5])}
