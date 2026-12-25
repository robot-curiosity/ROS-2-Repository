"""Baseline policy: dev's pick sequence, run by dev's own arm code.

Uses (from research/dev_snapshot, a pinned copy of dev): ``plan_pick_poses``
for the waypoints, ``plan_sequence`` for the pick sequence and
``arm_safety.run_moves`` for hover routing, the speed profile and timeouts.
robot.yaml values are used as they are. Joint sign +1 and offset 0 (the model
and the IK use the same convention, checked against forward kinematics). The
gripper value 0-100 is mapped linearly onto the jaw joint range, see
``scene.gripper_deg`` (an assumption: the real calibration is Bryan's).
"""
from dev_snapshot import arm_logic as al
from dev_snapshot import arm_safety as asf

JOINT_MIN = [-110.0, -100.0, -96.83, -95.0, -157.21, -10.0]   # robot.yaml
JOINT_MAX = [110.0, 100.0, 96.83, 95.0, 162.79, 100.0]        # robot.yaml
GRIPPER_OPEN = 50.0
GRIPPER_CLOSED = 0.0
GRASP_MIN_GAP = 5.0


def motion_config():
    """MotionConfig with robot.yaml values (speed 30 deg/s, accel 60...)."""
    poses = al.DEFAULT_POSES
    limits, error = asf.limits_from_params(JOINT_MIN, JOINT_MAX)
    if error:
        raise ValueError(error)
    return asf.MotionConfig(
        limits=limits,
        stow=list(poses['stow']), hover=list(poses['hover']))


class DevBaseline:
    """Dev's waypoints from plan_pick_poses, executed by arm_safety."""

    name = 'dev_baseline'

    def run(self, sim):
        """Run one pick on `sim`. Returns a dict of policy-side facts."""
        ep = sim.ep
        poses, reason = al.plan_pick_poses(ep.est_x, ep.est_y)
        if poses is None:
            return {'attempted': 0, 'reason': reason}
        merged = dict(al.DEFAULT_POSES)
        merged.update(poses)
        targets = al.plan_sequence('pick', merged, GRIPPER_OPEN,
                                   GRIPPER_CLOSED)
        ok, message = asf.run_moves(
            sim, targets,
            motion_config(), False, lambda text: None,
            clock=sim.clock, sleep=sim.sleep)
        held = al.grasp_held(sim.read()[-1], GRIPPER_CLOSED, GRASP_MIN_GAP)
        return {'attempted': 1, 'reason': 'ok' if ok else message,
                'dev_says_held': int(held),
                'grasp_q': [float(v) for v in poses['grasp'][:5]],
                'grip_open': float(poses['grasp'][5])}
