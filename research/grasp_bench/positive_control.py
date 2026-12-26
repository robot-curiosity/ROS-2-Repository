"""Positive control: object placed in the open gripper by the benchmark.

NOT a method. It answers "can this benchmark ever score a success, and how
much do mass, friction, torque limit and servo lag cost once the object is
already between the fingers?" The bench puts the arm in dev's vertical
grasp pose for a point at x = 0.40 m, opens the jaws to 50, puts the object
at the middle of its pinch window (gripper_check.pinch_window) with its long
side across the jaws, then runs dev's own close / lift / stow moves
(``arm_safety.run_moves``) with the gripper command kept at closed. Position error does not apply (the object is
placed exactly); yaw is aligned by hand. Objects with no pinch window are
reported as "cannot be taken from above" and are not run.
"""
import functools
from dataclasses import replace
import math


from dev_snapshot import arm_logic as al
from dev_snapshot import arm_safety as asf
from grasp_bench import gripper_check as gc
from grasp_bench import scene
from grasp_bench.baseline_dev import (
    GRIPPER_CLOSED, GRIPPER_OPEN, GRASP_MIN_GAP, motion_config)

GRASP_X = 0.40
GRASP_HEIGHT_M = 0.03     # site height at the grasp, set by hand on TUNE seeds


@functools.lru_cache(maxsize=None)
def window_center(name, height=GRASP_HEIGHT_M):
    """Middle of the pinch window at the dev open angle, or None."""
    w = gc.pinch_window(name, gc.DEV_OPEN_DEG, height)
    return None if w is None else 0.5 * (w[0] + w[1])


class _KeepSqueezing:
    """Backend wrapper: the gripper command stays at `closed` while moving.

    dev's move code starts every waypoint from the MEASURED gripper value,
    which relaxes the squeeze for a moment (see README, finding 4). The
    control removes that so the physics of holding can be seen alone.
    """

    def __init__(self, sim):
        self.sim = sim
        self.clock = sim.clock
        self.sleep = sim.sleep

    def read(self):
        return self.sim.read()

    def write(self, pose):
        pose = list(pose)
        pose[-1] = GRIPPER_CLOSED
        self.sim.write(pose)


class PlacedInGripper:
    """Teleport the object into the open gripper, then close and lift."""

    name = 'control_placed'

    def __init__(self, height=GRASP_HEIGHT_M, shift=0.0, open_units=GRIPPER_OPEN):
        self.height = height
        self.shift = shift
        self.open_units = open_units

    def run(self, sim):
        name = sim.ep.spec.name
        centre = window_center(name, self.height)
        if centre is None:
            return {'attempted': 0, 'reason': 'no pinch window from above'}
        cfg = replace(al.PickConfig(), grasp_height=self.height,
                      jaw_offset=0.0, clearance=0.06)   # the Dec 24 dev values
        poses, _ = al.plan_pick_poses(GRASP_X, 0.0, cfg)
        merged = dict(al.DEFAULT_POSES)
        merged.update(poses)
        grasp = list(poses['grasp'])
        grasp[-1] = self.open_units
        sim.set_arm(grasp)
        spec = sim.ep.spec
        yaw = math.pi / 2 if spec.kind == 'box' else 0.0
        quat = scene.object_quat(spec.lying, yaw)
        sim.set_object([GRASP_X + centre + self.shift, 0.0, spec.rest_z + 0.0005], quat)
        sim.sleep(0.3)
        targets = [list(grasp[:5]) + [GRIPPER_CLOSED],
                   list(merged['lift'][:5]) + [GRIPPER_CLOSED],
                   list(merged['stow'][:5]) + [GRIPPER_CLOSED]]
        backend = _KeepSqueezing(sim)
        ok, message = asf.run_moves(backend, targets, motion_config(), False,
                                    lambda text: None, clock=sim.clock,
                                    sleep=sim.sleep)
        held = al.grasp_held(sim.read()[-1], GRIPPER_CLOSED, GRASP_MIN_GAP)
        return {'attempted': 1, 'reason': 'ok' if ok else message,
                'dev_says_held': int(held)}
