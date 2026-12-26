"""Dev's pick with the wrist turned to the item's direction (M8 part 2, SIM ONLY).

Same sequence and motion code as ``baseline_dev.DevBaseline`` (dev commit in
``dev_snapshot/DEV_COMMIT``). The only change is wrist_roll (joint 5, index 4)
in ``pre_grasp``, ``grasp`` and ``lift``. Nothing in dev is changed.

The jaws close along ``pan + roll`` (degrees from +x toward +y), checked with
``ik.frame`` and the same rule ``scripted.Scripted._roll`` uses. The wanted
closing direction is across the item's long axis. Round items (upright can,
cup, ball) keep roll 0, which is dev's pose.

Sources of the long axis (``mode``):

* ``oracle``      the true yaw (upper bound, the detector does not give it).
* ``s10``, ``s20`` true yaw plus a seeded Gaussian error of 10 / 20 degrees
                  (``scripted.est_yaw``, the same draw the R4 families use).
* ``box``         only what a bounding box gives: the item's footprint in
                  base_link x and y (axis-aligned box of the true shape, each
                  side times 1 + N(0, 0.08), an assumption, seeded). If one
                  side is at least ``BOX_RATIO`` times the other, the long
                  axis is taken along that side's axis; otherwise no turn. A
                  box cannot tell +30 from -30 degrees, so it snaps.

``offset`` says where dev's 5 cm ``jaw_offset`` is applied:

* ``radial``  as dev does it: toward the arm, whatever the roll.
* ``closing`` along the closing direction (the fixed jaw sits on the near
              side of the item in the gripper's own frame, which turns with
              the roll). At roll 0 both are the same.
"""
import math

import numpy as np

from dev_snapshot import arm_kinematics as ak
from dev_snapshot import arm_logic as al
from dev_snapshot import arm_safety as asf
from grasp_bench import scripted
from grasp_bench.baseline_dev import DevBaseline

BOX_RATIO = 1.3        # side ratio that counts as elongated (not tuned)
BOX_NOISE = 0.08       # relative error of each box side (assumption)
# Measured on the model: at roll 0 the closing axis points 2.8 degrees clockwise
# of the pan bearing (c = (1.0, -0.05) at pan 0), see test_dev_wrist.
CLOSING_BIAS_DEG = -2.8
MODES = ('oracle', 's10', 's20', 'box')
OFFSETS = ('radial', 'closing')


def footprint(spec, yaw):
    """Axis-aligned horizontal extents (x, y) in m of the item at ``yaw``."""
    if spec.kind == 'sphere':
        return 2 * spec.size[0], 2 * spec.size[0]
    if spec.kind == 'cylinder':
        if not spec.lying:
            return 2 * spec.size[0], 2 * spec.size[0]
        half_long, half_short = spec.size[1], spec.size[0]
        phi = yaw + math.pi / 2          # long axis of a lying cylinder
        return (2 * (half_long * abs(math.cos(phi))
                     + half_short * abs(math.sin(phi))),
                2 * (half_long * abs(math.sin(phi))
                     + half_short * abs(math.cos(phi))))
    a, b = spec.size[0], spec.size[1]
    return (2 * (a * abs(math.cos(yaw)) + b * abs(math.sin(yaw))),
            2 * (a * abs(math.sin(yaw)) + b * abs(math.cos(yaw))))


def axis_from_box(ex, ey, ratio=BOX_RATIO):
    """Long-axis direction (rad) from the box sides, or None (no turn)."""
    if ex >= ratio * ey:
        return 0.0
    if ey >= ratio * ex:
        return math.pi / 2
    return None


def wrap_roll(want_deg, bearing_deg):
    """Roll in [-90, 90) so that bearing + roll = want (mod 180)."""
    return (want_deg - bearing_deg + 90.0) % 180.0 - 90.0


def long_axis_estimate(mode, ep):
    """Direction of the item's long axis (rad) that the policy is given."""
    if mode == 'box':
        ex, ey = footprint(ep.spec, ep.yaw)
        rng = np.random.default_rng([ep.seed, 78, ep.err_cm])
        nx, ny = rng.normal(0.0, BOX_NOISE, 2)
        return axis_from_box(ex * (1 + nx), ey * (1 + ny))
    sigma = {'oracle': 0.0, 's10': 10.0, 's20': 20.0}[mode]
    return scripted.long_axis_angle(ep.spec, scripted.est_yaw(ep, sigma))


def plan_rolled_poses(x, y, axis, cfg, offset='closing', jaw_offset=None):
    """``plan_pick_poses`` with the wrist turned across ``axis`` (rad).

    Returns (poses, reason, roll_deg). ``axis`` None = dev's own poses.

    The jaws close along heading ``bearing + roll + CLOSING_BIAS_DEG``, where
    bearing is the direction from the pan axis to the (shifted) aim point.
    The fixed jaw (the gripper frame) sits ``jaw_offset`` before the item
    along the closing heading, so of the two headings across the long axis
    the one pointing away from the arm is taken (dev's radial layout at
    roll 0). In ``radial`` mode dev's own radial shift is kept and only the
    roll is added (roll in [-90, 90)).
    """
    jaw = cfg.jaw_offset if jaw_offset is None else jaw_offset
    if axis is None:
        poses, reason = al.plan_pick_poses(x, y, cfg)
        return poses, reason, 0.0
    pan_x = cfg.mount_x + ak.SO101.axis_xy[0]
    pan_y = cfg.mount_y + ak.SO101.axis_xy[1]

    def bearing(px, py):
        return math.degrees(math.atan2(py - pan_y, px - pan_x))

    want = math.degrees(axis + math.pi / 2) - CLOSING_BIAS_DEG
    if offset == 'radial':
        roll = wrap_roll(want, bearing(x, y))
        poses, reason = al.plan_pick_poses(x, y, cfg)
    else:
        radial = math.radians(bearing(x, y))
        heading = math.radians(want + CLOSING_BIAS_DEG)
        if math.cos(heading - radial) < 0.0:
            heading += math.pi              # fixed jaw on the arm's side
        sx = x - jaw * math.cos(heading)
        sy = y - jaw * math.sin(heading)
        roll = (math.degrees(heading) - CLOSING_BIAS_DEG
                - bearing(sx, sy) + 180.0) % 360.0 - 180.0
        if not (cfg.zone_min_x <= x <= cfg.zone_max_x):
            return None, 'outside pick zone (x %.2f m)' % x, roll
        if abs(y) > cfg.zone_max_abs_y:
            return None, 'outside pick zone (y %.2f m)' % y, roll
        # Dev's check, about the item: the shifted aim point may leave the
        # nominal zone, and dev's own radial shift is replaced.
        flat = al.PickConfig(**{**cfg.__dict__, 'jaw_offset': 0.0,
                                'zone_min_x': -1.0, 'zone_max_x': 2.0,
                                'zone_max_abs_y': 2.0})
        poses, reason = al.plan_pick_poses(sx, sy, flat)
    if poses is None:
        return None, reason, roll
    for name in ('pre_grasp', 'grasp', 'lift'):
        poses[name][4] = roll
    return poses, reason, roll


class DevWrist(DevBaseline):
    """DevBaseline with the wrist turned, see the module text."""

    def __init__(self, mode='oracle', offset='closing', params=None):
        super().__init__(params)
        if mode not in MODES or offset not in OFFSETS:
            raise ValueError('mode %r offset %r' % (mode, offset))
        self.mode = mode
        self.offset = offset
        self.name = 'dev_wrist_%s' % mode + ('_radial' if offset == 'radial'
                                             else '')
        self.p = {'wrist_mode': mode, 'jaw_offset_dir': offset}

    def run(self, sim):
        """Run one pick on `sim`; ``roll_deg`` is added to the facts."""
        ep = sim.ep
        grip_open = float(self.params['gripper_open'])
        grip_closed = float(self.params['gripper_closed'])
        axis = long_axis_estimate(self.mode, ep)
        poses, reason, roll = plan_rolled_poses(
            ep.est_x, ep.est_y, axis, self.pick_cfg, self.offset)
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
                'dev_says_held': int(held), 'roll_deg': round(roll, 1),
                'turned': int(axis is not None),
                'grasp_q': [float(v) for v in poses['grasp'][:5]],
                'grip_open': float(poses['grasp'][5])}
