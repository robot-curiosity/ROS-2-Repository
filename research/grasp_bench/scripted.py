"""Scripted grasp families (R4, SIM ONLY).

One parametrized policy, ``Scripted``, covers every family; a family is a
preset of parameters plus the grid ``tune_scripted.py`` searches on the TUNE
seeds. All waypoints come from ``ik.solve`` and are executed by a plain
joint-space mover at dev's 30 deg/s (``MOVE_DEG_S``); this is NOT dev's
``arm_safety`` (no hover routing or timeouts), which keeps the gripper command
closed during the lift (see README finding 5 of R2).

The policy sees only the estimated position (true + 0-3 cm error). The
``yaw_aligned`` family also gets a yaw estimate = true yaw + a seeded error,
which the detector does NOT provide today (label results "needs yaw").
"""
import json
import math
from pathlib import Path

import numpy as np

from dev_snapshot import arm_logic as al
from grasp_bench import ik
from grasp_bench import scene

MOVE_DEG_S = 30.0          # arm joint speed, dev's robot.yaml default
GRIP_UNITS_S = 100.0       # gripper speed (assumption of the agent)
STEP_S = 0.02
LIFT_M = 0.15
SETTLE_S = 0.3
CLOSE_S = 1.0

FAMILIES = {
    # name: (fixed params, grid searched on TUNE seeds)
    'top_down': ({'pitch': 90, 'roll': 'fixed0'},
                 {'open': [50, 100], 'z': [0.012, 0.02, 0.03],
                  'off': [0.03, 0.04, 0.05]}),
    'angled': ({'roll': 'fixed0'},
               {'pitch': [60, 45], 'open': [50, 100], 'z': [0.02, 0.04],
                'off': [0.04, 0.055]}),
    'side': ({'roll': 'fixed90'},
             {'pitch': [45, 35], 'open': [50, 100], 'z': [0.06, 0.08],
              'off': [0.04, 0.055]}),
    'yaw_aligned': ({'pitch': 90, 'roll': 'yaw'},
                    {'open': [50, 100], 'z': [0.012, 0.02, 0.03],
                     'off': [0.03, 0.04, 0.05]}),
    'sweep': ({'pitch': 60, 'roll': 'fixed0', 'open': 100},
              {'sweep': [0.05, 0.08], 'z': [0.03, 0.05],
               'off': [0.04, 0.055]}),
    'ground_push': ({'roll': 'fixed0'},
                    {'pitch': [60, 75], 'z': [0.008, 0.015],
                     'sweep': [0.03, 0.06], 'open': [50, 100]}),
}
DEFAULTS = {'pitch': 90, 'roll': 'fixed0', 'open': 50, 'z': 0.03,
            'off': 0.04, 'sweep': 0.0, 'standoff': 0.10, 'yaw_sigma_deg': 0.0}


TUNED = Path(__file__).with_name('scripted_tuned.json')


def load_tuned(family):
    """The family with the parameters chosen by tune_scripted.py.

    ``yaw_aligned_s20`` is yaw_aligned with a 20 degree yaw error (not tuned
    again).
    """
    extra = {}
    if family == 'yaw_aligned_s20':
        family, extra = 'yaw_aligned', {'yaw_sigma_deg': 20.0}
    params = {}
    if TUNED.exists():
        params = json.loads(TUNED.read_text()).get(family, {}).get('params', {})
    params.update(extra)
    pol = Scripted(family, params)
    if extra:
        pol.name += '_s20'
    return pol


def grid_points(family):
    """All parameter dicts of a family's tuning grid (fixed + grid values)."""
    fixed, grid = FAMILIES[family]
    points = [dict(fixed)]
    for key, values in grid.items():
        points = [dict(p, **{key: v}) for p in points for v in values]
    return points


def long_axis_angle(spec, yaw):
    """Direction (rad) of the object's long horizontal axis, or None."""
    if spec.kind == 'sphere' or (spec.kind == 'cylinder' and not spec.lying):
        return None
    if spec.kind == 'cylinder':
        return yaw + math.pi / 2
    return yaw


def est_yaw(ep, sigma_deg):
    """Yaw estimate: truth plus a seeded Gaussian error (oracle variants)."""
    rng = np.random.default_rng([ep.seed, 77, ep.err_cm])
    return ep.yaw + math.radians(sigma_deg) * float(rng.normal())


class Scripted:
    """Open, approach along the gripper axis, close, lift. See module doc.

    ``closing_deg`` (None by default) lets a subclass force the closing axis
    (degrees from +x toward +y); ``target_xy`` is the point it aims at.
    """

    closing_deg = None

    def __init__(self, family, params=None):
        self.family = family
        self.name = 'scripted_' + family
        self.p = dict(DEFAULTS)
        self.p.update(FAMILIES[family][0])
        self.p.update(params or {})

    # --- geometry --------------------------------------------------------
    def target_xy(self, ep):
        """Where to aim (base_link, m): the estimate; subclasses may change."""
        return ep.est_x, ep.est_y

    def _roll(self, ep, pan_deg):
        if self.closing_deg is not None:       # a planner chose the closing axis
            return (self.closing_deg - pan_deg + 90.0) % 180.0 - 90.0
        mode = self.p['roll']
        if mode == 'fixed0':
            return 0.0
        if mode == 'fixed90':
            return 90.0
        axis = long_axis_angle(ep.spec, est_yaw(ep, self.p['yaw_sigma_deg']))
        if axis is None:
            return 0.0
        want = math.degrees(axis + math.pi / 2)          # closing direction
        roll = (want - pan_deg + 90.0) % 180.0 - 90.0    # in [-90, 90)
        return roll

    def _frame_for(self, obj_xy, z, ep, extra_xy=(0.0, 0.0), extra_z=0.0,
                   guess=None):
        """IK for the gripper frame so the object sits `off` along c."""
        pan = math.degrees(math.atan2(obj_xy[1], obj_xy[0] - scene.MOUNT[0]))
        roll = self._roll(ep, pan)
        pitch = self.p['pitch']
        c = np.zeros(3)
        c[:2] = math.sin(math.radians(pitch)) * np.array(
            [math.cos(math.radians(pan)), math.sin(math.radians(pan))])
        q = guess
        for _ in range(3):
            # The frame sits `off` back from the object along the horizontal
            # part of the closing axis; z is the frame height itself.
            target = np.array([obj_xy[0] - self.p['off'] * c[0] + extra_xy[0],
                               obj_xy[1] - self.p['off'] * c[1] + extra_xy[1],
                               z + extra_z])
            q = ik.solve(target, pitch, roll, guess=q)
            if q is None:
                return None, None
            pos, a, c = ik.frame(q)
        return q, (a, c)

    # --- motion ----------------------------------------------------------
    @staticmethod
    def _move(sim, pose, grip=None):
        """Joint-space move at MOVE_DEG_S; gripper follows at GRIP_UNITS_S.

        Every move starts from the last COMMANDED pose, not the measured one:
        a gripper stalled on an object measures more open than it is
        commanded, and restarting from the measurement drops the squeeze at
        the start of each move (v1 flaw, same as TODO item 56).
        """
        cur = np.array(sim.last_command(), float)
        goal = np.array(pose, float)
        if grip is not None:
            goal[5] = grip
        else:
            goal[5] = cur[5]
        t_arm = np.max(np.abs(goal[:5] - cur[:5])) / MOVE_DEG_S
        t_grip = abs(goal[5] - cur[5]) / GRIP_UNITS_S
        n = max(1, int(math.ceil(max(t_arm, t_grip) / STEP_S)))
        for i in range(1, n + 1):
            sim.write(list(cur + (goal - cur) * i / n))
            sim.sleep(STEP_S)

    def run(self, sim):
        """Run one grasp. Returns the policy-side facts for the CSV row."""
        ep, p = sim.ep, self.p
        ox, oy = self.target_xy(ep)
        radial = np.array([ox - scene.MOUNT[0], oy])
        radial = radial / max(np.linalg.norm(radial), 1e-6)
        sweep = p['sweep']
        start_xy = (radial * sweep) if sweep else (0.0, 0.0)
        # grasp pose: object ends where the estimate says; a sweep starts
        # `sweep` further out along the radial direction and drags inwards.
        q_end, geo = self._frame_for((ox, oy), p['z'], ep)
        if q_end is None:
            return {'attempted': 0, 'reason': 'no IK for grasp pose'}
        q_start = q_end
        if sweep:
            q_start, _ = self._frame_for((ox, oy), p['z'], ep,
                                         extra_xy=tuple(start_xy), guess=q_end)
            if q_start is None:
                return {'attempted': 0, 'reason': 'no IK for sweep start'}
        a = geo[0]
        pre_target_shift = -a * p['standoff']
        pos_start, _, _ = ik.frame(q_start)
        q_pre = ik.solve(pos_start + pre_target_shift, p['pitch'],
                         q_start[4], guess=q_start)
        if q_pre is None:
            return {'attempted': 0, 'reason': 'no IK for pre pose'}
        pos_end, _, _ = ik.frame(q_end)
        q_lift = None
        for dz in (LIFT_M, 0.12, 0.10):
            q_lift = ik.solve(pos_end + np.array([0, 0, dz]), p['pitch'],
                              q_end[4], guess=q_end)
            if q_lift is not None:
                break
        if q_lift is None:
            return {'attempted': 0, 'reason': 'no IK for lift pose'}
        hover = list(al.DEFAULT_POSES['hover'])
        self._move(sim, hover, grip=p['open'])
        self._move(sim, list(q_pre) + [p['open']])
        self._move(sim, list(q_start) + [p['open']])
        if sweep:
            self._move(sim, list(q_end) + [p['open']])
        sim.sleep(SETTLE_S)
        t0 = sim.clock()
        self._move(sim, list(q_end) + [0.0], grip=0.0)
        sim.sleep(0.5 * CLOSE_S)
        self._move(sim, list(q_lift) + [0.0], grip=0.0)
        sim.sleep(SETTLE_S)
        return {'attempted': 1, 'reason': 'ok', 'close_s': round(sim.clock() - t0, 2),
                'dev_says_held': '', 'grasp_q': [float(v) for v in q_end],
                'grip_open': p['open']}
