"""Grasp feedback from the servo only (R6, SIM ONLY).

No camera is available once the item is inside the pick zone, so the only
things the arm knows after it closes are what the STS3215 servos report:
position and load. This module turns the gripper's position and load into
three decisions and runs retry policies on top of the best scripted grasp
(``yaw_aligned``, tuned in R4, oracle yaw):

* after the close: is something between the jaws, or did they shut on air
  (``classify_grip``)?
* after the lift: is it still there, or did it slip out (same function)?
* what to do next (``MODES``): nothing, the same grasp again, or a small
  search pattern around the estimate (``search_offsets``).

The policy never reads the object's pose. The benchmark's truth (``truth_*``
columns) is logged next to every decision so the detector can be scored, and
is not used for any decision. The functions without MuJoCo are unit tested in
``research/tests/test_feedback.py``.

Real-robot needs: gripper position and load from the Feetech bus (dev's
``arm_safety`` already reads positions; load must be added), the jaw closed
reading calibrated per robot (TODO: Bryan, from a real close on nothing).
Biggest sim-to-real risk: the load threshold. The sim's load is the commanded
torque fraction of a position servo; a real STS3215 reports a noisy PWM-like
number that must be measured with and without an item.
"""
import math

import numpy as np

from grasp_bench import ik
from grasp_bench.scripted import (CLOSE_S, LIFT_M, SETTLE_S, Scripted,
                                  load_tuned)
from dev_snapshot import arm_logic as al

# Detector settings. Gripper units are 0 (fully closed command) to 100. The
# jaws closed on air read below EMPTY_UNITS; the numbers are set from the
# TUNE-seed probe in RESULTS.md (R6), not from a datasheet.
EMPTY_UNITS = 4.0         # measured gripper value at or below this = nothing
HOLD_LOAD = 0.30          # servo load fraction at or above this = squeezing
DWELL_S = 1.0             # wait after the lift before the last check, s
RING_M = (0.01, 0.02)     # search ring radii, m (one servo-noise to two cm)

MODES = {
    # name: (max tries, offsets pattern, retry on slip)
    'none': (1, 'same', False),             # = scripted yaw_aligned
    'detect': (1, 'same', False),           # decides nothing, logs verdicts
    'retry_same': (3, 'same', True),
    'retry_search': (3, 'ring', True),
    'retry_search5': (5, 'ring', True),
}


def classify_grip(units, load, empty_units=EMPTY_UNITS, hold_load=HOLD_LOAD):
    """'empty' (jaws shut on nothing), 'holding' or 'unsure'.

    ``units`` is the measured gripper value 0-100, ``load`` the servo load
    fraction 0-1. Closed on air = position near the closed end and little
    load; stalled open of the closed end with load = holding; anything else
    (open far, little load: the jaws are still moving or something light and
    thin) is 'unsure'.
    """
    if units <= empty_units:
        return 'empty'
    if load >= hold_load:
        return 'holding'
    return 'unsure'


def search_offsets(n, pattern, rings=RING_M):
    """The first ``n`` (dx, dy) offsets, metres, from the estimate.

    'same' repeats the estimate. 'ring' starts at the estimate, then visits 4
    points at the first radius (forward, back, left, right in base_link) and 4
    at the second radius, alternating so an error in any direction is tried
    early.
    """
    if pattern == 'same':
        return [(0.0, 0.0)] * n
    out = [(0.0, 0.0)]
    for r in rings:
        for ang in (0.0, math.pi, math.pi / 2, -math.pi / 2):
            out.append((r * math.cos(ang), r * math.sin(ang)))
    return out[:n]


class Feedback(Scripted):
    """``yaw_aligned`` with servo feedback and retries (see module doc)."""

    def __init__(self, mode='retry_search', params=None, empty_units=None,
                 hold_load=None, dwell_s=DWELL_S):
        base = load_tuned('yaw_aligned')
        super().__init__('yaw_aligned', dict(base.p, **(params or {})))
        self.mode = mode
        self.name = 'feedback_' + mode
        self.tries, self.pattern, self.on_slip = MODES[mode]
        self.empty_units = EMPTY_UNITS if empty_units is None else empty_units
        self.hold_load = HOLD_LOAD if hold_load is None else hold_load
        self.dwell_s = 0.0 if mode in ('none', 'detect') else dwell_s
        self.final_wait_s = 0.0   # wait that counts toward the 2 s judge hold
        self.offset = (0.0, 0.0)
        self.log = []

    def target_xy(self, ep):
        return ep.est_x + self.offset[0], ep.est_y + self.offset[1]

    # --- one attempt ----------------------------------------------------
    def _poses(self, ep):
        """(q_pre, q_start, q_end, q_lift) for the current offset, or a reason."""
        p = self.p
        ox, oy = self.target_xy(ep)
        q_end, geo = self._frame_for((ox, oy), p['z'], ep)
        if q_end is None:
            return None, 'no IK for grasp pose'
        pos_end, _, _ = ik.frame(q_end)
        q_pre = ik.solve(pos_end - geo[0] * p['standoff'], p['pitch'],
                         q_end[4], guess=q_end)
        if q_pre is None:
            return None, 'no IK for pre pose'
        q_lift = None
        for dz in (LIFT_M, 0.12, 0.10):
            q_lift = ik.solve(pos_end + np.array([0, 0, dz]), p['pitch'],
                              q_end[4], guess=q_end)
            if q_lift is not None:
                break
        if q_lift is None:
            return None, 'no IK for lift pose'
        return (q_pre, q_end, q_lift), 'ok'

    @staticmethod
    def _truth(sim):
        """Benchmark truth for the log only: object near the gripper frame
        and how high it is. Never used for a decision."""
        pos = sim.object_pos()
        site = sim.data.site_xpos[sim.site]
        return (float(np.linalg.norm(pos - site)),
                float(pos[2] - sim.rest_z))

    def _check(self, sim, stage, k):
        units = sim.read()[5]
        load = sim.gripper_load()
        verdict = classify_grip(units, load, self.empty_units, self.hold_load)
        dist, rise = self._truth(sim)
        self.log.append({'try': k, 'stage': stage, 'units': round(units, 2),
                         'load': round(load, 3), 'verdict': verdict,
                         'truth_dist_m': round(dist, 4),
                         'truth_rise_m': round(rise, 4)})
        return verdict

    def run(self, sim):
        ep, p = sim.ep, self.p
        self.log = []
        offsets = search_offsets(self.tries, self.pattern)
        self._move(sim, list(al.DEFAULT_POSES['hover']), grip=p['open'])
        used, reason, last_close = 0, 'ok', 0.0
        self.final_wait_s = 0.0
        for k, off in enumerate(offsets):
            self.offset = off
            poses, why = self._poses(ep)
            if poses is None:
                if k == 0:
                    return {'attempted': 0, 'reason': why, 'tries': 0}
                continue                              # skip an unreachable point
            q_pre, q_end, q_lift = poses
            used += 1
            self._move(sim, list(q_pre) + [p['open']], grip=p['open'])
            self._move(sim, list(q_end) + [p['open']], grip=p['open'])
            sim.sleep(SETTLE_S)
            t0 = sim.clock()
            self._move(sim, list(q_end) + [0.0], grip=0.0)
            sim.sleep(0.5 * CLOSE_S)
            last_close = round(sim.clock() - t0, 2)
            at_close = self._check(sim, 'close', k)
            retry = self.mode not in ('none', 'detect') and k < len(offsets) - 1
            if at_close == 'empty' and retry:
                reason = 'empty_at_close'
                self._move(sim, list(q_end) + [p['open']], grip=p['open'])
                self._move(sim, list(q_pre) + [p['open']], grip=p['open'])
                continue
            self._move(sim, list(q_lift) + [0.0], grip=0.0)
            sim.sleep(SETTLE_S)
            at_lift = self._check(sim, 'lift', k)
            self.final_wait_s = 0.0
            if self.dwell_s > 0 and at_lift != 'empty':
                # a slow slip shows only after a wait; the wait counts as
                # part of the judge's 2 s hold, so every mode is judged the
                # same time after the lift
                sim.sleep(self.dwell_s)
                self.final_wait_s = self.dwell_s
                at_lift = self._check(sim, 'dwell', k)
            if at_lift == 'empty' and retry and self.on_slip:
                reason = 'empty_after_lift'
                self._move(sim, list(q_lift) + [p['open']], grip=p['open'])
                continue
            reason = 'ok'
            break
        return {'attempted': 1, 'reason': reason, 'tries': used,
                'close_s': last_close, 'dev_says_held': '',
                'grasp_q': [], 'grip_open': p['open']}
