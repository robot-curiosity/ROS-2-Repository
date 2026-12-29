"""R22: the best part of every area on top of dev's behavior (SIM ONLY).

Method name ``stack:<option>=<value>,...``. Every layer is one that an earlier
item measured alone; nothing here is a new algorithm. Defaults (the "full"
stack):

* ``pose=gyro``      R20: wheel odometry plus a gyro (``tracking.py``);
                     ``pose=odom`` keeps the raw wheel odometry.
* ``search=square``  R14: expanding square; ``belief`` is the R15 belief map
                     (``find=4`` is not used), ``lawn`` is dev's own lawnmower.
* ``order=nearest``  R16: item memory, nearest remembered item first
                     (``ms=2`` sightings to confirm); ``order=none`` = no memory.
* ``avoid=potfield`` R17: potential field, 2 s sonar memory, ``k_rep`` 0.016;
                     ``avoid=dev`` = dev's own stop/slow/spin rules.
* ``appr=tight``     R19: dev's approach with ``blind_tolerance`` 0.01 and
                     ``blind_lateral_tolerance`` 0.015; ``appr=dev`` = dev's
                     values. (R19's ``lat=1`` pose-at-picture-time is NOT part
                     of the stack: it needs the R19 step loop.)

Layers touch different places: the pose layer changes ``obs.odom``, the order
layer changes which detection the behavior sees and what the search path
does, the search layer is the search object, the avoidance layer replaces
dev's obstacle handling in SEARCH/APPROACH, the approach layer is two dev
parameters. The grasp is not simulated here (nav_bench grasps always work if
the item is in the pick zone); see RESULTS.md R22 for how that is handled.
"""
import dataclasses
import math

import numpy as np

from nav_bench import interface as itf
from nav_bench import method_local as ml
from nav_bench import order as od
from nav_bench import patterns as pt
from nav_bench import tracking as tr
from nav_bench.belief import BeliefSearch
from nav_bench.method_order import OrderMethod

CAL_S = 2.0           # standstill for the gyro bias, as in R20
TIGHT = {'blind_tolerance': 0.01, 'blind_lateral_tolerance': 0.015}
DEFAULTS = {'pose': 'gyro', 'search': 'square', 'order': 'nearest',
            'avoid': 'potfield', 'appr': 'tight'}
CHOICES = {'pose': ('gyro', 'odom'), 'search': ('square', 'belief', 'lawn'),
           'order': ('nearest', 'none'), 'avoid': ('potfield', 'dev'),
           'appr': ('tight', 'dev')}
POTFIELD = ('potfield', {'k_rep': 0.016, 'mem': 2.0})


def parse(name):
    """'stack:search=belief,order=none' -> full option dict."""
    body = name.split(':', 1)[1] if ':' in name else ''
    opts = dict(DEFAULTS)
    for part in filter(None, body.split(',')):
        key, _, val = part.partition('=')
        if key not in CHOICES or val not in CHOICES[key]:
            raise ValueError('bad option %r in %r' % (part, name))
        opts[key] = val
    return opts


class GoalSearch:
    """A search object that drives to ``goal`` when one is set.

    Everything else (waypoints, ``observe``, ``note_blocked`` ...) is the
    wrapped search's. Same idea as ``order.OrderSearch`` but on any search.
    """

    def __init__(self, base):
        self.base = base
        self.goal = None
        self.arrivals = 0       # only the 'row' policy reads this

    def __getattr__(self, item):
        """Everything not defined here belongs to the wrapped search."""
        return getattr(self.base, item)

    def step(self, pose, now):
        """The base search step, or a step toward the goal."""
        if self.goal is None:
            return self.base.step(pose, now)
        return od.goto_command(pose, self.goal,
                               float(self.base.p['search_speed']))


class _Inner(ml.LocalMethod):
    """The avoidance layer: the potential field or dev's own rules."""

    def step(self, obs):
        """R17 potential-field step, or plain ``DevBaseline.step``."""
        if self.opts['avoid'] == 'potfield':
            return ml.LocalMethod.step(self, obs)
        return ml.DevBaseline.step(self, obs)


class StackMethod(OrderMethod, _Inner):
    """Dev's behavior with the layers chosen by ``options``."""

    def __init__(self, options=None, name=None):
        """``options``: see ``parse``; ``name`` is the CSV method name."""
        self.opts = dict(DEFAULTS)
        self.opts.update(options or {})
        OrderMethod.__init__(self, 'nearest', name=name or 'stack',
                             min_sightings=2)
        # The local layer's own attributes (OrderMethod.__init__ built the
        # LocalMethod part with its defaults).
        if self.opts['avoid'] == 'potfield':
            self.planner_name = POTFIELD[0]
            self.options = {'k_rep': POTFIELD[1]['k_rep']}
            self.mem = POTFIELD[1]['mem']
        else:
            self.planner_name = 'filter'   # built but never used
        if self.opts['appr'] == 'tight':
            self.params.update(TIGHT)
        self.sources = tr.parse_mode('gyro' if self.opts['pose'] == 'gyro'
                                     else 'odom')
        self.needs_sensors = bool(self.sources)
        self.est = None
        self.est_pose = (0.0, 0.0, 0.0)
        self.search = None

    # -- construction ---------------------------------------------------------

    def reset(self, info, rng):
        """Fresh machine; the search object is the chosen one, goal-capable."""
        OrderMethod.reset(self, info, rng)
        which = self.opts['search']
        if which == 'square':
            base = pt.PatternSearch(
                'expanding_square', self.bm.p,
                rng=np.random.default_rng(int(rng.integers(1 << 31))))
        elif which == 'belief':
            base = BeliefSearch(self.bm.p, camera=info.camera)
        else:
            base = self.bm._search            # dev's lawnmower (OrderSearch)
        self.search = GoalSearch(base)
        self.bm._search = self.search
        self.est = tr.PoseEstimator(self.sources, tags=info.tags)
        self.est_pose = (0.0, 0.0, 0.0)

    # -- one tick -------------------------------------------------------------

    def step(self, obs):
        """Pose layer, search observation, order layer, behavior + avoidance."""
        if self.sources:
            self.est_pose = self.est.update(obs.t, obs.odom, obs.extras)
            if obs.t < CAL_S:
                return itf.Action(0.0, 0.0)
            obs = dataclasses.replace(obs, odom=self.est_pose)
        else:
            self.est_pose = tuple(obs.odom)
        pose = (obs.odom[0] - self.shift[0], obs.odom[1] - self.shift[1],
                obs.odom[2])
        base = self.search.base
        if hasattr(base, 'observe'):
            fronts = [obs.sonar.get(n, math.inf)
                      for n in ('front_1', 'front_2')]
            ranges = [r for r in fronts if r == r]
            if self.opts['search'] == 'belief':
                base.observe(pose)
            else:
                base.observe(pose, min(ranges) if ranges else None)
        if self.opts['order'] == 'nearest':
            return OrderMethod.step(self, obs)   # ... then _Inner.step
        return _Inner.step(self, obs)

    def arm_result(self, success, now, action):
        """Order memory bookkeeping, then the belief learns from a find."""
        if self.opts['order'] == 'nearest':
            OrderMethod.arm_result(self, success, now, action)
        else:
            ml.DevBaseline.arm_result(self, success, now, action)
        if success and action == 'pick' and \
                hasattr(self.search.base, 'note_find') and \
                self.opts['search'] == 'belief':
            self.search.base.note_find()
