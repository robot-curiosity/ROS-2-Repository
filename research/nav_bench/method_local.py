"""R17: dev's behavior with a different local avoidance layer (SIM ONLY).

Dev's state machine, search path, approach, blind stretch, pick, recover and
safety stage are unchanged. Only while the machine is in SEARCH or APPROACH
is the obstacle handling replaced:

1. the behavior is run with its front and side sonar readings masked (nothing
   seen), so its command is what it WANTS to do (waypoint tracking or
   approach), without dev's stop, slow and spin rules;
2. a ``local.SonarMap`` turns the echoes into points (optionally remembered for
   ``mem`` seconds, which is how a planner copes with the slow sonar cycle);
3. the chosen planner turns the wanted twist and the points into the twist to
   drive; a swept-body check shared by all planners stops anything that would
   close the gap below ``margin``;
4. if the result stays at standstill for ``IDLE_S`` s although motion was
   wanted, a shared escape reverses (rear gap permitting) or turns for
   ``ESCAPE_S`` s;
5. dev's safety stage (speed, acceleration, front hard stop) is applied last.

In BLIND, RECOVER and the arm states dev's own rules run on the real
readings. The one-tick exception: the tick in which SEARCH/APPROACH hands over
to BLIND ran with masked sonars; the safety stage's hard stop still applied.
"""
import math

import numpy as np

from dev_snapshot import behavior_logic as bl
from dev_snapshot import safety_logic as sfl
from dev_snapshot import sonar_scheduler as ss
from nav_bench import interface as itf
from nav_bench import local as lc
from nav_bench.baseline_dev import DevBaseline

IDLE_S = 2.0
ESCAPE_S = 2.0
GUARDED = (bl.SEARCH, bl.APPROACH)
INF = math.inf


def parse(name):
    """'local:dwa,margin=0.15,mem=2,w_clear=1' -> (planner, options)."""
    body = name.split(':', 1)[1] if ':' in name else 'filter'
    parts = [p for p in body.split(',') if p]
    planner = parts[0] if parts and '=' not in parts[0] else 'filter'
    if planner not in lc.PLANNERS:
        raise ValueError('unknown planner %r in %r' % (planner, name))
    opts = {}
    for part in parts:
        if '=' in part:
            key, _, val = part.partition('=')
            opts[key] = float(val)
    return planner, opts


class LocalMethod(DevBaseline):
    """``DevBaseline`` with a swappable local avoidance layer."""

    def __init__(self, planner='filter', name=None, margin=0.15, mem=0.0,
                 stale=None, **planner_options):
        """``margin`` m: smallest allowed gap body to echo point; ``stale``
        s overrides dev's ``sonar_stale_timeout`` (2.0), see R17 delay test."""
        super().__init__(
            params={'sonar_stale_timeout': float(stale)} if stale else None,
            name=name or 'local:%s' % planner)
        self.planner_name = planner
        self.margin = float(margin)
        self.mem = float(mem)
        self.options = planner_options
        self.plan = None
        self.smap = None
        self.rng = None
        self.stats = {}

    def reset(self, info, rng):
        """Fresh machine, map and planner (MPPI keeps state)."""
        super().reset(info, rng)
        self.smap = lc.SonarMap(self.mem, self.params['sonar_stale_timeout'])
        self.plan = lc.make_planner(self.planner_name, **self.options)
        self.rng = np.random.default_rng(int(rng.integers(1 << 31)))
        self._idle_since = None
        self._escape_until = -INF
        self._escape_cmd = (0.0, 0.0)
        self._escape_dir = 1.0
        self.stats = {'escapes': 0, 'blocked_ticks': 0, 'planned_ticks': 0}

    def step(self, obs):
        """One tick: masked behavior, local planner, safety stage."""
        p = self.params
        now = obs.t
        stale = p['sonar_stale_timeout']
        self.smap.update(obs)
        guarded = self.bm.state in GUARDED

        def group(names, missing=INF):
            return ss.apply_staleness(names, obs.sonar, obs.sonar_stamp, now,
                                      stale, missing_value=missing)
        front_real = group(itf.FRONT)
        rear = group(itf.REAR, 0.0 if p['recover_requires_rear'] else INF)
        left, right = group(itf.LEFT), group(itf.RIGHT)
        if guarded:
            front, left, right = [INF, INF], [INF, INF], [INF, INF]
        else:
            front = front_real
        target = bl.fresh_target(obs.target, obs.target_stamp, now,
                                 p['target_stale_timeout'])
        pose = (obs.odom[0] - self.shift[0], obs.odom[1] - self.shift[1],
                obs.odom[2])
        cmd = self.bm.step(now, target, front, rear, left, right, pose=pose)
        lin, ang = cmd.linear, cmd.angular
        if self.bm.state in GUARDED and cmd.arm_action is None:
            lin, ang = self._avoid(obs, lin, ang)
        else:
            self._idle_since = None
        self.safety.note_update(now)
        sonars_ok = sfl.sonars_healthy(
            itf.SONAR_NAMES, obs.sonar_stamp, now, stale)
        required_ok = sfl.required_sonars_ok(
            p['safety_required_sonars'], obs.sonar_stamp, now, stale)
        lin, ang = self.safety.apply(
            now, lin, ang, sfl.front_minimum(front_real), sonars_ok,
            required_ok)
        return itf.Action(lin, ang, cmd.arm_action,
                          info={'state': self.bm.state,
                                'reason': self.bm.reason})

    # -- the avoidance layer ------------------------------------------------

    def _avoid(self, obs, vg, wg):
        """Return the twist to drive for the wanted twist (vg, wg)."""
        now = obs.t
        pts = self.smap.points_base(obs.odom)
        c0 = lc.start_clearance(pts)
        thr = lc.threshold(c0, self.margin)
        wanted = abs(vg) > 0.02 or abs(wg) > 0.05
        if now < self._escape_until:
            ok = lc.make_ok(pts, thr)
            return self._escape_cmd if ok(*self._escape_cmd) else (0.0, 0.0)
        if c0 > lc.FAR_SDF:
            self._idle_since = None
            return vg, wg
        self.stats['planned_ticks'] += 1
        ctx = lc.Ctx(vg, wg, pts, c0, thr, self.rng)
        v, w = self.plan(ctx)
        v, w = lc.swept_filter(pts, v, w, thr)
        if wanted and abs(v) < 0.02 and abs(w) < 0.05:
            self.stats['blocked_ticks'] += 1
            if self._idle_since is None:
                self._idle_since = now
            elif now - self._idle_since >= IDLE_S:
                return self._start_escape(now, pts, thr)
        else:
            self._idle_since = None
        return v, w

    def _start_escape(self, now, pts, thr):
        """Reverse if the swept body allows it, else turn the other way."""
        ok = lc.make_ok(pts, thr, horizon=0.9)
        self._escape_dir = -self._escape_dir
        options = [(-0.1, 0.0), (0.0, 0.6 * self._escape_dir),
                   (0.0, -0.6 * self._escape_dir)]
        cmd = (0.0, 0.0)
        for cand in options:
            if ok(*cand):
                cmd = cand
                break
        self._escape_cmd = cmd
        self._escape_until = now + ESCAPE_S
        self._idle_since = None
        self.stats['escapes'] += 1
        return cmd
