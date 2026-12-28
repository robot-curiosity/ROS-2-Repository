"""R18: a global planner for the search legs (SIM ONLY).

Built on the R17 method (``LocalMethod`` with the potential field and a 2 s
sonar memory): dev's state machine, approach, blind stretch, pick and safety
stage are unchanged, and the local avoidance layer still runs last. Added:

1. an evidence grid in the odometry frame. ``map=sonar``: built only from the
   echoes (what the robot has today). ``map=prior``: pre-filled from a drawn
   map of the walls and obstacles (exact geometry, aligned at the start pose,
   so only odometry drift misplaces it) and still updated by echoes;
2. in SEARCH only: if the straight line from the robot to the current search
   waypoint crosses the inflated grid, plan a path to it (A*, Theta* or
   RRT*), and steer along the path (a point 0.6 m ahead on it) instead of
   dev's straight turn-and-drive. With a clear line the behavior's own twist
   passes through, so with no obstacle this method equals the R17 row;
3. a path is replanned when a cell on it becomes blocked, when the waypoint
   changes, or after 3 s. No path found: the behavior's twist is used.

Dev's own waypoint skip (``search_stuck_timeout``) stays.
"""
import math
import time

import numpy as np

from dev_snapshot import behavior_logic as bl
from nav_bench import gridplan as gp
from nav_bench import local as lc
from nav_bench.method_local import LocalMethod
from nav_bench.sim import SONAR_POSE
from nav_bench.world import wrap

REPLAN_S = 3.0
LOOKAHEAD_M = 0.6
LOCAL = {'k_rep': 0.016}      # R17's chosen potential-field setting
LOCAL_MEM = 2.0               # R17's chosen sonar memory (s)


def parse(name):
    """'glob:thetastar,map=prior,inflate=0.4' -> (planner, options).

    Options: map (sonar|prior), inflate (m), rmin (m, hybrid), perr (m) and
    pyaw (degrees): the drawn map is placed with that start-pose error."""
    body = name.split(':', 1)[1] if ':' in name else 'astar'
    parts = [p for p in body.split(',') if p]
    planner = parts[0] if parts and '=' not in parts[0] else 'astar'
    if planner not in ('astar', 'thetastar', 'rrtstar', 'dstarlite',
                       'hybrid'):
        raise ValueError('unknown planner %r in %r' % (planner, name))
    opts = {}
    for part in parts:
        if '=' in part:
            key, _, val = part.partition('=')
            opts[key] = val if key == 'map' else float(val)
    return planner, opts


class GlobalMethod(LocalMethod):
    """Search legs follow a grid path when the straight line is blocked."""

    def __init__(self, planner='astar', name=None, map='sonar',
                 inflate=0.33, rmin=0.5, perr=0.0, pyaw=0.0,
                 **local_options):
        """``map`` 'sonar' or 'prior'; ``inflate`` m: robot radius used for
        planning (the body is 0.25 x 0.28 half sizes, so 0.33 is between
        the half-width and the circumscribed radius 0.375)."""
        opts = dict(LOCAL)
        opts.update(local_options)
        super().__init__('potfield', name=name or 'glob:%s' % planner,
                         mem=LOCAL_MEM, **opts)
        if map not in ('sonar', 'prior'):
            raise ValueError('map must be sonar or prior')
        self.kind = planner
        self.map_kind = map
        self.inflate = float(inflate)
        self.rmin = float(rmin)
        self.perr = float(perr)
        self.pyaw = math.radians(float(pyaw))

    def reset(self, info, rng):
        """New grid (filled from the drawn map if asked), no path."""
        super().reset(info, rng)
        self.grid = gp.Grid(info.search_area)
        if self.map_kind == 'prior':
            if info.prior_map is None:
                raise RuntimeError('map=prior needs info.prior_map')
            self.grid.fill_from(self._placed_map(info.prior_map, rng))
        self.prng = np.random.default_rng(int(rng.integers(1 << 31)))
        self.last_stamp = {}
        self.blocked = None
        self.blocked_t = -1e9
        self.path = None
        self.path_goal = None
        self.path_t = -1e9
        self.dstar = gp.DStarLite()
        self.stats.update({'plans': 0, 'expanded': 0, 'plan_s': 0.0, 'no_path': 0,
                           'path_ticks': 0})

    def _placed_map(self, drawn, rng):
        """The drawn map as the robot believes it sits in the odometry frame.

        With ``perr`` or ``pyaw`` set, the start pose in the map is wrong:
        the map is shifted by ``perr`` m in a random direction and rotated
        by +-``pyaw`` degrees about the start (random sign), drawn once per
        episode from a stream of its own (the planner's other random numbers
        are not changed).
        """
        if not self.perr and not self.pyaw:
            return drawn
        r = np.random.default_rng([int(rng.integers(1 << 31)), 18])
        ang = r.random() * 2.0 * math.pi
        dx, dy = self.perr * math.cos(ang), self.perr * math.sin(ang)
        dth = self.pyaw * (1.0 if r.random() < 0.5 else -1.0)
        c, s = math.cos(dth), math.sin(dth)
        self.stats['map_error'] = (dx, dy, dth)

        def occupied(pts):
            q = np.stack([c * pts[:, 0] - s * pts[:, 1] + dx,
                          s * pts[:, 0] + c * pts[:, 1] + dy], 1)
            return drawn(q)
        return occupied

    # -- grid ---------------------------------------------------------------

    def _update_grid(self, obs):
        x, y, yaw = obs.odom
        c, s = math.cos(yaw), math.sin(yaw)
        for name, stamp in obs.sonar_stamp.items():
            rng = obs.sonar.get(name)
            if rng is None or not math.isfinite(rng) \
                    or self.last_stamp.get(name) == stamp:
                continue
            self.last_stamp[name] = stamp
            sx, sy, sh = SONAR_POSE[name]
            self.grid.add_echo(x + c * sx - s * sy, y + s * sx + c * sy,
                               yaw + sh, rng, rng < lc.NO_ECHO)

    def _blocked(self, now):
        if self.blocked is None or now - self.blocked_t >= 1.0:
            self.blocked = self.grid.inflated(self.inflate)
            self.blocked_t = now
        return self.blocked

    # -- the global layer ---------------------------------------------------

    def _avoid(self, obs, vg, wg):
        """Grid path steering in SEARCH, then R17's local layer."""
        self._update_grid(obs)
        if self.bm.state == bl.SEARCH:
            vg, wg = self._global(obs, vg, wg)
        else:
            self.path = None
        return super()._avoid(obs, vg, wg)

    def _global(self, obs, vg, wg):
        wp = self.bm.search.target
        if wp is None:
            self.path = None
            return vg, wg
        now = obs.t
        x, y, yaw = obs.odom
        goal = (wp[0] + self.shift[0], wp[1] + self.shift[1])
        blocked = gp.free_start(self._blocked(now), self.grid, x, y)
        a = self.grid.to_cell(x, y)
        b = self.grid.to_cell(*goal)
        if self.grid.inside(*a) and self.grid.inside(*b) and \
                gp.line_free(blocked, a, b):
            self.path = self.path_goal = None
            return vg, wg
        if self._need_plan(goal, now, blocked):
            t0 = time.perf_counter()
            before = self.dstar.total_expanded
            raw = gp.plan(self.kind, self.grid, self._blocked(now), (x, y),
                          goal, rng=self.prng, yaw=yaw, state=self.dstar,
                          **({'rmin': self.rmin}
                             if self.kind == 'hybrid' else {}))
            self.stats['expanded'] += self.dstar.total_expanded - before
            self.stats['plans'] += 1
            self.stats['plan_s'] += time.perf_counter() - t0
            self.path_goal, self.path_t = goal, now
            self.path = gp.densify(raw) if raw else None
            if self.path is None:
                self.stats['no_path'] += 1
        if self.path is None:
            return vg, wg
        return self._follow(obs, vg)

    def _need_plan(self, goal, now, blocked):
        if self.path_goal != goal or now - self.path_t >= REPLAN_S:
            return True
        if self.path is None:          # a failed plan waits for REPLAN_S
            return False
        for px, py in self.path[::3]:
            i, j = self.grid.to_cell(px, py)
            if self.grid.inside(i, j) and blocked[i, j]:
                return True
        return False

    def _follow(self, obs, vg):
        x, y, yaw = obs.odom
        pts = self.path
        near = min(range(len(pts)),
                   key=lambda k: math.hypot(pts[k][0] - x, pts[k][1] - y))
        ahead = min(len(pts) - 1, near + int(LOOKAHEAD_M / 0.1))
        tx, ty = pts[ahead]
        if near >= len(pts) - 3:
            self.path = self.path_goal = None
            return 0.0, 0.0
        err = wrap(math.atan2(ty - y, tx - x) - yaw)
        w = max(-0.8, min(0.8, 1.5 * err))
        self.stats['path_ticks'] += 1
        if abs(err) > 0.5:
            return 0.0, w if w else 0.3
        speed = self.params.get('search_speed', 0.2)
        return speed * max(0.0, math.cos(err)), w
