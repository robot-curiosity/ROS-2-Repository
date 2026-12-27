"""Coverage patterns for R14 (SIM ONLY): waypoint generators and a search class.

Every pattern replaces only ``BehaviorMachine._search`` (where the robot
drives while no item is seen). Approach, blind drive, pick, avoidance and the
safety stage are dev's, unchanged, so a row differs from ``dev_baseline`` only
in the search path. Poses are in the odom frame shifted so the search area is
centred on the origin, like dev's ``LawnmowerSearch``.

Static patterns return a waypoint list that is driven in order and repeated.
Dynamic ones (``random_bounce``, ``frontier``, ``cells``) choose the next
waypoint when the last one is reached or skipped.
"""
import math

import numpy as np

from dev_snapshot import search_pattern as sp

STATIC = ('lawnmower', 'spiral_in', 'expanding_square', 'perimeter_rows')
DYNAMIC = ('random_bounce', 'frontier', 'cells')
ALL = STATIC + DYNAMIC


def half_sizes(length, width, margin):
    """Half length and half width of the area after the edge margin."""
    return max(length / 2.0 - margin, 0.0), max(width / 2.0 - margin, 0.0)


def _nearest_first(points, start):
    """Rotate a closed loop so it begins at the corner nearest to start."""
    d = [math.hypot(p[0] - start[0], p[1] - start[1]) for p in points]
    k = int(np.argmin(d))
    return points[k:] + points[:k]


def rect_loop(hl, hw, start=(0.0, 0.0)):
    """Corners of the rectangle, beginning at the corner nearest ``start``."""
    pts = [(-hl, -hw), (hl, -hw), (hl, hw), (-hl, hw)]
    return _nearest_first(pts, start)


def spiral_in(start, hl, hw, spacing):
    """Rectangular loops from the edge inward, one ``spacing`` per loop."""
    pts = []
    k = 0
    while True:
        a, b = hl - k * spacing, hw - k * spacing
        if a <= 0.05 or b <= 0.05:
            pts.append((0.0, 0.0))
            break
        loop = rect_loop(a, b, start if k == 0 else (pts[-1]))
        pts.extend(loop)
        k += 1
        if k > 100:
            break
    return pts


def expanding_square(start, hl, hw, spacing):
    """Square spiral outward from ``start``; legs s, s, 2s, 2s, 3s, ...

    Points are clipped into the area. Stops when a whole ring lies outside.
    """
    x, y = float(start[0]), float(start[1])
    pts = [(x, y)]
    dirs = [(1, 0), (0, 1), (-1, 0), (0, -1)]
    leg, i = 1, 0
    while True:
        dx, dy = dirs[i % 4]
        x += dx * leg * spacing
        y += dy * leg * spacing
        pts.append((min(max(x, -hl), hl), min(max(y, -hw), hw)))
        i += 1
        if i % 2 == 0:
            leg += 1
        if leg * spacing > 2.0 * max(hl, hw) + spacing or i > 400:
            break
    # Drop consecutive duplicates made by clipping.
    out = [pts[0]]
    for p in pts[1:]:
        if math.hypot(p[0] - out[-1][0], p[1] - out[-1][1]) > 0.05:
            out.append(p)
    return out


def perimeter_rows(start, length, width, spacing, margin):
    """Drive the edge once, then lawnmower rows in the area inside it."""
    hl, hw = half_sizes(length, width, margin)
    loop = rect_loop(hl, hw, start)
    inner = sp.build_waypoints(
        loop[-1], length - 2 * spacing * 0.5, width - 2 * spacing * 0.5,
        spacing, margin)
    return loop + [loop[0]] + inner


def static_waypoints(name, start, length, width, spacing, margin):
    """Waypoint list for a static pattern."""
    hl, hw = half_sizes(length, width, margin)
    if name == 'lawnmower':
        return sp.build_waypoints(start, length, width, spacing, margin)
    if name == 'spiral_in':
        return spiral_in(start, hl, hw, spacing)
    if name == 'expanding_square':
        return expanding_square(start, hl, hw, spacing)
    if name == 'perimeter_rows':
        return perimeter_rows(start, length, width, spacing, margin)
    raise ValueError(name)


class SeenGrid:
    """Believed coverage in the odom frame (camera wedge, numpy)."""

    def __init__(self, hl, hw, cell=0.25, detect_range=1.5, hfov_deg=66.0):
        """Grid over [-hl, hl] x [-hw, hw]."""
        self.cell = cell
        self.nx = max(1, int(math.ceil(2 * hl / cell)))
        self.ny = max(1, int(math.ceil(2 * hw / cell)))
        self.x0, self.y0 = -hl, -hw
        xs = self.x0 + (np.arange(self.nx) + 0.5) * cell
        ys = self.y0 + (np.arange(self.ny) + 0.5) * cell
        self.cx, self.cy = np.meshgrid(xs, ys, indexing='ij')
        self.seen = np.zeros((self.nx, self.ny), bool)
        self.range, self.half = detect_range, math.radians(hfov_deg) / 2.0

    def mark(self, pose):
        """Mark cells inside the view wedge of ``pose``."""
        dx, dy = self.cx - pose[0], self.cy - pose[1]
        d = np.hypot(dx, dy)
        ang = np.arctan2(dy, dx) - pose[2]
        ang = np.abs(np.arctan2(np.sin(ang), np.cos(ang)))
        self.seen |= (d <= self.range) & ((ang <= self.half) | (d < 0.15))

    def fraction(self):
        """Fraction of cells believed seen."""
        return float(self.seen.mean())

    def nearest_unseen(self, pose, turn_cost=0.3):
        """Centre of the unseen cell with the lowest distance + turn cost.

        Returns None when everything is seen.
        """
        if self.seen.all():
            return None
        dx, dy = self.cx - pose[0], self.cy - pose[1]
        d = np.hypot(dx, dy)
        ang = np.arctan2(dy, dx) - pose[2]
        turn = np.abs(np.arctan2(np.sin(ang), np.cos(ang)))
        cost = np.where(self.seen, np.inf, d + turn_cost * turn)
        i, j = np.unravel_index(int(np.argmin(cost)), cost.shape)
        return float(self.cx[i, j]), float(self.cy[i, j])


def random_bounce_target(pose, hl, hw, rng, min_leg=1.0):
    """A point on the area edge along a random heading from ``pose``.

    The heading is uniform; the leg is cut at the area boundary, so the robot
    "bounces" off the edge. A leg shorter than ``min_leg`` is redrawn.
    """
    x, y = pose[0], pose[1]
    for _ in range(20):
        th = float(rng.uniform(-math.pi, math.pi))
        c, s = math.cos(th), math.sin(th)
        ts = []
        if c > 1e-6:
            ts.append((hl - x) / c)
        elif c < -1e-6:
            ts.append((-hl - x) / c)
        if s > 1e-6:
            ts.append((hw - y) / s)
        elif s < -1e-6:
            ts.append((-hw - y) / s)
        t = min(ts) if ts else 0.0
        if t >= min_leg:
            return (x + c * t, y + s * t)
    return (0.0, 0.0)


class CellRows:
    """Boustrophedon rows split into cells; cells with a sonar hit are skipped.

    Obstacle cells come from the front sonar (hit point = pose + range along
    the heading, only ranges under ``max_hit``). A simple form: the robot
    skips an occupied cell but does not plan around it; dev's reactive
    avoidance still does the steering.
    """

    def __init__(self, length, width, spacing, margin, cell=0.5, max_hit=1.2):
        """Cells of ``cell`` metres along rows ``spacing`` apart."""
        hl, hw = half_sizes(length, width, margin)
        self.cell, self.max_hit = cell, max_hit
        n_rows = max(2, int(math.ceil(2 * hw / spacing)) + 1)
        ys = np.linspace(-hw, hw, n_rows)
        n_cols = max(2, int(math.ceil(2 * hl / cell)) + 1)
        xs = np.linspace(-hl, hl, n_cols)
        self.order = []
        for r, y in enumerate(ys):
            row = [(float(x), float(y)) for x in (xs if r % 2 == 0 else xs[::-1])]
            self.order.extend(row)
        self.occupied = set()
        self.index = -1

    def key(self, x, y):
        """Occupancy key of a point."""
        return (int(math.floor(x / self.cell)), int(math.floor(y / self.cell)))

    def note_hit(self, pose, rng_m):
        """Record a sonar hit ahead of ``pose`` at ``rng_m`` metres."""
        if not (0.05 < rng_m < self.max_hit):
            return
        self.occupied.add(self.key(pose[0] + rng_m * math.cos(pose[2]),
                                   pose[1] + rng_m * math.sin(pose[2])))

    def start(self, pose):
        """Index of the cell nearest to ``pose`` (start of the first row)."""
        d = [math.hypot(p[0] - pose[0], p[1] - pose[1]) for p in self.order]
        self.index = int(np.argmin(d)) - 1

    def next(self):
        """Next free cell centre, wrapping around the list."""
        n = len(self.order)
        for _ in range(n):
            self.index = (self.index + 1) % n
            p = self.order[self.index]
            if self.key(*p) not in self.occupied:
                return p
        return self.order[self.index]


class PatternSearch(sp.LawnmowerSearch):
    """Drop-in for dev's ``LawnmowerSearch`` with another coverage pattern."""

    def __init__(self, pattern, params=None, rng=None, spacing=None):
        """``spacing`` overrides the row spacing (m) for every pattern."""
        super().__init__(params)
        if pattern not in ALL:
            raise ValueError(pattern)
        self.pattern = pattern
        self.rng = rng if rng is not None else np.random.default_rng(0)
        self._spacing = spacing
        self._pose = (0.0, 0.0, 0.0)
        self.grid = None
        self.cells = None

    def spacing(self):
        """Row or loop spacing in metres."""
        return float(self._spacing) if self._spacing else super().spacing()

    def _extent(self):
        p = self.p
        return half_sizes(p['search_area_length'], p['search_area_width'],
                          p['search_edge_margin'])

    def observe(self, pose, front_range=None):
        """Called every tick: update believed coverage and obstacle cells."""
        self._pose = pose
        if self.grid is not None:
            self.grid.mark(pose)
        if self.cells is not None and front_range is not None:
            self.cells.note_hit(pose, front_range)

    def _ensure(self, pose):
        if self.waypoints:
            return
        p = self.p
        hl, hw = self._extent()
        if self.pattern in STATIC:
            self.waypoints = static_waypoints(
                self.pattern, (pose[0], pose[1]), p['search_area_length'],
                p['search_area_width'], self.spacing(), p['search_edge_margin'])
        elif self.pattern == 'random_bounce':
            self.waypoints = [random_bounce_target(pose, hl, hw, self.rng)]
        elif self.pattern == 'frontier':
            self.grid = SeenGrid(hl, hw, detect_range=p['search_detect_range'],
                                 hfov_deg=p['search_camera_hfov_deg'])
            self.grid.mark(pose)
            self.waypoints = [self.grid.nearest_unseen(pose) or (0.0, 0.0)]
        else:
            self.cells = CellRows(p['search_area_length'],
                                  p['search_area_width'], self.spacing(),
                                  p['search_edge_margin'])
            self.cells.start(pose)
            self.waypoints = [self.cells.next()]
        self.index = 0
        self._best_dist = math.inf
        self._progress_time = None

    def _next(self):
        pose = self._pose
        if self.pattern == 'random_bounce':
            hl, hw = self._extent()
            self.waypoints = [random_bounce_target(pose, hl, hw, self.rng)]
        elif self.pattern == 'frontier':
            nxt = self.grid.nearest_unseen(pose)
            if nxt is None:                       # lap done: start again
                self.grid.seen[:] = False
                self.laps += 1
                nxt = self.grid.nearest_unseen(pose) or (0.0, 0.0)
            self.waypoints = [nxt]
        elif self.pattern == 'cells':
            self.waypoints = [self.cells.next()]
        else:
            return super()._next()
        self.index = 0
        self._best_dist = math.inf
        self._progress_time = None

    def step(self, pose, now):
        """Remember the pose, then drive like the dev search."""
        self._pose = pose
        return super().step(pose, now)
