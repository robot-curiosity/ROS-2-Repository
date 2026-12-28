"""R18: occupancy grid and global planners (SIM ONLY, numpy and heapq only).

Everything is in the odometry frame, metres. ``Grid`` is built from sonar
echoes (free along the ray, occupied at the echo) or filled from a drawn map.
Planners take the INFLATED blocked array (``Grid.inflated``) and return a
list of (x, y) points, or None:

* ``astar``     8-connected A* on the cells (octile heuristic);
* ``thetastar`` Theta*: A* with line-of-sight parent shortcuts (any angle);
* ``rrtstar``   RRT* with a fixed number of samples (seeded rng);
* ``dstarlite`` D* Lite (Koenig and Likhachev 2002) on the same 8-connected
  graph as A*: a backward search from the goal that is repaired, not redone,
  when cells change (run 2);
* ``hybrid``    hybrid A*: (x, y, heading) states, forward arcs with a
  minimum turning radius, a holonomic-with-obstacles heuristic (run 2).

Unknown cells count as free (the only choice with no map: plan through what
has not been seen and replan when an echo says otherwise).
"""
import heapq
import math

import numpy as np

CELL = 0.10
HIT_W = 2.0          # evidence added to the echo cell
FREE_W = 0.3         # evidence removed along a heard ray
MISS_W = 0.15        # ... along a "no echo" ray (may be an oblique wall)
MISS_RANGE = 1.0     # m, a no-echo ray clears only this far
EV_MIN, EV_MAX = -4.0, 6.0
OCC_AT = 1.0
SQRT2 = math.sqrt(2.0)


class Grid:
    """Evidence grid over a rectangle (xmin, xmax, ymin, ymax) plus padding."""

    def __init__(self, area, cell=CELL, pad=2.0):
        """Empty grid; every cell unknown (evidence 0)."""
        xmin, xmax, ymin, ymax = area
        self.cell = float(cell)
        self.x0, self.y0 = xmin - pad, ymin - pad
        self.nx = int(math.ceil((xmax - xmin + 2 * pad) / cell))
        self.ny = int(math.ceil((ymax - ymin + 2 * pad) / cell))
        self.ev = np.zeros((self.nx, self.ny))

    def to_cell(self, x, y):
        """World point -> (i, j) (may be outside the grid)."""
        return (int(math.floor((x - self.x0) / self.cell)),
                int(math.floor((y - self.y0) / self.cell)))

    def to_xy(self, i, j):
        """Cell centre."""
        return (self.x0 + (i + 0.5) * self.cell,
                self.y0 + (j + 0.5) * self.cell)

    def inside(self, i, j):
        """Is the cell on the grid."""
        return 0 <= i < self.nx and 0 <= j < self.ny

    def add_echo(self, ox, oy, head, rng, hit, max_free=2.0):
        """One sonar reading from (ox, oy) along ``head``.

        ``hit`` False = no echo (reported at the sensor maximum).
        """
        reach = min(rng, max_free) if hit else MISS_RANGE
        w = FREE_W if hit else MISS_W
        c, s = math.cos(head), math.sin(head)
        step = self.cell * 0.5
        d = 0.0
        stop = reach - (0.12 if hit else 0.0)
        while d < stop:
            i, j = self.to_cell(ox + c * d, oy + s * d)
            if self.inside(i, j):
                self.ev[i, j] = max(EV_MIN, self.ev[i, j] - w)
            d += step
        if hit and rng <= max_free:
            i, j = self.to_cell(ox + c * rng, oy + s * rng)
            if self.inside(i, j):
                self.ev[i, j] = min(EV_MAX, self.ev[i, j] + HIT_W)

    def fill_from(self, occupied):
        """Mark cells from a drawn map: ``occupied(xy (N, 2)) -> bool (N,)``."""
        ii, jj = np.meshgrid(np.arange(self.nx), np.arange(self.ny),
                             indexing='ij')
        pts = np.stack([self.x0 + (ii.ravel() + 0.5) * self.cell,
                        self.y0 + (jj.ravel() + 0.5) * self.cell], 1)
        occ = np.asarray(occupied(pts), dtype=bool).reshape(self.nx, self.ny)
        self.ev = np.where(occ, EV_MAX, 0.0)

    def inflated(self, radius):
        """Boolean array: cells whose centre is within ``radius`` of an
        occupied cell."""
        occ = self.ev > OCC_AT
        out = occ.copy()
        r = int(math.ceil(radius / self.cell))
        for di in range(-r, r + 1):
            for dj in range(-r, r + 1):
                if di == 0 and dj == 0:
                    continue
                if math.hypot(di, dj) * self.cell > radius:
                    continue
                src = occ[max(0, -di):self.nx - max(0, di),
                          max(0, -dj):self.ny - max(0, dj)]
                out[max(0, di):self.nx - max(0, -di),
                    max(0, dj):self.ny - max(0, -dj)] |= src
        return out


def free_start(blocked, grid, x, y, radius=0.30):
    """Copy of ``blocked`` with a disc around (x, y) freed (the robot is
    where it is, even if the inflated map says otherwise)."""
    out = blocked.copy()
    ci, cj = grid.to_cell(x, y)
    r = int(math.ceil(radius / grid.cell))
    for i in range(ci - r, ci + r + 1):
        for j in range(cj - r, cj + r + 1):
            if grid.inside(i, j) and math.hypot(i - ci, j - cj) * \
                    grid.cell <= radius:
                out[i, j] = False
    return out


def nearest_free(blocked, grid, x, y, max_d=1.0):
    """Cell nearest to (x, y) that is free, or None within ``max_d`` m."""
    ci, cj = grid.to_cell(x, y)
    if grid.inside(ci, cj) and not blocked[ci, cj]:
        return ci, cj
    r = int(math.ceil(max_d / grid.cell))
    best, best_d = None, 1e9
    for i in range(ci - r, ci + r + 1):
        for j in range(cj - r, cj + r + 1):
            if grid.inside(i, j) and not blocked[i, j]:
                d = math.hypot(i - ci, j - cj)
                if d < best_d and d * grid.cell <= max_d:
                    best, best_d = (i, j), d
    return best


def line_free(blocked, a, b):
    """Is the straight line between cell centres a and b free?

    Sampled every quarter cell and tested with the same floor() rule as
    ``Grid.to_cell``, so it agrees with ``segment_free`` (a thin Bresenham
    line can slip between two blocked cells).
    """
    (i0, j0), (i1, j1) = a, b
    n = max(1, 4 * int(max(abs(i1 - i0), abs(j1 - j0))))
    t = np.arange(n + 1) / n
    ii = np.floor(i0 + 0.5 + t * (i1 - i0)).astype(int)
    jj = np.floor(j0 + 0.5 + t * (j1 - j0)).astype(int)
    nx, ny = blocked.shape
    if ii.min() < 0 or jj.min() < 0 or ii.max() >= nx or jj.max() >= ny:
        return False
    return not blocked[ii, jj].any()


def _octile(a, b):
    dx, dy = abs(a[0] - b[0]), abs(a[1] - b[1])
    return (dx + dy) + (SQRT2 - 2.0) * min(dx, dy)


_NEIGH = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
          (1, 1, SQRT2), (1, -1, SQRT2), (-1, 1, SQRT2), (-1, -1, SQRT2)]


MAX_EXPAND = 4000      # cells; a search that needs more is given up


def _search(blocked, start, goal, any_angle):
    """A* (``any_angle`` False) or Theta* on cells; list of cells or None."""
    nx, ny = blocked.shape
    g = {start: 0.0}
    parent = {start: start}
    heap = [(_octile(start, goal), 0, start)]
    closed = set()
    count = 0
    while heap and len(closed) < MAX_EXPAND:
        _, _, cur = heapq.heappop(heap)
        if cur in closed:
            continue
        if cur == goal:
            path = [cur]
            while path[-1] != start:
                path.append(parent[path[-1]])
            return path[::-1]
        closed.add(cur)
        for di, dj, cost in _NEIGH:
            n = (cur[0] + di, cur[1] + dj)
            if not (0 <= n[0] < nx and 0 <= n[1] < ny) or blocked[n] \
                    or n in closed:
                continue
            if di and dj and (blocked[cur[0] + di, cur[1]]
                              or blocked[cur[0], cur[1] + dj]):
                continue          # no corner cutting
            par = parent[cur]
            if any_angle and line_free(blocked, par, n):
                cand = g[par] + math.hypot(n[0] - par[0], n[1] - par[1])
                via = par
            else:
                cand = g[cur] + cost
                via = cur
            if cand < g.get(n, 1e18):
                g[n] = cand
                parent[n] = via
                count += 1
                heapq.heappush(heap, (cand + _octile(n, goal), count, n))
    return None


def plan(kind, grid, blocked, start_xy, goal_xy, rng=None, yaw=0.0,
         state=None, **kw):
    """Plan a path of (x, y) points from start to goal, or None.

    ``kind`` is 'astar', 'thetastar', 'rrtstar', 'dstarlite' (needs a
    ``DStarLite`` as ``state``, kept between calls) or 'hybrid' (uses
    ``yaw``). The goal is moved to the nearest free cell (within 1 m); the
    start cell is always allowed.
    """
    blocked = free_start(blocked, grid, *start_xy)
    s = grid.to_cell(*start_xy)
    gl = nearest_free(blocked, grid, *goal_xy)
    if gl is None or not grid.inside(*s):
        return None
    if kind == 'rrtstar':
        return rrt_star(grid, blocked, start_xy, grid.to_xy(*gl), rng, **kw)
    if kind == 'hybrid':
        return hybrid_astar(grid, blocked, start_xy, yaw, grid.to_xy(*gl),
                            **kw)
    if kind == 'dstarlite':
        cells = state.plan(blocked, s, gl)
        return None if cells is None else [grid.to_xy(*c) for c in cells]
    cells = _search(blocked, s, gl, kind == 'thetastar')
    if cells is None:
        return None
    # Cell centres only: the planner's line-of-sight tests are between
    # centres, so the path is exactly what was checked.
    return [grid.to_xy(*c) for c in cells]


def _edge(blocked, u, v):
    """Cost of the 8-connected step u -> v (inf if blocked or corner cut)."""
    nx, ny = blocked.shape
    if not (0 <= v[0] < nx and 0 <= v[1] < ny) or blocked[v] or blocked[u]:
        return math.inf
    di, dj = v[0] - u[0], v[1] - u[1]
    if di and dj:
        if blocked[u[0] + di, u[1]] or blocked[u[0], u[1] + dj]:
            return math.inf
        return SQRT2
    return 1.0


class DStarLite:
    """D* Lite on the 8-connected grid (cost in cells, like ``_search``).

    The search runs from the goal back to the robot, so when the robot moves
    or cells change only the affected vertices are repaired. A new goal, a
    big change (more than ``REINIT`` cells) or a search past ``MAX_EXPAND``
    expansions starts again. ``repair_expanded`` counts the vertex expansions
    that repaired the search for the new start and cells in the last ``plan``
    call, ``total_expanded`` all expansions (including the virtual walk that
    reads the path out).
    """

    REINIT = 1500

    def __init__(self):
        """Empty: the first ``plan`` call builds the search."""
        self.goal = None
        self.expanded = 0
        self.repair_expanded = 0
        self.total_expanded = 0
        self.reinits = 0

    def _start_over(self, blocked, start, goal):
        self.blocked = blocked.copy()
        self.goal, self.s, self.last, self.km = goal, start, start, 0.0
        self.g, self.rhs = {}, {goal: 0.0}
        self.heap, self.queued, self.count = [], {}, 0
        self._queue(goal)
        self.reinits += 1

    def _key(self, u):
        m = min(self.g.get(u, math.inf), self.rhs.get(u, math.inf))
        return (m + _octile(self.s, u) + self.km, m)

    def _queue(self, u):
        key = self._key(u)
        self.queued[u] = key
        self.count += 1
        heapq.heappush(self.heap, (key, self.count, u))

    def _update(self, u):
        nx, ny = self.blocked.shape
        if not (0 <= u[0] < nx and 0 <= u[1] < ny):
            return
        if u != self.goal:
            best = math.inf
            for di, dj, _ in _NEIGH:
                v = (u[0] + di, u[1] + dj)
                c = _edge(self.blocked, u, v)
                if c < math.inf:
                    best = min(best, c + self.g.get(v, math.inf))
            self.rhs[u] = best
        if self.g.get(u, math.inf) != self.rhs.get(u, math.inf):
            self._queue(u)
        else:
            self.queued.pop(u, None)

    def _top(self):
        while self.heap:
            key, _, u = self.heap[0]
            if self.queued.get(u) == key:
                return key
            heapq.heappop(self.heap)
        return (math.inf, math.inf)

    def _compute(self):
        self.expanded = 0
        while True:
            top = self._top()
            gs = self.g.get(self.s, math.inf)
            rs = self.rhs.get(self.s, math.inf)
            if not (top < self._key(self.s) or rs != gs):
                return True
            if self.expanded >= MAX_EXPAND:
                return False
            key, _, u = heapq.heappop(self.heap)
            self.queued.pop(u, None)
            new = self._key(u)
            if key < new:
                self._queue(u)
                continue
            self.expanded += 1
            if self.g.get(u, math.inf) > self.rhs.get(u, math.inf):
                self.g[u] = self.rhs[u]
            else:
                self.g[u] = math.inf
                self._update(u)
            for di, dj, _ in _NEIGH:
                self._update((u[0] + di, u[1] + dj))

    def plan(self, blocked, start, goal):
        """Cell path start -> goal on ``blocked``, or None."""
        nx, ny = blocked.shape
        changed = None
        if self.goal == goal:
            changed = np.argwhere(blocked != self.blocked)
        if changed is None or len(changed) > self.REINIT:
            self._start_over(blocked, start, goal)
        else:
            self.km += _octile(self.last, start)
            self.last = self.s = start
            self.blocked = blocked.copy()
            seen = set()
            for ci, cj in changed:
                for di in range(-2, 3):
                    for dj in range(-2, 3):
                        u = (int(ci) + di, int(cj) + dj)
                        if 0 <= u[0] < nx and 0 <= u[1] < ny and u not in seen:
                            seen.add(u)
                            self._update(u)
        ok = self._compute()
        self.repair_expanded = self.expanded
        self.total_expanded += self.expanded
        if not ok or self.g.get(start, math.inf) == math.inf:
            self.goal = None              # partial or unreachable: rebuild
            return None
        # Only the first step of the greedy descent is guaranteed by D*
        # Lite, so the robot is walked to the goal virtually: after each
        # step the search is repaired for the new position (as the real
        # algorithm does), which is cheap when nothing changed.
        path, cur = [start], start
        while cur != goal and len(path) < nx * ny:
            best, nxt = math.inf, None
            for di, dj, _ in _NEIGH:
                v = (cur[0] + di, cur[1] + dj)
                c = _edge(blocked, cur, v)
                if c < math.inf and c + self.g.get(v, math.inf) < best:
                    best, nxt = c + self.g.get(v, math.inf), v
            if nxt is None:
                self.goal = None
                return None
            path.append(nxt)
            cur = nxt
            self.km += _octile(self.last, cur)
            self.last = self.s = cur
            ok = self._compute()
            self.total_expanded += self.expanded
            if not ok:
                self.goal = None
                return None
        return path


def _holonomic_distance(blocked, goal, start):
    """Dijkstra from ``goal`` until ``start`` is reached.

    Returns ({cell: distance in cells}, distance of start) or (None, None)
    if start cannot be reached. No expansion limit (the whole grid is about
    20 000 cells and this is quick). Cells not in the dict are at least as
    far as start.
    """
    dist = {goal: 0.0}
    done = set()
    heap = [(0.0, goal)]
    while heap:
        d, u = heapq.heappop(heap)
        if u in done:
            continue
        done.add(u)
        if u == start:
            return {c: dist[c] for c in done}, d
        for di, dj, _ in _NEIGH:
            v = (u[0] + di, u[1] + dj)
            c = _edge(blocked, u, v)
            if c < math.inf and d + c < dist.get(v, math.inf):
                dist[v] = d + c
                heapq.heappush(heap, (d + c, v))
    return None, None


def hybrid_astar(grid, blocked, start, yaw, goal, rmin=0.5, step=0.3,
                 n_head=24, tol=0.3):
    """Hybrid A*: forward arcs of length ``step`` with curvature -1/rmin, 0
    or +1/rmin from (x, y, yaw); states are merged per cell and heading bin.

    The robot can turn on the spot, so ``rmin`` is a smoothness setting and
    not a limit of the machine (TODO: Bryan, not measured). The heuristic is
    the cell distance to the goal around obstacles (a lower bound, and
    beyond the robot's own distance a lower bound too). Collisions: the
    robot is a point on the INFLATED grid, checked every 0.1 m of arc.
    Success: within ``tol`` of the goal with a free straight segment to it.
    """
    s_cell = grid.to_cell(*start)
    g_cell = grid.to_cell(*goal)
    hmap, d_start = _holonomic_distance(blocked, g_cell, s_cell)
    if hmap is None:
        return None
    cell = grid.cell

    def h(x, y):
        d = hmap.get(grid.to_cell(x, y), d_start) * cell
        return max(d, math.hypot(goal[0] - x, goal[1] - y))

    sector = 2.0 * math.pi / n_head

    def key(x, y, th):
        i, j = grid.to_cell(x, y)
        return i, j, int(round((th % (2 * math.pi)) / sector)) % n_head

    start_node = (start[0], start[1], yaw)
    k0 = key(*start_node)
    nodes = {k0: (start_node, None, [])}
    g = {k0: 0.0}
    heap = [(h(start[0], start[1]), 0, k0)]
    closed = set()
    count = 0
    kappas = (-1.0 / rmin, 0.0, 1.0 / rmin)
    while heap and len(closed) < MAX_EXPAND:
        _, _, k = heapq.heappop(heap)
        if k in closed:
            continue
        closed.add(k)
        (x, y, th), _par, _arc = nodes[k]
        if math.hypot(goal[0] - x, goal[1] - y) <= tol and \
                segment_free(grid, blocked, (x, y), goal):
            path = [goal]
            cur = k
            while cur is not None:
                path.append(nodes[cur][0][:2])
                path.extend(reversed(nodes[cur][2]))   # arc points, 0.1 m
                cur = nodes[cur][1]
            return path[::-1]
        for kap in kappas:
            if kap == 0.0:
                th1 = th
                x1, y1 = x + step * math.cos(th), y + step * math.sin(th)
            else:
                th1 = th + kap * step
                x1 = x + (math.sin(th1) - math.sin(th)) / kap
                y1 = y - (math.cos(th1) - math.cos(th)) / kap
            ok = True
            arc = []
            for f in (1.0 / 3.0, 2.0 / 3.0):
                th_f = th + kap * step * f
                if kap == 0.0:
                    px, py = x + step * f * math.cos(th), y + step * f * \
                        math.sin(th)
                else:
                    px = x + (math.sin(th_f) - math.sin(th)) / kap
                    py = y - (math.cos(th_f) - math.cos(th)) / kap
                i, j = grid.to_cell(px, py)
                if not grid.inside(i, j) or blocked[i, j]:
                    ok = False
                    break
                arc.append((px, py))
            i, j = grid.to_cell(x1, y1)
            if ok and (not grid.inside(i, j) or blocked[i, j]):
                ok = False
            if not ok:
                continue
            k1 = key(x1, y1, th1)
            if k1 in closed:
                continue
            cost = g[k] + step * (1.0 if kap == 0.0 else 1.2)
            if cost < g.get(k1, math.inf):
                g[k1] = cost
                nodes[k1] = ((x1, y1, th1), k, arc)
                count += 1
                heapq.heappush(heap, (cost + h(x1, y1), count, k1))
    return None


def segment_free(grid, blocked, a, b):
    """Is the straight segment a -> b free on the grid (sampled)."""
    d = math.hypot(b[0] - a[0], b[1] - a[1])
    n = max(1, int(d / (grid.cell * 0.5)))
    for k in range(n + 1):
        t = k / n
        i, j = grid.to_cell(a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))
        if not grid.inside(i, j) or blocked[i, j]:
            return False
    return True


def rrt_star(grid, blocked, start, goal, rng, n_iter=250, step=0.8,
             radius=1.6, goal_bias=0.15):
    """RRT* in the rectangle of the grid. Returns a path or None."""
    rng = rng if rng is not None else np.random.default_rng(0)
    lo = np.array([grid.x0, grid.y0])
    hi = lo + np.array([grid.nx, grid.ny]) * grid.cell
    nodes = [np.array(start, dtype=float)]
    parent = [-1]
    cost = [0.0]
    goal_arr = np.array(goal, dtype=float)
    best, best_cost = None, 1e18
    for _ in range(n_iter):
        sample = goal_arr if rng.random() < goal_bias else \
            lo + rng.random(2) * (hi - lo)
        arr = np.asarray(nodes)
        near = int(np.argmin(np.hypot(*(arr - sample).T)))
        vec = sample - nodes[near]
        d = float(np.hypot(*vec))
        if d < 1e-9:
            continue
        new = nodes[near] + vec * (min(step, d) / d)
        if not segment_free(grid, blocked, nodes[near], new):
            continue
        dist = np.hypot(*(arr - new).T)
        cand = [int(k) for k in np.nonzero(dist <= radius)[0]]
        best_p, best_c = near, cost[near] + float(np.hypot(*(new - nodes[near])))
        for k in cand:
            c = cost[k] + float(dist[k])
            if c < best_c and segment_free(grid, blocked, nodes[k], new):
                best_p, best_c = k, c
        nodes.append(new)
        parent.append(best_p)
        cost.append(best_c)
        idx = len(nodes) - 1
        for k in cand:
            c = best_c + float(dist[k])
            if c < cost[k] - 1e-9 and segment_free(grid, blocked, nodes[k],
                                                  new):
                parent[k], cost[k] = idx, c
        gd = float(np.hypot(*(new - goal_arr)))
        if gd <= step and segment_free(grid, blocked, new, goal_arr):
            total = best_c + gd
            if total < best_cost:
                best, best_cost = (idx, total), total
    if best is None:
        return None
    path = [tuple(goal_arr)]
    k = best[0]
    while k != -1:
        path.append(tuple(nodes[k]))
        k = parent[k]
    return path[::-1]


def path_length(path):
    """Length of a polyline in metres."""
    return float(sum(math.hypot(b[0] - a[0], b[1] - a[1])
                     for a, b in zip(path, path[1:])))


def densify(path, spacing=0.1):
    """Points every ``spacing`` m along the polyline (ends included)."""
    out = [tuple(path[0])]
    for a, b in zip(path, path[1:]):
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        n = max(1, int(math.ceil(d / spacing)))
        for k in range(1, n + 1):
            t = k / n
            out.append((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
    return out
