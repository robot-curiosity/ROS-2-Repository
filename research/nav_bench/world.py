"""2D world geometry and the scenario generator (nav_bench v1, sim only).

World frame: x right, y up, arena is [0, width] x [0, height]. Obstacles are
circles (poles, planters) and axis-aligned boxes (benches, walls). The arena
boundary is an extra wall. All sizes are made-up but plausible yard values;
none of them is measured at a real field.
"""
import math
from dataclasses import dataclass, field

import numpy as np

LAYOUTS = ('open_yard', 'yard_obstacles', 'walls_corners', 'corridor')
LITTER = ('sparse', 'dense', 'clustered')

# Robot body, from CAD V16-18 per STATE.md (wheelbase 0.335, track 0.481,
# wheel radius 0.045 per docs/ROBOT_GEOMETRY.md) plus a tyre margin. Approximate, not measured.
HALF_LENGTH = 0.25
HALF_WIDTH = 0.28

# Seeds. Tune on TUNE only; report on TEST, run once (research/README.md).
TUNE_SEEDS = tuple(range(1000, 1010))
TEST_SEEDS = tuple(range(2000, 2010))


def wrap(a):
    """Wrap an angle to [-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


@dataclass
class World:
    """Arena, obstacles, litter and the robot's start pose."""

    layout: str
    litter: str
    seed: int
    width: float
    height: float
    circles: np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))
    boxes: np.ndarray = field(default_factory=lambda: np.zeros((0, 4)))
    items: np.ndarray = field(default_factory=lambda: np.zeros((0, 2)))
    start: tuple = (0.0, 0.0, 0.0)
    # True: the arena edge is a wall. False: an open field whose edge is
    # only a marked line (the robot can leave it; ``time_outside_s``).
    walled: bool = True

    def signed_distance(self, pts):
        """Distance from points (N, 2) to the nearest obstacle or wall.

        Negative inside an obstacle or outside the arena.
        """
        pts = np.asarray(pts, dtype=float).reshape(-1, 2)
        x, y = pts[:, 0], pts[:, 1]
        if self.walled:
            best = np.minimum(np.minimum(x, self.width - x),
                              np.minimum(y, self.height - y))
        else:
            best = np.full(len(x), np.inf)
        for cx, cy, r in self.circles:
            best = np.minimum(best, np.hypot(x - cx, y - cy) - r)
        for cx, cy, hx, hy in self.boxes:
            qx, qy = np.abs(x - cx) - hx, np.abs(y - cy) - hy
            outside = np.hypot(np.maximum(qx, 0.0), np.maximum(qy, 0.0))
            inside = np.minimum(np.maximum(qx, qy), 0.0)
            best = np.minimum(best, outside + inside)
        return best

    def raycast(self, ox, oy, angles, max_range):
        """First hit of rays from (ox, oy). Returns (dist, cos_incidence).

        dist is max_range where nothing is hit. cos_incidence is the cosine of
        the angle between the ray and the surface normal (1 = head on).
        """
        angles = np.asarray(angles, dtype=float)
        dx, dy = np.cos(angles), np.sin(angles)
        n = len(angles)
        dist = np.full(n, float(max_range))
        cosi = np.ones(n)

        def take(t, nx, ny, mask):
            ok = mask & (t > 0.0) & (t < dist)
            if np.any(ok):
                dist[ok] = t[ok]
                cosi[ok] = np.abs(dx[ok] * nx[ok] + dy[ok] * ny[ok]) \
                    if hasattr(nx, '__len__') else \
                    np.abs(dx[ok] * nx + dy[ok] * ny)

        with np.errstate(divide='ignore', invalid='ignore'):
            # Arena boundary: four half planes.
            if self.walled:
                for wall, nx, ny in ((0.0, 1.0, 0.0), (self.width, -1.0, 0.0)):
                    t = (wall - ox) / dx
                    take(t, nx, ny, np.abs(dx) > 1e-9)
                for wall, nx, ny in ((0.0, 0.0, 1.0), (self.height, 0.0, -1.0)):
                    t = (wall - oy) / dy
                    take(t, nx, ny, np.abs(dy) > 1e-9)
            for cx, cy, r in self.circles:
                fx, fy = ox - cx, oy - cy
                b = fx * dx + fy * dy
                c = fx * fx + fy * fy - r * r
                disc = b * b - c
                ok = disc >= 0.0
                t = -b - np.sqrt(np.where(ok, disc, 0.0))
                px, py = ox + t * dx - cx, oy + t * dy - cy
                norm = np.maximum(np.hypot(px, py), 1e-9)
                take(t, px / norm, py / norm, ok)
            for cx, cy, hx, hy in self.boxes:
                t1x, t2x = (cx - hx - ox) / dx, (cx + hx - ox) / dx
                t1y, t2y = (cy - hy - oy) / dy, (cy + hy - oy) / dy
                tx_in, tx_out = np.minimum(t1x, t2x), np.maximum(t1x, t2x)
                ty_in, ty_out = np.minimum(t1y, t2y), np.maximum(t1y, t2y)
                par_x = np.abs(dx) < 1e-9
                par_y = np.abs(dy) < 1e-9
                inside_x = abs(ox - cx) <= hx
                inside_y = abs(oy - cy) <= hy
                tx_in = np.where(par_x, -np.inf if inside_x else np.inf, tx_in)
                tx_out = np.where(par_x, np.inf if inside_x else -np.inf,
                                  tx_out)
                ty_in = np.where(par_y, -np.inf if inside_y else np.inf, ty_in)
                ty_out = np.where(par_y, np.inf if inside_y else -np.inf,
                                  ty_out)
                t_in = np.maximum(tx_in, ty_in)
                t_out = np.minimum(tx_out, ty_out)
                ok = (t_out >= t_in) & (t_out > 0.0)
                x_face = tx_in >= ty_in
                nx = np.where(x_face, 1.0, 0.0)
                ny = np.where(x_face, 0.0, 1.0)
                take(t_in, nx, ny, ok)
        return dist, cosi


def robot_outline(pose, step=0.08):
    """Sample points around the robot rectangle at ``pose`` (x, y, yaw)."""
    xs = np.linspace(-HALF_LENGTH, HALF_LENGTH,
                     int(math.ceil(2 * HALF_LENGTH / step)) + 1)
    ys = np.linspace(-HALF_WIDTH, HALF_WIDTH,
                     int(math.ceil(2 * HALF_WIDTH / step)) + 1)
    pts = [np.stack([xs, np.full_like(xs, -HALF_WIDTH)], 1),
           np.stack([xs, np.full_like(xs, HALF_WIDTH)], 1),
           np.stack([np.full_like(ys, -HALF_LENGTH), ys], 1),
           np.stack([np.full_like(ys, HALF_LENGTH), ys], 1)]
    local = np.concatenate(pts)
    c, s = math.cos(pose[2]), math.sin(pose[2])
    x = pose[0] + c * local[:, 0] - s * local[:, 1]
    y = pose[1] + s * local[:, 0] + c * local[:, 1]
    return np.stack([x, y], 1)


def clearance(world, pose):
    """Gap between the robot body and the nearest obstacle (negative = hit)."""
    return float(np.min(world.signed_distance(robot_outline(pose))))


def resolve_contact(world, pose, iters=6, max_push=0.05):
    """Push a penetrating pose out along the obstacle normal (sliding).

    Returns (pose, ok). ok is False if the pose could not be freed within
    ``max_push`` metres, in which case the caller should reject the move.
    """
    pose = np.array(pose, dtype=float)
    start = pose[:2].copy()
    eps = 1e-3
    for _ in range(iters):
        pts = robot_outline(pose)
        d = world.signed_distance(pts)
        k = int(np.argmin(d))
        if d[k] >= 0.0:
            return pose, True
        p = pts[k]
        gx = world.signed_distance([p + (eps, 0.0)])[0] \
            - world.signed_distance([p - (eps, 0.0)])[0]
        gy = world.signed_distance([p + (0.0, eps)])[0] \
            - world.signed_distance([p - (0.0, eps)])[0]
        norm = math.hypot(gx, gy)
        if norm < 1e-9:
            return pose, False
        pose[0] += gx / norm * (-d[k] + 1e-4)
        pose[1] += gy / norm * (-d[k] + 1e-4)
        if math.hypot(*(pose[:2] - start)) > max_push:
            return pose, False
    return pose, clearance(world, pose) >= -1e-6


def _free(world, pt, margin):
    return float(world.signed_distance([pt])[0]) >= margin


def _place_obstacles(world, rng, start, n_benches, n_poles, n_planters,
                     min_start_gap=0.9):
    circles, boxes = [], []
    for kind, count in (('bench', n_benches), ('pole', n_poles),
                        ('planter', n_planters)):
        placed = 0
        tries = 0
        while placed < count and tries < 500:
            tries += 1
            x = rng.uniform(0.8, world.width - 0.8)
            y = rng.uniform(0.8, world.height - 0.8)
            if math.hypot(x - start[0], y - start[1]) < min_start_gap + 0.6:
                continue
            if kind == 'bench':
                hx, hy = (0.6, 0.22) if rng.random() < 0.5 else (0.22, 0.6)
                boxes.append((x, y, hx, hy))
            else:
                circles.append((x, y, 0.08 if kind == 'pole' else 0.35))
            placed += 1
    world.circles = np.array(circles, dtype=float).reshape(-1, 3)
    world.boxes = np.array(boxes, dtype=float).reshape(-1, 4)


def _wall_segments(world, rng, start):
    """Interior wall segments (thin boxes) that make L and U corners."""
    boxes = []
    w, h = world.width, world.height
    n = int(rng.integers(2, 4))
    for _ in range(n):
        horizontal = rng.random() < 0.5
        length = rng.uniform(2.0, 3.5)
        x = rng.uniform(1.5, w - 1.5)
        y = rng.uniform(1.5, h - 1.5)
        hx, hy = (length / 2, 0.075) if horizontal else (0.075, length / 2)
        if abs(x - start[0]) < hx + 1.0 and abs(y - start[1]) < hy + 1.0:
            continue
        boxes.append((x, y, hx, hy))
        # A short return wall makes the segment an L corner.
        if rng.random() < 0.7:
            side = 1.0 if rng.random() < 0.5 else -1.0
            off = 0.6 if rng.random() < 0.5 else -0.6
            if horizontal:
                bx, by, bhx, bhy = x + side * (hx - 0.075), y + off, 0.075, 0.6
            else:
                bx, by, bhx, bhy = x + off, y + side * (hy - 0.075), 0.6, 0.075
            if abs(bx - start[0]) > bhx + 1.0 or abs(by - start[1]) > bhy + 1.0:
                boxes.append((bx, by, bhx, bhy))
    world.boxes = np.array(boxes, dtype=float).reshape(-1, 4)


def _litter(world, rng, kind, start):
    counts = {'sparse': 6, 'dense': 20}
    pts = []

    def ok(p):
        return (_free(world, p, 0.35)
                and math.hypot(p[0] - start[0], p[1] - start[1]) > 0.8
                and all(math.hypot(p[0] - q[0], p[1] - q[1]) > 0.25
                        for q in pts))

    if kind in counts:
        tries = 0
        while len(pts) < counts[kind] and tries < 5000:
            tries += 1
            p = (rng.uniform(0.35, world.width - 0.35),
                 rng.uniform(0.35, world.height - 0.35))
            if ok(p):
                pts.append(p)
    else:
        for _ in range(3):
            for _try in range(200):
                c = (rng.uniform(1.0, world.width - 1.0),
                     rng.uniform(1.0, world.height - 1.0))
                if ok(c):
                    break
            want = int(rng.integers(4, 7))
            made, tries = 0, 0
            while made < want and tries < 500:
                tries += 1
                p = (c[0] + rng.normal(0.0, 0.4), c[1] + rng.normal(0.0, 0.4))
                if 0.35 <= p[0] <= world.width - 0.35 \
                        and 0.35 <= p[1] <= world.height - 0.35 and ok(p):
                    pts.append(p)
                    made += 1
    world.items = np.array(pts, dtype=float).reshape(-1, 2)


def make_world(layout, litter, seed):
    """Build one scenario. Same (layout, litter, seed) gives the same world."""
    if layout not in LAYOUTS or litter not in LITTER:
        raise ValueError('unknown layout or litter: %r %r' % (layout, litter))
    rng = np.random.default_rng([int(seed), LAYOUTS.index(layout),
                                 LITTER.index(litter)])
    if layout == 'corridor':
        world = World(layout, litter, seed, width=14.0, height=2.4)
        x = rng.uniform(5.0, 9.0)
        yaw = 0.0 if rng.random() < 0.5 else math.pi
        start = (x, 1.2, yaw)
    else:
        world = World(layout, litter, seed, width=8.0, height=8.0,
                      walled=layout == 'walls_corners')
        start = (4.0 + rng.uniform(-0.5, 0.5), 4.0 + rng.uniform(-0.5, 0.5),
                 float(rng.integers(0, 4)) * math.pi / 2.0 - math.pi)
        if layout == 'yard_obstacles':
            _place_obstacles(world, rng, start, 6, 5, 4)
        elif layout == 'walls_corners':
            _wall_segments(world, rng, start)
    world.start = (float(start[0]), float(start[1]), wrap(float(start[2])))
    _litter(world, rng, litter, world.start)
    return world


def to_odom(world, x, y):
    """World point -> odom frame (origin at the start pose, x along heading)."""
    sx, sy, sth = world.start
    c, s = math.cos(sth), math.sin(sth)
    dx, dy = x - sx, y - sy
    return c * dx + s * dy, -s * dx + c * dy


def search_area_odom(world):
    """The arena rectangle in the odom frame: (xmin, xmax, ymin, ymax)."""
    corners = [to_odom(world, x, y) for x in (0.0, world.width)
               for y in (0.0, world.height)]
    xs, ys = [c[0] for c in corners], [c[1] for c in corners]
    return min(xs), max(xs), min(ys), max(ys)
