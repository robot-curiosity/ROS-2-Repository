"""R17: local avoidance planners for the 8 slow sonars (SIM ONLY, pure numpy).

Everything here works in the robot frame (x forward, y left, metres) on a
small set of obstacle POINTS, one per sonar echo, made by ``SonarMap``. A
planner gets the twist the behavior wants (``goal_v``, ``goal_w``, from dev's
search or approach) and the points, and returns the twist to drive. Planners:

* ``filter``   no steering at all: the wanted twist, stopped by the swept-body
               check every planner shares (the control row);
* ``potfield`` artificial potential field (attraction along the wanted heading,
               repulsion from every point);
* ``vfh``      a simplified VFH+: polar histogram of blocked directions, the
               free direction nearest the wanted one;
* ``dwa``      dynamic window: arcs scored on closeness to the wanted twist
               and clearance, only those that stay clear;
* ``pursuit``  follow the wanted arc and brake in time to stop before the
               first point on it (pure pursuit is a path tracker, not an
               avoider; this is its brake-and-turn-away form);
* ``mppi``     sampling-based model predictive path integral control.

The body is the sim's rectangle (``world.HALF_LENGTH``/``HALF_WIDTH``, CAD,
not measured). Rollouts assume the commanded twist is what happens; the sim's
turning loss and wheel lag are NOT in the planners' model (so are
unmodelled error, as on the real robot).
"""
import math
from collections import namedtuple

import numpy as np

from nav_bench import interface as itf
from nav_bench.sim import SONAR_POSE
from nav_bench.world import HALF_LENGTH, HALF_WIDTH, wrap

NO_ECHO = 3.5        # m, a reading at or above this means nothing was heard
MAX_USE = 1.6        # m, points farther than this from the base are ignored
FAR_SDF = 0.9        # m, nothing this close: the wanted twist passes through
MAX_POINTS = 48
STALE_KEEP_S = 2.0   # newest echo of a sensor is kept this long at least
CONE_DEG = 15.0      # a free reading clears older points inside this cone

PLANNERS = ('filter', 'potfield', 'vfh', 'dwa', 'pursuit', 'mppi')
Ctx = namedtuple('Ctx', 'goal_v goal_w pts c0 thr rng')


class SonarMap:
    """Obstacle points from sonar echoes, kept in the odometry frame.

    ``memory_s`` = how long an echo is remembered. 0 keeps only the newest
    echo of each sensor (for at most ``STALE_KEEP_S``); a longer memory fills
    the gap between visits of a slow, one-at-a-time sonar array.
    """

    def __init__(self, memory_s=0.0, keep_s=STALE_KEEP_S):
        """Create an empty map; the newest echo of a sensor is kept
        ``keep_s`` (dev's ``sonar_stale_timeout``) even with no memory."""
        self.memory_s = float(memory_s)
        self.keep_s = float(keep_s)
        self.hist = {n: [] for n in itf.SONAR_NAMES}
        self.last_stamp = {}

    def update(self, obs):
        """Add the echoes that arrived since the last call."""
        x, y, yaw = obs.odom
        c, s = math.cos(yaw), math.sin(yaw)
        for name in itf.SONAR_NAMES:
            stamp = obs.sonar_stamp.get(name)
            rng = obs.sonar.get(name)
            if stamp is None or rng is None or not math.isfinite(rng):
                continue
            if self.last_stamp.get(name) == stamp:
                continue
            self.last_stamp[name] = stamp
            sx, sy, sh = SONAR_POSE[name]
            ox, oy = x + c * sx - s * sy, y + s * sx + c * sy
            head = yaw + sh
            if rng >= NO_ECHO:
                self._clear(name, ox, oy, head)
            else:
                self.hist[name].append(
                    (stamp, ox + rng * math.cos(head),
                     oy + rng * math.sin(head)))
        for name, h in self.hist.items():
            keep = [e for e in h if obs.t - e[0] <= self.memory_s]
            if h and not keep and obs.t - h[-1][0] <= self.keep_s:
                keep = [h[-1]]
            self.hist[name] = keep[-6:]

    def _clear(self, name, ox, oy, head):
        """A free reading removes this sensor's older points in its cone."""
        cone = math.radians(CONE_DEG)
        keep = []
        for e in self.hist[name]:
            bearing = math.atan2(e[2] - oy, e[1] - ox)
            if abs(wrap(bearing - head)) > cone:
                keep.append(e)
        self.hist[name] = keep

    def points_base(self, odom):
        """(N, 2) points in the base frame, nearest first (N <= MAX_POINTS)."""
        x, y, yaw = odom
        pts = [(e[1], e[2]) for h in self.hist.values() for e in h]
        if not pts:
            return np.zeros((0, 2))
        arr = np.asarray(pts, dtype=float)
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = arr[:, 0] - x, arr[:, 1] - y
        base = np.stack([c * dx + s * dy, -s * dx + c * dy], 1)
        near = (np.abs(base[:, 0]) < MAX_USE) & (np.abs(base[:, 1]) < MAX_USE)
        base = base[near]
        order = np.argsort(np.hypot(base[:, 0], base[:, 1]))
        return base[order[:MAX_POINTS]]


def body_sdf(px, py):
    """Signed distance from points (robot frame) to the body rectangle."""
    dx = np.abs(px) - HALF_LENGTH
    dy = np.abs(py) - HALF_WIDTH
    outside = np.hypot(np.maximum(dx, 0.0), np.maximum(dy, 0.0))
    inside = np.minimum(np.maximum(dx, dy), 0.0)
    return outside + inside


def start_clearance(pts):
    """Smallest body-to-point gap now (inf with no points)."""
    if len(pts) == 0:
        return math.inf
    return float(np.min(body_sdf(pts[:, 0], pts[:, 1])))


def simulate(v, w, dt):
    """Unicycle poses (x, y, theta), each (K, H), for twists (K,) or (K, H)."""
    v = np.asarray(v, dtype=float)
    w = np.asarray(w, dtype=float)
    if v.ndim == 1:
        v, w = v[:, None], w[:, None]
    v, w = np.broadcast_arrays(v, w)
    th = np.cumsum(w * dt, axis=1)
    mid = th - w * dt / 2.0
    x = np.cumsum(v * np.cos(mid) * dt, axis=1)
    y = np.cumsum(v * np.sin(mid) * dt, axis=1)
    return x, y, th


def rollout_sdf(pts, x, y, th):
    """Smallest body-to-point gap at every step: (K, H)."""
    if len(pts) == 0:
        return np.full(x.shape, math.inf)
    dx = pts[:, 0][None, None, :] - x[..., None]
    dy = pts[:, 1][None, None, :] - y[..., None]
    c, s = np.cos(th)[..., None], np.sin(th)[..., None]
    return body_sdf(c * dx + s * dy, -s * dx + c * dy).min(axis=2)


def threshold(c0, margin):
    """Smallest allowed gap: ``margin``, or the present gap if already less
    (so a robot too close to something may only keep or widen the gap)."""
    return min(margin, c0 - 0.003)


def make_ok(pts, thr, horizon=0.9, dt=0.15):
    """Return ``f(v, w) -> bool``: does the swept body keep every gap >= thr."""
    n = max(1, int(round(horizon / dt)))

    def f(v, w):
        x, y, th = _arc(v, w, n, dt)
        return bool(np.all(rollout_sdf(pts, x, y, th) >= thr))
    return f


def _arc(v, w, n, dt):
    """One constant-twist arc of n steps as (1, n) arrays."""
    vv = np.full((1, n), float(v))
    ww = np.full((1, n), float(w))
    return simulate(vv, ww, dt)


def swept_filter(pts, v, w, thr):
    """The shared last check: the twist, or a slower or turn-only one, or 0."""
    ok = make_ok(pts, thr)
    for cand in ((v, w), (0.5 * v, w), (0.0, w), (0.0, 0.5 * w)):
        if ok(*cand):
            return cand
    return 0.0, 0.0


# -- planners ---------------------------------------------------------------

def plan_filter(ctx, **kw):
    """The wanted twist, unchanged (the shared filter does the rest)."""
    return ctx.goal_v, ctx.goal_w


def plan_potfield(ctx, k_rep=0.01, rho0=0.5, body_r=0.28, **kw):
    """Potential field: the wanted heading pulls, every point pushes."""
    vg, wg = ctx.goal_v, ctx.goal_w
    if vg < 0.02:
        return vg, wg            # a turn in place: the filter decides
    heading = max(-math.pi / 2, min(math.pi / 2, wg / 1.5))
    attract = np.array([vg * math.cos(heading), vg * math.sin(heading)])
    pts = ctx.pts
    rep = np.zeros(2)
    if len(pts):
        d = np.hypot(pts[:, 0], pts[:, 1])
        rho = np.maximum(d - body_r, 0.03)
        act = rho < rho0
        if np.any(act):
            mag = k_rep * (1.0 / rho[act] - 1.0 / rho0) / rho[act] ** 2
            away = -pts[act] / d[act][:, None]
            rep = np.sum(away * mag[:, None], axis=0)
            norm = float(np.hypot(*rep))
            if norm > 1.0:
                rep *= 1.0 / norm
    u = attract + rep
    speed = float(np.hypot(*u))
    if speed < 0.01:
        return 0.0, 0.0
    err = math.atan2(u[1], u[0])
    v = min(vg, speed) * max(0.0, math.cos(err))
    if abs(err) > 1.2:
        v = 0.0
    return v, max(-0.8, min(0.8, 1.5 * err))


def plan_vfh(ctx, enlarge=0.45, d_max=1.2, **kw):
    """Simplified VFH+: block directions hidden by enlarged points."""
    vg, wg = ctx.goal_v, ctx.goal_w
    nsec = 72
    centers = (np.arange(nsec) + 0.5) * 2 * math.pi / nsec - math.pi
    blocked = np.zeros(nsec, dtype=bool)
    pts = ctx.pts
    dmin = np.full(nsec, d_max)
    for px, py in pts:
        d = math.hypot(px, py)
        if d > d_max:
            continue
        gamma = math.pi / 2 if d <= enlarge else math.asin(enlarge / d)
        diff = np.abs(np.angle(np.exp(1j * (centers - math.atan2(py, px)))))
        hit = diff <= gamma
        blocked |= hit
        dmin[hit] = np.minimum(dmin[hit], d)
    if vg < 0.02:
        want = math.copysign(0.6, wg) if wg else 0.0
    else:
        want = max(-math.pi / 2, min(math.pi / 2, wg / 1.5))
    free = np.nonzero(~blocked)[0]
    if len(free) == 0:
        return 0.0, 0.0
    ang = centers[free]
    cost = (np.abs(np.angle(np.exp(1j * (ang - want))))
            + 0.3 * np.abs(ang))
    sec = float(ang[int(np.argmin(cost))])
    if vg < 0.02:
        if abs(sec) < 0.1:
            return 0.0, wg
        return 0.0, math.copysign(max(abs(wg), 0.3), sec)
    near = dmin[np.abs(np.angle(np.exp(1j * (centers - sec)))) < 0.5]
    clear = float(np.min(near)) if len(near) else d_max
    slow = max(0.0, min(1.0, (clear - enlarge) / 0.6))
    v = vg * max(0.0, math.cos(sec)) * max(slow, 0.3 if clear > enlarge else 0.0)
    return v, max(-0.8, min(0.8, 1.5 * sec))


def plan_pursuit(ctx, brake=0.4, **kw):
    """Follow the wanted arc; brake so that it stops before the first point."""
    vg, wg = ctx.goal_v, ctx.goal_w
    if vg < 0.02:
        return vg, wg
    n, dt = 15, 0.1
    vv = np.full((1, n), vg)
    ww = np.full((1, n), wg)
    x, y, th = simulate(vv, ww, dt)
    gap = rollout_sdf(ctx.pts, x, y, th)[0]
    bad = np.nonzero(gap < ctx.thr + 0.05)[0]
    if len(bad) == 0:
        return vg, wg
    free_len = float(bad[0]) * vg * dt
    v = min(vg, math.sqrt(2.0 * brake * free_len))
    if v >= 0.03:
        return v, wg
    # Stopped: turn away from the side the nearest point is on, like dev.
    ahead = ctx.pts[ctx.pts[:, 0] > 0.0]
    side = float(ahead[np.argmin(np.hypot(ahead[:, 0], ahead[:, 1])), 1]) \
        if len(ahead) else 0.0
    return 0.0, (-0.6 if side > 0 else 0.6)


def plan_dwa(ctx, w_clear=0.5, horizon=1.5, dt=0.15, **kw):
    """Dynamic window: the clear arc closest to the wanted twist."""
    vg, wg = ctx.goal_v, ctx.goal_w
    vs = max(vg, 0.0) * np.array([0.0, 0.25, 0.5, 0.75, 1.0])
    ws = np.unique(np.concatenate([np.linspace(-1.0, 1.0, 13), [wg]]))
    vv, ww = np.meshgrid(vs, ws, indexing='ij')
    vv, ww = vv.ravel(), ww.ravel()
    n = int(round(horizon / dt))
    x, y, th = simulate(np.repeat(vv[:, None], n, 1),
                        np.repeat(ww[:, None], n, 1), dt)
    gap = rollout_sdf(ctx.pts, x, y, th).min(axis=1)
    ok = gap >= ctx.thr
    if not np.any(ok):
        return 0.0, 0.0
    cost = (np.abs(vv - vg) / 0.2 + 0.5 * np.abs(ww - wg)
            + w_clear * (1.0 - np.minimum(gap, 0.5) / 0.5))
    cost[~ok] = np.inf
    k = int(np.argmin(cost))
    return float(vv[k]), float(ww[k])


class Mppi:
    """Sampling MPC (model predictive path integral); keeps its last plan."""

    def __init__(self, samples=96, horizon=10, dt=0.15, lam=1.0, margin_w=1.0):
        """``lam`` is the temperature, ``margin_w`` the clearance weight."""
        self.k, self.h, self.dt = samples, horizon, dt
        self.lam, self.margin_w = lam, margin_w
        self.u = None

    def __call__(self, ctx, **kw):
        """Return the first twist of the cost-weighted average sequence."""
        vg, wg = ctx.goal_v, ctx.goal_w
        h, k = self.h, self.k
        if self.u is None:
            self.u = np.tile([vg, wg], (h, 1))
        else:
            self.u = np.vstack([self.u[1:], [vg, wg]])
        v_hi = max(vg, 0.05)
        noise = ctx.rng.standard_normal((k, h, 2))
        # Half of the samples run the plan at a random fraction of its speed,
        # so that braking is among the options (noise alone rarely finds it).
        scale = np.ones((k, 1))
        scale[k // 2:] = ctx.rng.uniform(0.0, 1.1, (k - k // 2, 1))
        v = np.clip(self.u[None, :, 0] * scale + 0.08 * noise[..., 0],
                    0.0, v_hi)
        w = np.clip(self.u[None, :, 1] + 0.5 * noise[..., 1], -1.0, 1.0)
        v[0], w[0] = vg, wg                      # the wanted twist itself
        x, y, th = simulate(v, w, self.dt)
        gap = rollout_sdf(ctx.pts, x, y, th)
        viol = (gap < ctx.thr).sum(axis=1)
        pen = np.maximum(0.0, 0.4 - np.minimum(gap, 0.4)) / 0.4
        cost = (((v - vg) / 0.2) ** 2 + 0.5 * (w - wg) ** 2).sum(axis=1) \
            + self.margin_w * (pen ** 2).sum(axis=1) + 100.0 * viol
        if float(cost.min()) >= 100.0 and viol.min() > 0:
            self.u = None
            return 0.0, 0.0
        wts = np.exp(-(cost - cost.min()) / (self.lam * max(1.0, h)))
        wts /= wts.sum()
        self.u = np.stack([(wts[:, None] * v).sum(0),
                           (wts[:, None] * w).sum(0)], 1)
        return float(self.u[0, 0]), float(self.u[0, 1])


def make_planner(name, **options):
    """Return ``plan(ctx)`` for a planner name and its options."""
    if name == 'filter':
        return plan_filter
    if name == 'potfield':
        return lambda ctx: plan_potfield(ctx, **options)
    if name == 'vfh':
        return lambda ctx: plan_vfh(ctx, **options)
    if name == 'dwa':
        return lambda ctx: plan_dwa(ctx, **options)
    if name == 'pursuit':
        return lambda ctx: plan_pursuit(ctx, **options)
    if name == 'mppi':
        return Mppi(**options)
    raise ValueError('unknown planner %r' % name)
