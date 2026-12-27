"""Time profiles and joint paths for R8 (pure numpy/scipy, no MuJoCo, SIM ONLY).

A trajectory is a joint path q(u), u in [0, 1], run with a time scaling
s(tau), tau = t / T. Two scalings are compared:

* ``stepped``: s = tau. Constant speed, instant start and stop. This is what
  dev's ``arm_safety`` / the R4 mover do (constant ``move_speed`` deg/s on
  the joint that travels furthest).
* ``minjerk``: s = 10 tau^3 - 15 tau^4 + 6 tau^5. Zero speed and zero
  acceleration at both ends.

For a fair comparison every method gets the SAME peak joint speed limit
(``vmax``, dev's 30 deg/s): the duration is the shortest one at which no joint
exceeds it. A minimum-jerk profile peaks at 1.875 times its mean speed, so it
needs 1.875 times as long as the stepped one for the same limit.
"""
import numpy as np
from scipy.interpolate import CubicSpline

PEAK_FACTOR = {'stepped': 1.0, 'minjerk': 1.875}
DT = 0.02          # sample period (s), the R4 mover's STEP_S


def scale(profile, tau):
    """Time scaling s(tau) for tau in [0, 1]."""
    tau = np.clip(np.asarray(tau, float), 0.0, 1.0)
    if profile == 'stepped':
        return tau
    if profile == 'minjerk':
        return 10 * tau ** 3 - 15 * tau ** 4 + 6 * tau ** 5
    raise ValueError('unknown profile %r' % profile)


def path_function(waypoints):
    """q(u) through the waypoints (rows, any number of joints).

    Two waypoints: a straight line in joint space. More: a natural cubic
    spline over the cumulative joint-space distance (C2, can overshoot a
    little between waypoints, so callers re-check limits and collisions).
    """
    w = np.asarray(waypoints, float)
    if len(w) < 2:
        raise ValueError('need at least two waypoints')
    seg = np.linalg.norm(np.diff(w, axis=0), axis=1)
    keep = np.concatenate([[True], seg > 1e-9])    # drop repeated points
    w = w[keep]
    if len(w) == 1:
        return lambda u: np.tile(w[0], (np.size(u), 1))
    cum = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(w, axis=0), axis=1))])
    u_knots = cum / cum[-1]
    if len(w) == 2:
        return lambda u: w[0] + np.outer(np.asarray(u, float), w[1] - w[0])
    spl = CubicSpline(u_knots, w, bc_type='natural')
    return lambda u: spl(np.asarray(u, float))


def sample(waypoints, profile, vmax_deg_s, dt=DT):
    """Trajectory arrays (t, q, qd, qdd, qddd), joint units degrees.

    The duration is the smallest that keeps every joint at or below
    ``vmax_deg_s``, found from the dense unit-time speed. Derivatives are
    finite differences at ``dt`` (so a stepped start shows as one large
    acceleration sample; that is the point of the comparison).
    """
    f = path_function(waypoints)
    dense = np.linspace(0.0, 1.0, 2001)
    qd1 = np.gradient(f(scale(profile, dense)), dense, axis=0)   # speed at T = 1
    peak1 = float(np.max(np.abs(qd1))) if len(dense) else 0.0
    if peak1 < 1e-9:
        t = np.array([0.0])
        q = f(np.array([0.0]))
        z = np.zeros_like(q)
        return t, q, z, z, z
    duration = peak1 / vmax_deg_s
    n = max(2, int(np.ceil(duration / dt)) + 1)
    t = np.linspace(0.0, duration, n)
    q = f(scale(profile, t / duration))
    # the arm is at rest before and after: pad one sample each side, so a
    # stepped start or stop shows up as the velocity jump it is
    qp = np.vstack([q[:1], q, q[-1:]])
    tp = np.concatenate([[-dt], t, [t[-1] + dt]])
    qdp = np.gradient(qp, tp, axis=0)
    qddp = np.gradient(qdp, tp, axis=0)
    qdddp = np.gradient(qddp, tp, axis=0)
    qd, qdd, qddd = qdp[1:-1], qddp[1:-1], qdddp[1:-1]
    return t, q, qd, qdd, qddd


def smoothness(t, qd, qdd, qddd):
    """Peak speed (deg/s), acceleration (deg/s^2), jerk (deg/s^3), duration (s)."""
    return {'duration_s': float(t[-1]),
            'peak_speed': float(np.max(np.abs(qd))),
            'peak_acc': float(np.max(np.abs(qdd))),
            'peak_jerk': float(np.max(np.abs(qddd)))}


def shortcut(path, free, rng, tries=60):
    """Randomly replace stretches of a joint path by straight segments.

    ``free(qa, qb)`` is True when the straight segment qa -> qb is
    collision-free. Returns a shorter or equal list of waypoints.
    """
    p = [np.asarray(q, float) for q in path]
    for _ in range(tries):
        if len(p) < 3:
            break
        i, j = sorted(rng.choice(len(p), size=2, replace=False))
        if j - i < 2:
            continue
        if free(p[i], p[j]):
            p = p[:i + 1] + p[j:]
    return p
