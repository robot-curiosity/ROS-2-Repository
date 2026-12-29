"""Morris screening and Sobol (Saltelli sampling, Jansen estimators).

Pure numpy and scipy; no ROS, no simulator. All points live in the unit
hypercube [0, 1]^k and ``factors.py`` maps them to real values.
"""
import numpy as np
from scipy.stats import qmc


def morris_design(k, r, seed, levels=4):
    """r Morris trajectories of k+1 points each.

    Returns (points (r*(k+1), k), order (r, k)) where ``order[t][j]`` is the
    factor changed at step j+1 of trajectory t. Every factor changes once per
    trajectory by delta = levels / (2 (levels - 1)) up or down (so the point
    stays on the grid).
    """
    rng = np.random.default_rng(seed)
    delta = levels / (2.0 * (levels - 1))
    grid = np.arange(levels) / (levels - 1.0)
    pts = np.zeros((r, k + 1, k))
    order = np.zeros((r, k), dtype=int)
    for t in range(r):
        x = grid[rng.integers(0, levels, k)]
        perm = rng.permutation(k)
        order[t] = perm
        pts[t, 0] = x
        for j, i in enumerate(perm):
            x = x.copy()
            x[i] += delta if x[i] + delta <= 1.0 + 1e-9 else -delta
            pts[t, j + 1] = x
    return pts.reshape(r * (k + 1), k), order


def signed_effects(points, y, k, r, order, levels=4):
    """Elementary effects divided by the signed step (so slope units)."""
    pts = np.asarray(points).reshape(r, k + 1, k)
    y = np.asarray(y, dtype=float).reshape(r, k + 1)
    ee = np.zeros((r, k))
    for t in range(r):
        for j, i in enumerate(order[t]):
            step = pts[t, j + 1, i] - pts[t, j, i]
            ee[t, i] = (y[t, j + 1] - y[t, j]) / step
    return ee


def morris_summary(ee):
    """mu, mu_star, sigma per factor from an (r, k) effects array."""
    mu = ee.mean(0)
    mu_star = np.abs(ee).mean(0)
    sigma = ee.std(0, ddof=1) if ee.shape[0] > 1 else np.zeros(ee.shape[1])
    return mu, mu_star, sigma


def saltelli_design(k, n, seed):
    """A, B and AB_i matrices for Sobol indices.

    Returns an array (n*(k+2), k): rows [0:n] are A, [n:2n] are B and then
    AB_0 .. AB_{k-1} (A with column i taken from B), n rows each.
    """
    sob = qmc.Sobol(d=2 * k, scramble=True, seed=seed)
    base = sob.random(n)
    a, b = base[:, :k], base[:, k:]
    blocks = [a, b]
    for i in range(k):
        ab = a.copy()
        ab[:, i] = b[:, i]
        blocks.append(ab)
    return np.vstack(blocks)


def sobol_indices(y, k, n, n_boot=500, seed=0):
    """First-order S1 and total-order ST with bootstrap 95 percent intervals.

    Estimators: Saltelli (2010) for S1, Jansen for ST. Returns a dict of
    arrays: s1, st and (k, 2) s1_ci, st_ci, plus var.
    """
    y = np.asarray(y, dtype=float)
    fa, fb = y[:n], y[n:2 * n]
    fab = [y[(2 + i) * n:(3 + i) * n] for i in range(k)]

    def est(idx):
        a, b = fa[idx], fb[idx]
        var = np.var(np.concatenate([a, b]), ddof=1)
        s1 = np.zeros(k)
        st = np.zeros(k)
        if var <= 0:
            return s1, st, var
        for i in range(k):
            ab = fab[i][idx]
            s1[i] = np.mean(b * (ab - a)) / var
            st[i] = 0.5 * np.mean((a - ab) ** 2) / var
        return s1, st, var

    s1, st, var = est(np.arange(n))
    rng = np.random.default_rng(seed)
    b1, bt = [], []
    for _ in range(n_boot):
        s, t, _v = est(rng.integers(0, n, n))
        b1.append(s)
        bt.append(t)
    q = lambda arr: np.percentile(np.array(arr), [2.5, 97.5], axis=0).T  # noqa
    return {'s1': s1, 'st': st, 's1_ci': q(b1), 'st_ci': q(bt), 'var': var}
