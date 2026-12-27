"""Choosing the grasp family from what the detector gives (R7, SIM ONLY).

The detector reports a class and a box. This module turns that into a context
vector (class one-hot plus the log of the footprint's short side, long side and
height, with a multiplicative measurement noise) and offers four ways to pick
one of the scripted grasp families (``scripted.FAMILIES``) from it:

* ``Fixed``: always the same family (the baselines),
* ``LookupTable``: per class, the family with the best TUNE success rate,
* ``LogisticSelector``: one ridge logistic regression per family predicting
  success from the context, pick the largest probability,
* ``LinUCB``: a contextual bandit that sees only the outcome of the family it
  pulled and learns online.

Everything here is plain numpy and takes outcomes from tables (a run of every
family on the same episodes), so it is unit tested without MuJoCo. The
outcome of a family on an episode is deterministic, which is what lets the
TEST rows be replayed exactly (``r7.py``).

Real-robot needs: the detector's class and a footprint estimate in metres (a
bounding box on the floor plane, which the camera mounting gives only from
0.69 m ahead), nothing else; the policy tables are a few hundred numbers and
run in microseconds on the Pi 5. Biggest sim-to-real risk: the table is fitted
to sim outcomes of rigid primitives, so a class that is solved in sim may not
be on real litter, and the detector's class confusion (not modelled here) sends
an item to the wrong row.
"""
import csv
import math

import numpy as np

from grasp_bench import objects as ob

ARMS_ALL = ('yaw_aligned', 'yaw_aligned_s20', 'top_down', 'angled', 'side',
            'sweep', 'ground_push')
# No yaw estimate is needed by these (the detector gives none today).
ARMS_NO_YAW = ('top_down', 'angled', 'side', 'sweep', 'ground_push')
CLASSES = ob.OBJECT_NAMES
SHAPE_SIGMA = 0.10        # lognormal noise on each measured dimension
N_FEATURES = 1 + len(CLASSES) + 3


def footprint(spec):
    """(short side, long side, height) of an object spec, metres."""
    s = spec.size
    if spec.kind == 'sphere':
        return 2 * s[0], 2 * s[0], 2 * s[0]
    if spec.kind == 'cylinder':
        r, hl = s[0], s[1]
        if spec.lying:
            return 2 * r, 2 * hl, 2 * r
        return 2 * r, 2 * r, 2 * hl
    sx, sy, sz = s
    short, long_ = sorted((2 * sx, 2 * sy))
    return short, long_, 2 * sz


def context_raw(name, seed, err_cm, sigma=SHAPE_SIGMA, rng=None):
    """What the detector would hand over for one episode: class index and the
    three measured dimensions (metres)."""
    ep = ob.sample_episode(seed, name, err_cm)
    dims = np.array(footprint(ep.spec), dtype=float)
    if rng is not None and sigma > 0:
        dims = dims * np.exp(rng.normal(0.0, sigma, 3))
    return CLASSES.index(name), dims


def features(cls, dims, mean=None, std=None):
    """Context vector: bias, class one-hot, standardized log dimensions."""
    logd = np.log(np.maximum(np.asarray(dims, dtype=float), 1e-4))
    if mean is not None:
        logd = (logd - mean) / std
    x = np.zeros(N_FEATURES)
    x[0] = 1.0
    x[1 + int(cls)] = 1.0
    x[1 + len(CLASSES):] = logd
    return x


def standardizer(dims_list):
    """Mean and std of the log dimensions (fitted on TUNE only)."""
    logd = np.log(np.maximum(np.asarray(dims_list, dtype=float), 1e-4))
    return logd.mean(axis=0), np.maximum(logd.std(axis=0), 1e-6)


def load_outcomes(paths):
    """{arm: path} of grasp_bench CSVs -> {key: {arm: (success, lifted, time)}}
    with key = (object, err_cm, seed, obj_mu). A row that was not attempted
    counts as a failure that cost no time."""
    table = {}
    for arm, path in paths.items():
        with open(path) as fh:
            for r in csv.DictReader(fh):
                key = (r['object'], int(r['err_cm']), int(r['seed']),
                       round(float(r['obj_mu']), 3))
                att = int(r['attempted'])
                table.setdefault(key, {})[arm] = (
                    int(r['success']), int(r['lifted']),
                    float(r['time_s']) if att else 0.0)
    return table


def complete_keys(table, arms):
    """Keys for which every arm in ``arms`` has an outcome, sorted."""
    return sorted(k for k, v in table.items() if all(a in v for a in arms))


class Fixed:
    """Always the same family."""

    def __init__(self, arm):
        self.arm = arm
        self.name = 'always_' + arm

    def choose(self, x, cls):
        return self.arm


class LookupTable:
    """Per class the family with the most TUNE successes (ties: more lifts,
    then less time, then the order of ``arms``)."""

    name = 'lookup_table'

    def __init__(self, arms):
        self.arms = tuple(arms)
        self.best = {}
        self.stats = {}

    def fit(self, samples):
        """``samples``: list of (cls, {arm: (success, lifted, time)})."""
        agg = {}
        for cls, outs in samples:
            for arm in self.arms:
                s, l, t = outs[arm]
                a = agg.setdefault((cls, arm), [0, 0, 0.0, 0])
                a[0] += s
                a[1] += l
                a[2] += t
                a[3] += 1
        self.stats = {k: tuple(v) for k, v in agg.items()}
        for cls in range(len(CLASSES)):
            def rank(arm):
                v = agg.get((cls, arm), [0, 0, 0.0, 1])
                n = max(v[3], 1)
                return (-v[0] / n, -v[1] / n, v[2] / n,
                        self.arms.index(arm))
            self.best[cls] = min(self.arms, key=rank)
        return self

    def choose(self, x, cls):
        return self.best[int(cls)]


def sigmoid(z):
    return 1.0 / (1.0 + np.exp(-np.clip(z, -30, 30)))


def fit_ridge_logistic(X, y, lam=1.0, iters=30):
    """Newton / IRLS for L2-penalised logistic regression (bias not
    penalised). Returns the weight vector."""
    n, d = X.shape
    w = np.zeros(d)
    pen = lam * np.eye(d)
    pen[0, 0] = 0.0
    for _ in range(iters):
        p = sigmoid(X @ w)
        g = X.T @ (p - y) + pen @ w
        h = (X * (p * (1 - p))[:, None]).T @ X + pen + 1e-8 * np.eye(d)
        step = np.linalg.solve(h, g)
        w = w - step
        if np.max(np.abs(step)) < 1e-8:
            break
    return w


class LogisticSelector:
    """One ridge logistic regression per family; pick the highest predicted
    success probability (ties: the order of ``arms``)."""

    name = 'logistic'

    def __init__(self, arms, lam=1.0):
        self.arms = tuple(arms)
        self.lam = lam
        self.w = {}

    def fit(self, X, outs):
        """``X``: n x d contexts, ``outs``: list of {arm: (s, l, t)}."""
        for arm in self.arms:
            y = np.array([o[arm][0] for o in outs], dtype=float)
            self.w[arm] = fit_ridge_logistic(X, y, self.lam)
        return self

    def prob(self, x):
        return {a: float(sigmoid(x @ self.w[a])) for a in self.arms}

    def choose(self, x, cls):
        p = self.prob(x)
        return max(self.arms, key=lambda a: (round(p[a], 12),
                                             -self.arms.index(a)))


class LinUCB:
    """Disjoint linear UCB. ``update`` takes the reward of the pulled arm
    only. After training, ``choose`` is greedy (``explore=False``)."""

    name = 'linucb'

    def __init__(self, arms, alpha=0.3, lam=1.0, d=N_FEATURES):
        self.arms = tuple(arms)
        self.alpha = alpha
        self.A = {a: lam * np.eye(d) for a in self.arms}
        self.b = {a: np.zeros(d) for a in self.arms}
        self.pulls = {a: 0 for a in self.arms}

    def scores(self, x, explore):
        out = {}
        for a in self.arms:
            ainv = np.linalg.inv(self.A[a])
            theta = ainv @ self.b[a]
            bonus = self.alpha * math.sqrt(max(float(x @ ainv @ x), 0.0))
            out[a] = float(theta @ x) + (bonus if explore else 0.0)
        return out

    def choose(self, x, cls=None, explore=False):
        s = self.scores(x, explore)
        return max(self.arms, key=lambda a: (round(s[a], 12),
                                             -self.arms.index(a)))

    def update(self, arm, x, reward):
        self.A[arm] += np.outer(x, x)
        self.b[arm] += reward * x
        self.pulls[arm] += 1


def train_bandit(arms, contexts, rewards, pulls, alpha, seed):
    """Online run: draw a random context, pull ``choose(explore=True)``, see
    that arm's reward only. ``contexts[i]`` is a list of feature vectors for
    case i (one per pass, with fresh measurement noise), ``rewards[i]`` the
    {arm: reward} table. Returns (policy, curve) where curve rows are
    (pull, cumulative reward, cumulative best-arm reward in hindsight)."""
    rng = np.random.default_rng(seed)
    pol = LinUCB(arms, alpha=alpha)
    total = best = 0.0
    curve = []
    n = len(contexts)
    for t in range(pulls):
        i = int(rng.integers(n))
        x = contexts[i][t % len(contexts[i])]
        arm = pol.choose(x, explore=True)
        r = rewards[i][arm]
        pol.update(arm, x, r)
        total += r
        best += max(rewards[i][a] for a in arms)
        if (t + 1) % 100 == 0 or t + 1 == pulls:
            curve.append((t + 1, total, best))
    return pol, curve
