"""Small black-box optimizers for R5 (numpy only, SIM ONLY use).

All three maximize ``f(x)`` on the unit cube ``[0, 1]^d`` and return the
history ``[(x, value), ...]`` in evaluation order, so every method is judged on
the same number of function evaluations:

* ``random_search``: uniform samples (control).
* ``cma_es``: (mu/mu_w, lambda)-CMA-ES (Hansen's standard update, rank-one and
  rank-mu), box handled by clipping the sample.
* ``bayes_opt``: Gaussian-process (RBF kernel, length scale picked by marginal
  likelihood) with expected improvement, maximised over random candidates.

The first evaluation of every method is the start point ``x0`` (for R5 this is
the R4 tuned setting), so the three methods never begin worse than R4.
"""
import math

import numpy as np


def random_search(f, dim, n_evals, seed, x0=None):
    """Uniform random search; the first sample is ``x0`` when given."""
    rng = np.random.default_rng(seed)
    hist = []
    for i in range(n_evals):
        x = np.asarray(x0, float) if (i == 0 and x0 is not None) \
            else rng.random(dim)
        hist.append((x, float(f(x))))
    return hist


def cma_es(f, dim, n_evals, seed, x0=None, sigma0=0.3, popsize=6):
    """CMA-ES on the unit cube; ``x0`` is the first evaluation and the mean."""
    rng = np.random.default_rng(seed)
    mean = np.full(dim, 0.5) if x0 is None else np.asarray(x0, float).copy()
    hist = [(mean.copy(), float(f(mean)))]
    lam = popsize
    mu = lam // 2
    w = np.log(mu + 0.5) - np.log(np.arange(1, mu + 1))
    w /= w.sum()
    mueff = 1.0 / np.sum(w ** 2)
    cc = (4 + mueff / dim) / (dim + 4 + 2 * mueff / dim)
    cs = (mueff + 2) / (dim + mueff + 5)
    c1 = 2 / ((dim + 1.3) ** 2 + mueff)
    cmu = min(1 - c1, 2 * (mueff - 2 + 1 / mueff) / ((dim + 2) ** 2 + mueff))
    damps = 1 + 2 * max(0, math.sqrt((mueff - 1) / (dim + 1)) - 1) + cs
    chi = math.sqrt(dim) * (1 - 1 / (4 * dim) + 1 / (21 * dim * dim))
    pc = np.zeros(dim)
    ps = np.zeros(dim)
    C = np.eye(dim)
    sigma = sigma0
    gen = 0
    while len(hist) < n_evals:
        evals, B = np.linalg.eigh(C)
        D = np.sqrt(np.maximum(evals, 1e-20))
        k = min(lam, n_evals - len(hist))
        zs = rng.standard_normal((k, dim))
        ys = (zs * D) @ B.T
        xs = np.clip(mean + sigma * ys, 0.0, 1.0)
        vals = np.array([float(f(x)) for x in xs])
        hist += list(zip([x.copy() for x in xs], vals.tolist()))
        if k < lam:
            break
        order = np.argsort(-vals)[:mu]
        # steps are taken from the clipped points so the update stays in the box
        yk = (xs[order] - mean) / sigma
        yw = w @ yk
        mean = mean + sigma * yw
        invsqrtC = (B / D) @ B.T
        ps = (1 - cs) * ps + math.sqrt(cs * (2 - cs) * mueff) * (invsqrtC @ yw)
        hsig = (np.linalg.norm(ps) / math.sqrt(
            1 - (1 - cs) ** (2 * (gen + 1))) / chi) < 1.4 + 2 / (dim + 1)
        pc = (1 - cc) * pc + hsig * math.sqrt(cc * (2 - cc) * mueff) * yw
        C = ((1 - c1 - cmu) * C + c1 * (np.outer(pc, pc) + (1 - hsig) * cc
                                        * (2 - cc) * C)
             + cmu * (yk.T * w) @ yk)
        sigma *= math.exp((cs / damps) * (np.linalg.norm(ps) / chi - 1))
        sigma = float(np.clip(sigma, 1e-3, 1.0))
        gen += 1
    return hist[:n_evals]


def _rbf(a, b, ell):
    d2 = ((a[:, None, :] - b[None, :, :]) ** 2).sum(-1)
    return np.exp(-0.5 * d2 / ell ** 2)


def _gp_fit(X, y, noise):
    """Pick the length scale by log marginal likelihood; return a predictor."""
    best = None
    for ell in (0.15, 0.3, 0.6, 1.0):
        K = _rbf(X, X, ell) + noise * np.eye(len(X))
        try:
            L = np.linalg.cholesky(K)
        except np.linalg.LinAlgError:
            continue
        alpha = np.linalg.solve(L.T, np.linalg.solve(L, y))
        ll = -0.5 * y @ alpha - np.log(np.diag(L)).sum()
        if best is None or ll > best[0]:
            best = (ll, ell, L, alpha)
    if best is None:
        raise np.linalg.LinAlgError('GP fit failed')
    _, ell, L, alpha = best

    def predict(Xs):
        Ks = _rbf(Xs, X, ell)
        mu = Ks @ alpha
        v = np.linalg.solve(L, Ks.T)
        var = np.maximum(1.0 - (v ** 2).sum(0), 1e-12)
        return mu, np.sqrt(var)
    return predict


def _norm_cdf(z):
    return 0.5 * (1.0 + np.vectorize(math.erf)(z / math.sqrt(2.0)))


def bayes_opt(f, dim, n_evals, seed, x0=None, n_init=6, noise=1e-2,
              n_candidates=3000):
    """GP + expected improvement. ``n_init`` includes ``x0`` when given."""
    rng = np.random.default_rng(seed)
    hist = []
    for i in range(min(n_init, n_evals)):
        x = np.asarray(x0, float) if (i == 0 and x0 is not None) \
            else rng.random(dim)
        hist.append((x, float(f(x))))
    while len(hist) < n_evals:
        X = np.array([h[0] for h in hist])
        y = np.array([h[1] for h in hist])
        sd = y.std() if y.std() > 0 else 1.0
        ys = (y - y.mean()) / sd
        best = ys.max()
        cand = rng.random((n_candidates, dim))
        top = X[np.argsort(-y)[:3]]      # local candidates around the best
        local = np.clip(np.concatenate([
            t + 0.05 * rng.standard_normal((300, dim)) for t in top]), 0, 1)
        cand = np.concatenate([cand, local])
        try:
            mu, s = _gp_fit(X, ys, noise)(cand)
            z = (mu - best - 0.01) / s
            pdf = np.exp(-0.5 * z ** 2) / math.sqrt(2 * math.pi)
            ei = (mu - best - 0.01) * _norm_cdf(z) + s * pdf
            x = cand[int(np.argmax(ei))]
        except np.linalg.LinAlgError:
            x = rng.random(dim)
        hist.append((x, float(f(x))))
    return hist


METHODS = {'random': random_search, 'cma': cma_es, 'bayes': bayes_opt}


def best_of(hist):
    """(x, value) of the best evaluation (first one wins ties)."""
    i = max(range(len(hist)), key=lambda k: (hist[k][1], -k))
    return hist[i]
