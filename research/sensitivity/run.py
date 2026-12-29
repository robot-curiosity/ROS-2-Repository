"""Run the R23 designs on nav_bench. Resumable; SIM ONLY.

    PYTHONPATH=research python3 -m sensitivity.run morris --max-seconds 500
    PYTHONPATH=research python3 -m sensitivity.run sobol --factors a,b,c ...

Each design point is one setting of the factors, evaluated on the six fixed
(layout, litter) conditions with the same seed, so the points differ only by
the factors. Results go to a CSV (one row per point); rerun the same command
to continue after the time limit.
"""
import argparse
import csv
import dataclasses
import json
import multiprocessing as mp
import os
import sys
import time

import numpy as np

from sensitivity import designs as ds
from sensitivity import factors as fc

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(os.path.dirname(HERE), 'results', 'r23')
OUTPUTS = ('frac_collected', 'items_per_min', 'collisions', 'false_picks',
           'coverage')


def make_episode(setting, layout, litter, seed):
    """One nav_bench episode with the factor overrides applied."""
    from nav_bench import sim, world as wl
    from nav_bench.baseline_dev import DevBaseline
    from nav_bench import interface as itf

    class Ep(sim.Episode):
        """Episode where sonars not fitted read 'nothing there', fresh."""

        def _fire_sonars(self):
            super()._fire_sonars()
            for n in setting.disabled_sonars:
                self.sonar[n] = 4.0
                self.sonar_stamp[n] = self.sonar_clock

    params = sim.SimParams()
    for k, v in setting.sim.items():
        setattr(params, k, v)
    params.camera = dataclasses.replace(params.camera, **setting.camera)
    world = wl.make_world(layout, litter, seed)
    method = DevBaseline(dict(setting.behavior), name='r23')
    assert set(setting.disabled_sonars) <= set(itf.SONAR_NAMES)
    return Ep(world, method, params, seed=seed)


def run_job(job):
    """job = (point_id, values dict, condition index) -> (point_id, metrics)."""
    pid, values, ci = job
    layout, litter = fc.CONDITIONS[ci]
    ep = make_episode(fc.setting_for(values), layout, litter, fc.SEED)
    m = ep.run()
    return pid, ci, {k: float(m[k]) for k in OUTPUTS}


def load_done(path):
    """Set of finished point ids in a results CSV."""
    if not os.path.exists(path):
        return set()
    with open(path) as fh:
        return {int(r['point']) for r in csv.DictReader(fh)}


def evaluate(unit_points, path, max_seconds, workers=2):
    """Evaluate points not yet in ``path``; stop after ``max_seconds``."""
    done = load_done(path)
    todo = [i for i in range(len(unit_points)) if i not in done]
    start = time.time()
    n_cond = len(fc.CONDITIONS)
    fields = (['point'] + ['u_' + n for n in fc.NAMES]
              + list(OUTPUTS))
    new = not os.path.exists(path)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'a', newline='') as fh, mp.Pool(workers) as pool:
        w = csv.DictWriter(fh, fieldnames=fields)
        if new:
            w.writeheader()
        step = 4
        for b in range(0, len(todo), step):
            if time.time() - start > max_seconds:
                break
            batch = todo[b:b + step]
            jobs = [(i, fc.to_values(unit_points[i]), ci)
                    for i in batch for ci in range(n_cond)]
            res = {}
            for pid, ci, m in pool.map(run_job, jobs, chunksize=1):
                res.setdefault(pid, []).append(m)
            for i in batch:
                row = {'point': i}
                row.update({'u_' + n: '%.6f' % x
                            for n, x in zip(fc.NAMES, unit_points[i])})
                for o in OUTPUTS:
                    row[o] = '%.6f' % np.mean([m[o] for m in res[i]])
                w.writerow(row)
            fh.flush()
    left = len(todo) - len(load_done(path)) + len(done)
    return len(unit_points) - len(load_done(path)), left


def read_outputs(path, n_points):
    """{output: array (n_points,)} from a results CSV, NaN where missing."""
    out = {o: np.full(n_points, np.nan) for o in OUTPUTS}
    with open(path) as fh:
        for r in csv.DictReader(fh):
            for o in OUTPUTS:
                out[o][int(r['point'])] = float(r[o])
    return out


def morris_points(r=10, seed=23):
    """The Morris design (all 13 factors)."""
    return ds.morris_design(fc.K, r, seed)


def sobol_points(names, n=32, seed=230):
    """Saltelli design over ``names``; other factors stay nominal."""
    idx = [fc.NAMES.index(x) for x in names]
    base = np.array(fc.nominal_unit())
    sub = ds.saltelli_design(len(idx), n, seed)
    pts = np.tile(base, (len(sub), 1))
    pts[:, idx] = sub
    return pts


def main(argv=None):
    """Command line entry point."""
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('design', choices=('morris', 'sobol', 'nominal'))
    ap.add_argument('--factors', default='')
    ap.add_argument('--n', type=int, default=32)
    ap.add_argument('--r', type=int, default=10)
    ap.add_argument('--max-seconds', type=float, default=500.0)
    args = ap.parse_args(argv)
    if args.design == 'morris':
        pts, _ = morris_points(args.r)
        path = os.path.join(OUT, 'morris_points.csv')
    elif args.design == 'sobol':
        names = [x for x in args.factors.split(',') if x]
        pts = sobol_points(names, args.n)
        path = os.path.join(OUT, 'sobol_points.csv')
        with open(os.path.join(OUT, 'sobol_factors.json'), 'w') as fh:
            json.dump({'factors': names, 'n': args.n}, fh)
    else:
        pts = np.array([fc.nominal_unit()] * 3)
        path = os.path.join(OUT, 'nominal_points.csv')
    left, _ = evaluate(pts, path, args.max_seconds)
    print('%s: %d of %d points still to do' % (args.design, left, len(pts)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
