"""R5: optimized grasp parameters (CMA-ES, Bayesian optimization, random control).

SIM ONLY. Tune on TUNE seeds, report once on TEST seeds (research/README.md).

    PYTHONPATH=research python3 -m grasp_bench.r5 tune  --out research/results/r5
    PYTHONPATH=research python3 -m grasp_bench.r5 test  --out research/results/r5
    PYTHONPATH=research python3 -m grasp_bench.r5 table --out research/results/r5

Setup (the same for every optimizer of a family, written down for rule 3):

* Search space (unit cube mapped by ``SPACE``): jaw opening before the grasp
  (20-100), frame height ``z`` (4-50 mm), stand-back ``off`` of the frame from
  the object along the closing axis (0-90 mm) and approach pitch (75-90
  degrees). Everything else is the family preset of ``scripted.FAMILIES``.
* Budget: ``BUDGET`` function evaluations per run, the first one being the R4
  tuned setting for all three optimizers (so none starts worse than R4).
* Evaluation set of one function evaluation: ``per_object`` = TUNE seeds
  1000-1005 x error 0 and 2 cm = 12 episodes of one object; ``shared`` =
  TUNE seeds 1000-1002 x error 0 and 2 cm x all 7 objects = 42 episodes.
  Jaw friction fixed at 0.8 as in R4 (`tune_scripted.TUNE_MU`).
* Score of an episode = success + 0.25 if the object was lifted 10 cm at some
  time but is not held at the end (a plain success count is flat for most
  settings and gives CMA-ES nothing to follow). The reported number is always
  the plain success count.
* One optimizer seed (``OPT_SEED``) per run: a single run per cell, so a
  difference between two optimizers of a few episodes is noise.
"""
import argparse
import csv
import json
import multiprocessing as mp
import sys
import time
from dataclasses import replace
from pathlib import Path

import numpy as np

from grasp_bench import objects as ob
from grasp_bench import optimize as op
from grasp_bench import scripted as sc

BUDGET = 30
OPT_SEED = 11
TUNE_MU = 0.8
TEST_MUS = (0.3, 0.6, 1.0)
LIFT_BONUS = 0.25
PER_OBJECT_SEEDS = ob.TUNE_SEEDS[:6]
SHARED_SEEDS = ob.TUNE_SEEDS[:3]
ERRORS = (0, 2)
OPTIMIZERS = ('random', 'cma', 'bayes')

# name: (low, high); order is the order of the unit-cube coordinates.
SPACE = {'open': (20.0, 100.0), 'z': (0.004, 0.05), 'off': (0.0, 0.09),
         'pitch': (75.0, 90.0)}

# (family, scope) cells that are run. top_down only gets the shared setting
# (compute budget, research/README.md rule 7).
CELLS = (('yaw_aligned', 'per_object'), ('yaw_aligned', 'shared'),
         ('top_down', 'shared'))


def to_params(x):
    """Unit-cube point -> parameter dict (rounded so files stay readable)."""
    out = {}
    for xi, (key, (lo, hi)) in zip(np.clip(x, 0.0, 1.0), SPACE.items()):
        out[key] = round(lo + float(xi) * (hi - lo), 4)
    return out


def to_unit(params):
    """Parameter dict -> unit-cube point (inverse of ``to_params``)."""
    return np.array([(params[k] - lo) / (hi - lo)
                     for k, (lo, hi) in SPACE.items()])


def r4_params(family):
    """The R4 tuned setting of a family restricted to the searched keys."""
    pol = sc.load_tuned(family)
    return {k: pol.p[k] for k in SPACE}


def episode_score(success, lifted):
    """Shaped score of one episode (see module doc)."""
    return float(success) + (LIFT_BONUS if (lifted and not success) else 0.0)


def _episode(job):
    """One episode -> (success, lifted, attempted, time_s, floor_contact)."""
    from dev_snapshot import arm_logic as al
    from grasp_bench import sim as gs
    family, params, name, err, seed, mu = job
    ep = replace(ob.sample_episode(seed, name, err), obj_friction=mu)
    sim = gs.GraspSim(ep, al.DEFAULT_POSES['stow'])
    info = sc.Scripted(family, params).run(sim)
    if not info.get('attempted'):
        return 0, 0, 0, 0.0, 0
    r = sim.judge()
    return (int(r['success']), int(r['lifted']), 1, float(r['time_s']),
            int(r['floor_contact']))


def tune_jobs(family, scope, obj, params):
    """Episodes of one function evaluation."""
    if scope == 'per_object':
        return [(family, params, obj, e, s, TUNE_MU)
                for e in ERRORS for s in PER_OBJECT_SEEDS]
    return [(family, params, n, e, s, TUNE_MU)
            for n in ob.OBJECT_NAMES for e in ERRORS for s in SHARED_SEEDS]


def run_cell(pool, family, scope, obj, optimizer, path):
    """One optimizer run; writes ``path`` (json) and returns it."""
    base = dict(sc.load_tuned(family).p)
    trace = []

    def f(x):
        params = dict(base, **to_params(x))
        res = pool.map(_episode, tune_jobs(family, scope, obj, params),
                       chunksize=2)
        succ = sum(r[0] for r in res)
        score = sum(episode_score(r[0], r[1]) for r in res)
        trace.append({'params': to_params(x), 'success': succ,
                      'lifted': sum(r[1] for r in res), 'n': len(res),
                      'score': score})
        return score

    t0 = time.time()
    hist = op.METHODS[optimizer](f, len(SPACE), BUDGET, OPT_SEED,
                                 x0=to_unit(r4_params(family)))
    bx, bv = op.best_of(hist)
    best_i = [i for i, (x, v) in enumerate(hist) if v == bv][0]
    out = {'family': family, 'scope': scope, 'object': obj,
           'optimizer': optimizer, 'budget': BUDGET, 'opt_seed': OPT_SEED,
           'best_params': to_params(bx), 'best_eval_index': best_i,
           'r4_tune': trace[0], 'best_tune': trace[best_i],
           'trace': trace, 'wall_s': round(time.time() - t0, 1)}
    path.write_text(json.dumps(out, indent=1, sort_keys=True) + '\n')
    return out


def cell_path(outdir, family, scope, obj, optimizer):
    """File of one tuning run."""
    return Path(outdir) / 'tune' / ('%s_%s_%s_%s.json' % (
        family, scope, obj, optimizer))


def tune_main(args):
    """Run every missing tuning cell (resumable)."""
    out = Path(args.out)
    (out / 'tune').mkdir(parents=True, exist_ok=True)
    pool = mp.Pool(args.workers)
    start = time.time()
    for family, scope in CELLS:
        objs = ob.OBJECT_NAMES if scope == 'per_object' else ('all',)
        for obj in objs:
            for optimizer in OPTIMIZERS:
                path = cell_path(out, family, scope, obj, optimizer)
                if path.exists():
                    continue
                res = run_cell(pool, family, scope, obj, optimizer, path)
                print('%s %s %s %s: R4 %d -> best %d of %d (%.0f s)' % (
                    family, scope, obj, optimizer, res['r4_tune']['success'],
                    res['best_tune']['success'], res['best_tune']['n'],
                    res['wall_s']), flush=True)
                if time.time() - start > args.max_minutes * 60:
                    print('time limit, stopping; rerun to continue')
                    return 0
    return 0


def _settings(out):
    """(family, scope, optimizer, {object: params}) for every tuned setting."""
    for family, scope in CELLS:
        for optimizer in OPTIMIZERS:
            if scope == 'shared':
                p = cell_path(out, family, scope, 'all', optimizer)
                if p.exists():
                    best = json.loads(p.read_text())['best_params']
                    yield family, scope, optimizer, {
                        n: best for n in ob.OBJECT_NAMES}
            else:
                got = {}
                for n in ob.OBJECT_NAMES:
                    p = cell_path(out, family, scope, n, optimizer)
                    if p.exists():
                        got[n] = json.loads(p.read_text())['best_params']
                if len(got) == len(ob.OBJECT_NAMES):
                    yield family, scope, optimizer, got


def test_main(args):
    """TEST seeds, run once per setting: 7 objects x 4 errors x 20 seeds x 3 mu."""
    out = Path(args.out)
    (out / 'test').mkdir(parents=True, exist_ok=True)
    pool = mp.Pool(args.workers)
    for family, scope, optimizer, per_obj in _settings(out):
        path = out / 'test' / ('%s_%s_%s.csv' % (family, scope, optimizer))
        if path.exists():
            continue
        base = dict(sc.load_tuned(family).p)
        jobs = [(family, dict(base, **per_obj[n]), n, e, s, mu)
                for n in ob.OBJECT_NAMES for e in ob.POSITION_ERRORS_CM
                for s in ob.TEST_SEEDS for mu in TEST_MUS]
        t0 = time.time()
        res = pool.map(_episode, jobs, chunksize=8)
        rows = [{'family': family, 'scope': scope, 'optimizer': optimizer,
                 'object': j[2], 'err_cm': j[3], 'seed': j[4], 'mu': j[5],
                 'success': r[0], 'lifted': r[1], 'attempted': r[2],
                 'time_s': round(r[3], 2), 'floor_contact': r[4]}
                for j, r in zip(jobs, res)]
        with open(path, 'w', newline='') as fh:
            w = csv.DictWriter(fh, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
        print('%s %s %s: %d of %d (%.0f s)' % (
            family, scope, optimizer, sum(r['success'] for r in rows),
            len(rows), time.time() - t0), flush=True)
    return 0


def wilson(k, n, z=1.96):
    """Wilson 95 percent interval of k successes in n trials."""
    if n == 0:
        return 0.0, 0.0
    p = k / n
    d = 1 + z * z / n
    c = p + z * z / (2 * n)
    h = z * ((p * (1 - p) / n + z * z / (4 * n * n)) ** 0.5)
    return (c - h) / d, (c + h) / d


def read_rows(path):
    """CSV rows with integer columns converted."""
    with open(path, newline='') as fh:
        rows = list(csv.DictReader(fh))
    for r in rows:
        for k in ('success', 'lifted', 'attempted', 'floor_contact'):
            r[k] = int(r[k])
    return rows


def baseline_rows(family, results_dir):
    """The R4 TEST rows (same protocol) from the committed v2 CSV."""
    path = Path(results_dir) / ('grasp_bench_v2_scripted_%s_test.csv' % family)
    return read_rows(path)


def table_main(args):
    """Print the markdown tables for RESULTS.md from the committed files."""
    out = Path(args.out)
    results = out.parent
    lines = ['| family | setting | optimizer | TUNE success (R4 point -> best) '
             '| TEST success of 1680 | 95% interval |', '|---|---|---|---|---|---|']
    per_obj = {}
    for family in ('yaw_aligned', 'top_down'):
        base = baseline_rows(family, results)
        k = sum(int(r['success']) for r in base)
        lo, hi = wilson(k, len(base))
        lines.append('| %s | R4 tuned (grid) | - | - | %d (%.3f) | %.3f-%.3f |'
                     % (family, k, k / len(base), lo, hi))
        per_obj[(family, 'R4')] = _by_object(base)
    for family, scope, optimizer, _ in _settings(out):
        path = out / 'test' / ('%s_%s_%s.csv' % (family, scope, optimizer))
        if not path.exists():
            continue
        rows = read_rows(path)
        k = sum(r['success'] for r in rows)
        lo, hi = wilson(k, len(rows))
        tune = _tune_summary(out, family, scope, optimizer)
        lines.append('| %s | %s | %s | %s | %d (%.3f) | %.3f-%.3f |' % (
            family, scope, optimizer, tune, k, k / len(rows), lo, hi))
        per_obj[(family, scope + '/' + optimizer)] = _by_object(rows)
    print('\n'.join(lines))
    print()
    for family in ('yaw_aligned', 'top_down'):
        keys = [k for k in per_obj if k[0] == family]
        print('Per object, %s (successes of 240 TEST episodes):' % family)
        print('| object | ' + ' | '.join(k[1] for k in keys) + ' |')
        print('|---|' + '---|' * len(keys))
        for n in ob.OBJECT_NAMES:
            print('| %s | ' % n + ' | '.join(
                str(per_obj[k].get(n, '')) for k in keys) + ' |')
        print()
    return 0


def _by_object(rows):
    out = {}
    for r in rows:
        out[r['object']] = out.get(r['object'], 0) + int(r['success'])
    return out


def _tune_summary(out, family, scope, optimizer):
    objs = ob.OBJECT_NAMES if scope == 'per_object' else ('all',)
    a = b = n = 0
    for obj in objs:
        d = json.loads(cell_path(out, family, scope, obj, optimizer)
                       .read_text())
        a += d['r4_tune']['success']
        b += d['best_tune']['success']
        n += d['best_tune']['n']
    return '%d -> %d of %d' % (a, b, n)


def main(argv=None):
    """Command line entry point."""
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('cmd', choices=('tune', 'test', 'table'))
    ap.add_argument('--out', required=True)
    ap.add_argument('--workers', type=int, default=2)
    ap.add_argument('--max-minutes', type=float, default=500.0)
    args = ap.parse_args(argv)
    return {'tune': tune_main, 'test': test_main,
            'table': table_main}[args.cmd](args)


if __name__ == '__main__':
    sys.exit(main())
