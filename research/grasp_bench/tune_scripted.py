"""Tune each scripted family on the TUNE seeds (R4, SIM ONLY).

Same budget for every family: every grid point of the family (see
``scripted.FAMILIES``) is run on ``N_SEEDS`` TUNE seeds x 7 objects x error
levels 0 and 2 cm. The best point (most successes, then most lifts, then most
attempted) is written to ``scripted_tuned.json`` and every point to a CSV.

    PYTHONPATH=research python3 -m grasp_bench.tune_scripted --out research/results/grasp_bench_v2_scripted_tuning.csv
"""
import argparse
import csv
import json
import multiprocessing as mp
import sys

from dataclasses import replace

from dev_snapshot import arm_logic as al
from grasp_bench import objects as ob
from grasp_bench import scripted as sc
from grasp_bench import sim as gs

N_SEEDS = 3
ERRORS = (0, 2)
TUNE_MU = 0.8      # jaw friction while tuning (v2: fixed, not drawn at random)


def _episode(job):
    family, params, name, err, seed = job
    ep = replace(ob.sample_episode(seed, name, err), obj_friction=TUNE_MU)
    sim = gs.GraspSim(ep, al.DEFAULT_POSES['stow'])
    info = sc.Scripted(family, params).run(sim)
    if not info.get('attempted'):
        return 0, 0, 0
    r = sim.judge()
    return r['success'], r['lifted'], 1


def tune(family, workers=2):
    """Return (best params, [per grid point rows])."""
    points = sc.grid_points(family)
    seeds = ob.TUNE_SEEDS[:N_SEEDS]
    jobs, owner = [], []
    for i, pt in enumerate(points):
        for name in ob.OBJECT_NAMES:
            for err in ERRORS:
                for seed in seeds:
                    jobs.append((family, pt, name, err, seed))
                    owner.append(i)
    with mp.Pool(workers) as pool:
        res = pool.map(_episode, jobs, chunksize=8)
    rows = [{'family': family, 'n': 0, 'success': 0, 'lifted': 0,
             'attempted': 0, 'params': json.dumps(pt, sort_keys=True)}
            for pt in points]
    for i, (s, l, a) in zip(owner, res):
        rows[i]['n'] += 1
        rows[i]['success'] += s
        rows[i]['lifted'] += l
        rows[i]['attempted'] += a
    best = max(range(len(points)), key=lambda i: (
        rows[i]['success'], rows[i]['lifted'], rows[i]['attempted']))
    return points[best], rows


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', required=True)
    ap.add_argument('--families', default=','.join(sc.FAMILIES))
    args = ap.parse_args(argv)
    tuned = json.loads(sc.TUNED.read_text()) if sc.TUNED.exists() else {}
    all_rows = []
    for family in args.families.split(','):
        best, rows = tune(family)
        b = [r for r in rows if json.loads(r['params']) == best][0]
        print(family, 'best', best, 'success %d/%d lifted %d attempted %d' % (
            b['success'], b['n'], b['lifted'], b['attempted']), flush=True)
        tuned[family] = {'params': best, 'tune_success': b['success'],
                         'tune_n': b['n']}
        all_rows += rows
    sc.TUNED.write_text(json.dumps(tuned, indent=1, sort_keys=True) + '\n')
    with open(args.out, 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(all_rows[0].keys()))
        w.writeheader()
        w.writerows(all_rows)
    return 0


if __name__ == '__main__':
    sys.exit(main())
