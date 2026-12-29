"""Run a method on nav_bench and write per-episode CSV rows.

    python -m nav_bench.run --method dev_baseline --seeds test \
        --out research/results/nav_bench_v2_dev_baseline_test.csv

Use ``--seeds tune`` while developing a method, ``--seeds test`` once for the
reported row (research/README.md rule 3). Needs PYTHONPATH=research.
"""
import argparse
import csv
import multiprocessing as mp
import sys
import time

from nav_bench import VERSION
from nav_bench import metrics as mt
from nav_bench import sim
from nav_bench import world as wl


def make_method(name):
    """Create a method by name. Register new methods here."""
    if name == 'dev_baseline':
        from nav_bench.baseline_dev import DevBaseline
        return DevBaseline()
    if name.startswith('dev_baseline:'):
        # 'dev_baseline:stale=4' = dev with one parameter changed (R17)
        from nav_bench.baseline_dev import DevBaseline
        opts = dict(p.split('=') for p in name.split(':', 1)[1].split(','))
        return DevBaseline({'sonar_stale_timeout': float(opts['stale'])},
                           name=name)
    if name.startswith('pat:'):
        # 'pat:<pattern>' or 'pat:<pattern>@<spacing m>' (R14)
        from nav_bench.method_patterns import PatternMethod
        body = name[4:]
        pattern, _, sp_ = body.partition('@')
        return PatternMethod(pattern, float(sp_) if sp_ else None, name=name)
    if name.startswith('belief'):
        # 'belief:find=4,scan=1,edge=0' (R15)
        from nav_bench.method_belief import BeliefMethod, parse
        return BeliefMethod(name=name, **parse(name))
    if name.startswith('order'):
        # 'order:nearest|tour|orient|row[,ms=3]' (R16)
        from nav_bench.method_order import OrderMethod, parse
        policy, options = parse(name)
        return OrderMethod(policy, name=name, **options)
    if name.startswith('glob'):
        # 'glob:<astar|thetastar|rrtstar>[,map=prior][,inflate=0.33]' (R18)
        from nav_bench.method_global import GlobalMethod, parse
        planner, options = parse(name)
        return GlobalMethod(planner, name=name, **options)
    if name.startswith('appr'):
        # 'appr:<dev|turn|polar|pursuit|pid>[,lat=1][,relook=3][,trig=0.8]...'
        # (R19)
        from nav_bench.method_approach import ApproachMethod, parse
        law, options = parse(name)
        return ApproachMethod(law, name=name, **options)
    if name.startswith('trk'):
        # 'trk:<odom|gyro|gps|tags|tags8|vo joined by +>' (R20)
        from nav_bench.method_tracking import TrackingMethod, parse
        return TrackingMethod(parse(name), name=name)
    if name.startswith('local'):
        # 'local:<planner>[,margin=0.15][,mem=2][,<planner option>=x]' (R17)
        from nav_bench.method_local import LocalMethod, parse
        planner, options = parse(name)
        return LocalMethod(planner, name=name, **options)
    if name.startswith('stack'):
        # 'stack:pose=gyro,search=square,order=nearest,avoid=potfield,
        #  appr=tight' (R22); every key is optional, see method_stack.py
        from nav_bench.method_stack import StackMethod, parse
        return StackMethod(parse(name), name=name)
    raise SystemExit('unknown method %r' % name)


def run_one(job):
    """Run one episode (module level so multiprocessing can pickle it)."""
    method, layout, litter, seed, duration = job[:5]
    world = wl.make_world(layout, litter, seed)
    params = sim.SimParams(duration_s=duration)
    if len(job) > 5 and job[5]:
        params.settle_gap_s = float(job[5])   # R17: slower sonar cycle
    return sim.Episode(world, make_method(method), params, seed=seed).run()


def jobs_for(method, seeds, duration=600.0, layouts=wl.LAYOUTS,
             litters=wl.LITTER, sonar_gap=0.0):
    """All (method, layout, litter, seed, duration[, gap]) jobs for seeds.

    ``sonar_gap`` > 0 overrides the sim's sonar settle gap (default 0.06 s).
    """
    extra = (sonar_gap,) if sonar_gap else ()
    return [(method, a, b, s, duration) + extra for a in layouts
            for b in litters for s in seeds]


def main(argv=None):
    """Command line entry point."""
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--method', required=True)
    ap.add_argument('--seeds', choices=('tune', 'test'), default='tune')
    ap.add_argument('--out', required=True)
    ap.add_argument('--workers', type=int, default=2)
    ap.add_argument('--duration', type=float, default=600.0)
    ap.add_argument('--n-seeds', type=int, default=0,
                    help='use only the first N seeds (cheap TUNE runs)')
    ap.add_argument('--sonar-gap', type=float, default=0.0,
                    help='sonar settle gap in s (sim default 0.06; R17 delay)')
    args = ap.parse_args(argv)
    seeds = wl.TEST_SEEDS if args.seeds == 'test' else wl.TUNE_SEEDS
    if args.n_seeds:
        seeds = seeds[:args.n_seeds]
    jobs = jobs_for(args.method, seeds, args.duration,
                    sonar_gap=args.sonar_gap)
    start = time.time()
    with mp.Pool(args.workers) as pool:
        rows = pool.map(run_one, jobs, chunksize=2)
    for r in rows:
        r['method'], r['seeds'], r['bench_version'] = \
            args.method, args.seeds, VERSION
    with open(args.out, 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    s = mt.summarize(rows)
    print('%s on %s seeds, %d episodes, %.0f s wall' % (
        args.method, args.seeds, len(rows), time.time() - start))
    print('collected %d/%d = %.3f (Wilson 95%% %.3f-%.3f); items/min %.2f '
          '(%.2f-%.2f)' % (s['collected'], s['items'], s['frac_collected'],
                           s['frac_lo'], s['frac_hi'], s['items_per_min'],
                           s['ipm_lo'], s['ipm_hi']))
    return 0


if __name__ == '__main__':
    sys.exit(main())
