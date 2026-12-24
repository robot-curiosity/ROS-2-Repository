"""Run a method on grasp_bench and write per-episode CSV rows.

    PYTHONPATH=research python3 -m grasp_bench.run --method dev_baseline \
        --seeds test --out research/results/grasp_bench_v2_dev_baseline_test.csv

``--seeds tune`` is for development; ``--seeds test`` once for a reported
row (research/README.md rule 3). Needs research/fetch_models.sh first.
"""
import argparse
import csv
import multiprocessing as mp
import sys
import time
from dataclasses import replace

from dev_snapshot import arm_logic as al
from grasp_bench import VERSION
from grasp_bench import metrics as mt
from grasp_bench import objects as ob
from grasp_bench import sim as gs


def make_method(name):
    """Create a method by name. Register new methods here."""
    if name == 'dev_baseline':
        from grasp_bench.baseline_dev import DevBaseline
        return DevBaseline(), ob.POSITION_ERRORS_CM, ob.OBJECT_NAMES
    if name == 'control_placed':
        from grasp_bench.positive_control import PlacedInGripper
        return PlacedInGripper(), (0,), ob.OBJECT_NAMES
    if name.startswith('scripted_'):
        from grasp_bench import scripted
        family = name[len('scripted_'):]
        if family.replace('_s20', '') not in scripted.FAMILIES:
            raise SystemExit('unknown family %r' % family)
        return (scripted.load_tuned(family), ob.POSITION_ERRORS_CM,
                ob.OBJECT_NAMES)
    raise SystemExit('unknown method %r' % name)


def run_one(job):
    """One episode (module level so multiprocessing can pickle it)."""
    method, name, err, seed, mu, scale = job
    policy, _, _ = make_method(method)
    ep = ob.sample_episode(seed, name, err)
    if mu is not None:     # jaw-object friction as its own variable
        ep = replace(ep, obj_friction=mu)
    sim = gs.GraspSim(ep, al.DEFAULT_POSES['stow'], contact_scale=scale)
    info = policy.run(sim)
    result = sim.judge() if info.get('attempted') else {
        'success': 0, 'lifted': 0, 'rise_final_m': 0.0, 'max_rise_m': 0.0,
        'obj_to_gripper_m': '', 'moved_m': 0.0, 'floor_contact': 0,
        'floor_hard': 0, 'floor_force_max_n': 0.0, 'time_s': 0.0}
    row = {'method': method, 'bench_version': VERSION, 'object': name,
           'err_cm': err, 'seed': seed, 'x': round(ep.x, 3),
           'y': round(ep.y, 3), 'yaw': round(ep.yaw, 3),
           'mass_kg': round(ep.spec.mass, 4),
           'obj_mu': round(ep.obj_friction, 3),
           'contact_scale': scale,
           'floor_mu': round(ep.floor_friction, 3),
           'servo_lag_s': round(ep.servo_lag_s, 3),
           'torque_scale': round(ep.torque_scale, 3),
           'attempted': info.get('attempted', 0),
           'reason': info.get('reason', ''),
           'dev_says_held': info.get('dev_says_held', '')}
    row.update(result)
    return row


def main(argv=None):
    """Command line entry point."""
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--method', required=True)
    ap.add_argument('--seeds', choices=('tune', 'test'), default='tune')
    ap.add_argument('--out', required=True)
    ap.add_argument('--workers', type=int, default=2)
    ap.add_argument('--friction', default='',
                    help='comma list of jaw-object friction values; every '
                         'value is run for every case (default: the random '
                         'draw 0.3-1.2 of objects.sample_episode)')
    ap.add_argument('--contact-scale', type=float, default=1.0,
                    help='2 = twice the contact stiffness (robustness check)')
    ap.add_argument('--n-seeds', type=int, default=0,
                    help='use only the first N seeds (development only)')
    args = ap.parse_args(argv)
    seeds = ob.TEST_SEEDS if args.seeds == 'test' else ob.TUNE_SEEDS
    if args.n_seeds:
        seeds = seeds[:args.n_seeds]
    _, errors, names = make_method(args.method)
    mus = [float(v) for v in args.friction.split(',')] if args.friction \
        else [None]
    jobs = [(args.method, n, e, s, mu, args.contact_scale)
            for n in names for e in errors for s in seeds for mu in mus]
    start = time.time()
    with mp.Pool(args.workers) as pool:
        rows = pool.map(run_one, jobs, chunksize=4)
    for r in rows:
        r['seeds'] = args.seeds
    with open(args.out, 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print('%s on %s seeds, %d episodes, %.0f s wall' % (
        args.method, args.seeds, len(rows), time.time() - start))
    print(mt.format_table(mt.summarize(rows)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
