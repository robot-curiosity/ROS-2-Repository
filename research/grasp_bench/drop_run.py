"""Run the M7 drop study and write one CSV row per grasp request (SIM ONLY).

    PYTHONPATH=research:src/trash_vision python3 -m grasp_bench.drop_run \
        --seeds test --friction 0.3,0.6,1.0 --variants none,hard,soft \
        --out research/results/grasp_bench_v2_m7_main_test.csv

Every row is one request out of ALL requests (7 objects x 4 position errors x
the seeds x the friction values), including those that never reach the bag.
The grasp is ``scripted_yaw_aligned`` (tuned, unchanged). ``--seeds tune`` for
development and sweeps, ``--seeds test`` once for a reported row
(research/README.md rule 3). See grasp_bench/drop.py for the layout, which is
ILLUSTRATIVE, and RESULTS.md (M7) for the protocol.
"""
import argparse
import csv
import itertools
import json
import multiprocessing as mp
import sys
import time
from dataclasses import replace

from grasp_bench import VERSION
from grasp_bench import drop
from grasp_bench import objects as ob
from grasp_bench import scripted as sc

COLUMNS = ('variant', 'above', 'aim_dx', 'open_units_s', 'open_to', 'object',
           'err_cm', 'seed', 'obj_mu', 'route', 'held_lift', 'held_carry',
           'in_bag', 'no_hard', 'miss', 'hard_pairs', 'released_x',
           'released_y', 'final_x', 'final_y', 'final_z', 'time_s', 'reason',
           'lost_at', 'arm_links_json', 'carry_deg_s', 'via_up', 'pitch', 'pitch_used', 'bag_early',
           'pairs_json')


def run_one(job):
    """One request (module level so multiprocessing can pickle it)."""
    params, layout, name, err, seed, mu = job
    ep = ob.sample_episode(seed, name, err)
    if mu is not None:
        ep = replace(ep, obj_friction=mu)
    sim = drop.DropSim(ep, drop.stow_pose(), layout, params.variant)
    res = drop.run_drop(sim, sc.load_tuned('yaw_aligned'), params)
    rel = res.get('released_xy', ['', ''])
    fin = res.get('final_xyz', ['', '', ''])
    return {
        'variant': params.variant, 'above': params.above,
        'aim_dx': params.aim_dx, 'open_units_s': params.open_units_s,
        'open_to': params.open_to, 'object': name, 'err_cm': err,
        'seed': seed, 'obj_mu': round(ep.obj_friction, 3),
        'route': res['route'], 'held_lift': res['held_lift'],
        'held_carry': res['held_carry'], 'in_bag': res['in_bag'],
        'no_hard': res['no_hard'] if res['held_carry'] else 0,
        'miss': res['miss'], 'hard_pairs': res.get('hard_pairs', ''),
        'released_x': rel[0], 'released_y': rel[1], 'final_x': fin[0],
        'final_y': fin[1], 'final_z': fin[2], 'time_s': res.get('time_s', ''),
        'reason': res['reason'],
        'lost_at': res.get('lost_at', ''),
        'arm_links_json': json.dumps(res.get('arm_links', {}), sort_keys=True),
        'carry_deg_s': params.carry_deg_s, 'via_up': params.via_up,
        'pitch': params.pitch, 'pitch_used': res.get('pitch_used', ''),
        'bag_early': params.bag_early,
        'pairs_json': json.dumps(res.get('pairs', {}), sort_keys=True)}


def parse_floats(text):
    """Comma list to floats ('' gives an empty list)."""
    return [float(v) for v in text.split(',') if v != '']


def build_jobs(args, seeds):
    """All (params, layout, object, err, seed, friction) jobs of a run."""
    mus = parse_floats(args.friction) or [None]
    layout = drop.DropLayout()
    jobs = []
    grid = itertools.product(
        args.variants.split(','), parse_floats(args.above),
        parse_floats(args.aim_dx), parse_floats(args.open_speed),
        parse_floats(args.open_to), parse_floats(args.carry_speed),
        parse_floats(args.via_up), parse_floats(getattr(args, 'pitch', '0')),
        [int(v) for v in parse_floats(getattr(args, 'bag_early', '0'))])
    for variant, above, dx, spd, to, cs, via, pitch, early in grid:
        p = drop.DropParams(variant, above, dx, spd, to, cs, via, pitch, early)
        jobs += [(p, layout, n, e, s, mu)
                 for n in ob.OBJECT_NAMES
                 for e in ob.POSITION_ERRORS_CM
                 for s in seeds for mu in mus]
    return jobs


def main(argv=None):
    """Command line entry point."""
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--seeds', choices=('tune', 'test'), default='tune')
    ap.add_argument('--n-seeds', type=int, default=0)
    ap.add_argument('--friction', default='',
                    help='comma list of jaw-object friction values')
    ap.add_argument('--variants', default='none,hard,soft')
    ap.add_argument('--above', default='0.04')
    ap.add_argument('--aim-dx', default='0.0')
    ap.add_argument('--open-speed', default='100')
    ap.add_argument('--open-to', default='100')
    ap.add_argument('--carry-speed', default=str(sc.MOVE_DEG_S))
    ap.add_argument('--via-up', default='0.0')
    ap.add_argument('--pitch', default='0',
                    help='release pitch in degrees (0 = first that solves)')
    ap.add_argument('--bag-early', default='0',
                    help='1 = bag in place during the carry')
    ap.add_argument('--out', required=True)
    ap.add_argument('--workers', type=int, default=2)
    args = ap.parse_args(argv)
    seeds = ob.TEST_SEEDS if args.seeds == 'test' else ob.TUNE_SEEDS
    if args.n_seeds:
        seeds = seeds[:args.n_seeds]
    jobs = build_jobs(args, seeds)
    start = time.time()
    with mp.Pool(args.workers) as pool:
        rows = pool.map(run_one, jobs, chunksize=8)
    with open(args.out, 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(COLUMNS))
        w.writeheader()
        w.writerows(rows)
    print('grasp_bench v%d drop, %s seeds, %d requests, %.0f s wall' % (
        VERSION, args.seeds, len(rows), time.time() - start))
    return 0


if __name__ == '__main__':
    sys.exit(main())
