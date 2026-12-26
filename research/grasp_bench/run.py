"""Run a method on grasp_bench and write per-episode CSV rows.

    PYTHONPATH=research python3 -m grasp_bench.run --method dev_baseline \
        --seeds test --out research/results/grasp_bench_v2_dev_baseline_test.csv

``--seeds tune`` is for development; ``--seeds test`` once for a reported
row (research/README.md rule 3). Needs research/fetch_models.sh first.
"""
import argparse
import csv
import multiprocessing as mp
import datetime
import sys
import time
from dataclasses import replace

from dev_snapshot import arm_logic as al
import mujoco

from grasp_bench import VERSION
from grasp_bench import export as ex
from grasp_bench import metrics as mt
from grasp_bench import objects as ob
from grasp_bench import sim as gs


def make_method(name):
    """Create a method by name. Register new methods here."""
    if name == 'dev_baseline':
        from grasp_bench.baseline_dev import DevBaseline
        return DevBaseline(), ob.POSITION_ERRORS_CM, ob.OBJECT_NAMES
    if name.startswith('dev_wrist_'):
        from grasp_bench import dev_wrist
        text = name[len('dev_wrist_'):]
        offset = 'closing'
        if text.endswith('_radial'):
            text, offset = text[:-len('_radial')], 'radial'
        return (dev_wrist.DevWrist(text, offset), ob.POSITION_ERRORS_CM,
                ob.OBJECT_NAMES)
    if name == 'control_placed':
        from grasp_bench.positive_control import PlacedInGripper
        return PlacedInGripper(), (0,), ob.OBJECT_NAMES
    if name.startswith('christopher_'):
        from grasp_bench import christopher
        return (christopher.make(name[len('christopher_'):]),
                ob.POSITION_ERRORS_CM, ob.OBJECT_NAMES)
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
    method, name, err, seed, mu, scale, run_id, time_utc, commit = job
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
    row['_record'] = make_record(method, policy, name, ep, sim, info, result,
                                 run_id, time_utc, commit)
    return row


def make_record(method, policy, name, ep, sim, info, result, run_id,
                time_utc, commit, attempt=1):
    """The shared-format record (dict) of one episode (grasp_log schema)."""
    from grasp_bench import ik
    from grasp_bench import scripted
    command = None
    if info.get('grasp_q') is not None:
        command = ex.pose_command(info['grasp_q'], info.get('grip_open'),
                                  ik.frame)
    params = getattr(policy, 'p', None)
    est_yaw = None
    if params is not None and params.get('roll') == 'yaw':
        est_yaw = scripted.long_axis_angle(
            ep.spec, scripted.est_yaw(ep, params['yaw_sigma_deg']))
    return ex.build_record(
        ep, name, method, info, result, run_id=run_id, time_utc=time_utc,
        commit=commit, engine='mujoco %s, grasp_bench v%d' % (
            mujoco.__version__, VERSION),
        command=command, est_yaw=est_yaw,
        params=dict(params) if params is not None else None,
        gripper_final=round(sim.read()[-1], 2), attempt=attempt)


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
    ap.add_argument('--jsonl', default='',
                    help='also write shared-format records '
                         '(docs/GRASP_LOG_FORMAT.md); .gz is compressed')
    ap.add_argument('--n-seeds', type=int, default=0,
                    help='use only the first N seeds (development only)')
    args = ap.parse_args(argv)
    seeds = ob.TEST_SEEDS if args.seeds == 'test' else ob.TUNE_SEEDS
    if args.n_seeds:
        seeds = seeds[:args.n_seeds]
    _, errors, names = make_method(args.method)
    mus = [float(v) for v in args.friction.split(',')] if args.friction \
        else [None]
    run_id = 'grasp_bench_v%d-%s-%s' % (VERSION, args.method, args.seeds)
    time_utc = datetime.datetime.now(datetime.timezone.utc).strftime(
        '%Y-%m-%dT%H:%M:%SZ')
    commit = ex.git_commit()
    jobs = [(args.method, n, e, s, mu, args.contact_scale, run_id, time_utc,
             commit)
            for n in names for e in errors for s in seeds for mu in mus]
    start = time.time()
    with mp.Pool(args.workers) as pool:
        rows = pool.map(run_one, jobs, chunksize=4)
    records = [r.pop('_record') for r in rows]
    for r in rows:
        r['seeds'] = args.seeds
    if args.jsonl:
        ex.write_jsonl(args.jsonl, records)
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
