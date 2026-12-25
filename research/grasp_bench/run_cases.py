"""Run a method on the common case set with first tries and retries (M3).

    PYTHONPATH=research python3 -m grasp_bench.run_cases --method scripted_yaw_aligned \
        --cases research/cases/common_200_full.json --err-mm 5 --err-form per_frame \
        --out /tmp/x.csv --jsonl /tmp/x.jsonl.gz

Each case is one trial with up to ``--max-attempts`` attempts (default 3) on
the SAME simulation: after a failed attempt the arm is left where it is, the
object lies wherever it ended up, and the next attempt starts from a NEW
estimate of the object's real position (new error draw, same magnitude and
form). A retry happens only when the first attempt was made (a target with no IK
solution is not retried), the object is still on the floor in the pick zone
and has not tipped over (``MIN_TILT_COS``). Otherwise the trial stops and is
counted as failed (``stop`` column says why). First try = attempt 1 only, the
same number a one-attempt run gives. SIM ONLY.
"""
import argparse
import csv
import datetime
import math
import multiprocessing as mp
import sys
import time
from dataclasses import replace

import numpy as np

from grasp_bench import VERSION
from grasp_bench import cases as cs
from grasp_bench import export as ex
from grasp_bench import metrics as mt
from grasp_bench import objects as ob

MIN_TILT_COS = 0.97        # retry only while the object keeps its posture
ON_FLOOR_M = 0.02          # ... and lies on the floor (rise below this)
MAX_ATTEMPTS = 3


def retry_decision(state, floor_z, held, attempted):
    """None to retry, or the reason the trial stops.

    ``state`` is ``GraspSim.object_state()``; pure function (tested without
    MuJoCo).
    """
    if held:
        return 'success'
    if not attempted:
        return 'not_attempted'
    x, y, z, tilt, _ = state
    if tilt < MIN_TILT_COS:
        return 'tipped'
    if z - floor_z > ON_FLOOR_M:
        return 'not_on_floor'
    if not (ob.ZONE_X[0] <= x <= ob.ZONE_X[1] and abs(y) <= ob.ZONE_ABS_Y):
        return 'left_zone'
    return None


def retry_case(case, attempt, seed_extra=0):
    """The case with new error directions for attempt number ``attempt``."""
    rng = np.random.default_rng([case['seed'], 9001, attempt, seed_extra])
    err = {'angle_rad': float(rng.uniform(-math.pi, math.pi)),
           'frame_angles_rad': [float(a) for a in
                                rng.uniform(-math.pi, math.pi, cs.FRAMES)]}
    return dict(case, error=err)


def run_trial(job):
    """All attempts of one case (module level for multiprocessing)."""
    from dev_snapshot import arm_logic as al
    from grasp_bench import run as rn
    from grasp_bench import sim as gs
    (method, case, err_m, form, frames, max_attempts, run_id, time_utc,
     commit) = job[:9]
    extra = job[9] if len(job) > 9 else {}      # M4: friction, parameter set
    policy, _, _ = rn.make_method(method)
    for key, val in extra.get('set', {}).items():
        policy.p[key] = val
    ep0 = cs.episode_from_case(case, err_m, form, frames)
    if extra.get('friction'):                   # jaw-object friction override
        ep0 = replace(ep0, obj_friction=float(extra['friction']))
    name = case['object']['bench_name']
    sim = gs.GraspSim(ep0, al.DEFAULT_POSES['stow'])
    floor_z = sim.rest_z
    rows, records, ep = [], [], ep0
    stop = ''
    for attempt in range(1, max_attempts + 1):
        info = policy.run(sim)
        attempted = bool(info.get('attempted'))
        result = sim.judge() if attempted else {
            'success': 0, 'lifted': 0, 'rise_final_m': 0.0, 'max_rise_m': 0.0,
            'obj_to_gripper_m': '', 'moved_m': 0.0, 'floor_contact': 0,
            'floor_hard': 0, 'floor_force_max_n': 0.0, 'time_s': 0.0}
        held = bool(int(result['success']))
        state = sim.object_state()
        stop = retry_decision(state, floor_z, held, attempted)
        if attempt == max_attempts and stop is None:
            stop = 'out_of_attempts'
        rows.append({
            'method': method, 'bench_version': VERSION, 'case': case['id'],
            'reachable': int(case['reachable']), 'object': name,
            'error_mm': round(err_m * 1000, 2),
            'error_form': form if err_m else 'none', 'attempt': attempt,
            'attempted': int(attempted), 'success': int(held),
            'reason': info.get('reason', ''), 'lifted': result['lifted'],
            'floor_hard': result['floor_hard'], 'moved_m': result['moved_m'],
            'time_s': result['time_s'], 'obj_mu': round(ep.obj_friction, 3),
            'stop': stop or 'retry'})
        records.append(rn.make_record(
            method, policy, name, ep, sim, info, result, run_id, time_utc,
            commit, attempt=attempt))
        if stop is not None:
            break
        # New estimate of where the object lies now, same error magnitude.
        x, y, _, _, dyaw = state
        again = retry_case(case, attempt + 1)
        dx, dy = cs.error_offset(again, err_m, form, frames)
        ep = replace(ep, x=x, y=y, yaw=ep.yaw + dyaw, est_dx=dx, est_dy=dy)
        sim.begin_attempt(ep)
    return rows, records


def parse_set(text):
    """``'open=100,z=0.02'`` -> ``{'open': 100.0, 'z': 0.02}``."""
    out = {}
    for item in filter(None, text.split(',')):
        key, val = item.split('=')
        out[key.strip()] = float(val)
    return out


def summarize(rows):
    """Counts and Wilson intervals (first try, with retries) per group.

    ``rows`` are the attempt rows of ``run_trial``; one trial = one case.
    Returns ``{'all': cell, 'reachable': cell, 'by_object': {name: cell}}``
    where a cell has ``n`` (trials), ``first``, ``any`` (successes), the two
    Wilson intervals, ``attempted`` (first attempts that were made) and
    ``time_s`` (mean simulated seconds over all attempts of a trial).
    """
    trials = {}
    for r in rows:
        trials.setdefault((r['method'], r['case']), []).append(r)

    def cell(keys):
        n = len(keys)
        first = sum(1 for k in keys if int(trials[k][0]['success']))
        anyk = sum(1 for k in keys
                   if any(int(r['success']) for r in trials[k]))
        att = sum(1 for k in keys if int(trials[k][0]['attempted']))
        t = sum(float(r['time_s']) for k in keys for r in trials[k])
        return {'n': n, 'first': first, 'any': anyk, 'attempted': att,
                'first_ci': mt.wilson(first, n) if n else (0.0, 0.0),
                'any_ci': mt.wilson(anyk, n) if n else (0.0, 0.0),
                'time_s': t / n if n else 0.0}

    keys = list(trials)
    out = {'all': cell(keys),
           'reachable': cell([k for k in keys
                              if int(trials[k][0]['reachable'])]),
           'by_object': {}}
    for name in ob.OBJECT_NAMES + ('small_box',):
        ks = [k for k in keys if trials[k][0]['object'] == name]
        if ks:
            out['by_object'][name] = cell(ks)
    return out


def format_summary(s):
    """Plain text lines of ``summarize`` output."""
    lines = []
    for label, c in (('all cases', s['all']), ('reachable', s['reachable'])):
        lines.append(
            '%-10s n %3d  first try %3d (%.3f, %.3f-%.3f)  with retries %3d '
            '(%.3f, %.3f-%.3f)  attempted %3d  mean sim time %.1f s' % (
                label, c['n'], c['first'], c['first'] / max(c['n'], 1),
                c['first_ci'][0], c['first_ci'][1], c['any'],
                c['any'] / max(c['n'], 1), c['any_ci'][0], c['any_ci'][1],
                c['attempted'], c['time_s']))
    for name, c in s['by_object'].items():
        lines.append('  %-13s n %3d  first %3d  with retries %3d' % (
            name, c['n'], c['first'], c['any']))
    return '\n'.join(lines)


def main(argv=None):
    """Command line entry point."""
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--method', required=True)
    ap.add_argument('--cases', required=True)
    ap.add_argument('--err-mm', type=float, default=5.0)
    ap.add_argument('--err-form', choices=('per_trial', 'per_frame'),
                    default='per_trial')
    ap.add_argument('--frames', type=int, default=cs.FRAMES)
    ap.add_argument('--max-attempts', type=int, default=MAX_ATTEMPTS)
    ap.add_argument('--out', required=True)
    ap.add_argument('--jsonl', default='')
    ap.add_argument('--workers', type=int, default=2)
    ap.add_argument('--friction', type=float, default=0.0,
                    help='jaw-object friction for every case (0 = the case)')
    ap.add_argument('--set', default='',
                    help='policy parameters, e.g. open=100,z=0.02')
    ap.add_argument('--limit', type=int, default=0,
                    help='first N cases only (development)')
    args = ap.parse_args(argv)
    case_list = cs.load(args.cases)
    if args.limit:
        case_list = case_list[:args.limit]
    err_m = args.err_mm / 1000.0
    run_id = 'grasp_bench_v%d-m3-%s-%s-%smm' % (
        VERSION, args.method, args.err_form, ('%g' % args.err_mm))
    time_utc = datetime.datetime.now(datetime.timezone.utc).strftime(
        '%Y-%m-%dT%H:%M:%SZ')
    commit = ex.git_commit()
    extra = {'friction': args.friction, 'set': parse_set(args.set)}
    jobs = [(args.method, c, err_m, args.err_form, args.frames,
             args.max_attempts, run_id, time_utc, commit, extra)
            for c in case_list]
    start = time.time()
    with mp.Pool(args.workers) as pool:
        results = pool.map(run_trial, jobs, chunksize=2)
    rows = [r for rr, _ in results for r in rr]
    records = [r for _, rec in results for r in rec]
    if args.jsonl:
        ex.write_jsonl(args.jsonl, records)
    with open(args.out, 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print('%s, %s %g mm, %d trials, %d attempts, %.0f s wall' % (
        args.method, args.err_form, args.err_mm, len(case_list), len(rows),
        time.time() - start))
    print(format_summary(summarize(rows)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
