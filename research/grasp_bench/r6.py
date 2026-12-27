"""R6 runner: servo-feedback retry policies on the common case set (SIM ONLY).

    PYTHONPATH=research python3 -m grasp_bench.r6 run --modes none,retry_same,retry_search \
        --cases research/cases/common_150_reachable.json --err-mm 5 --out research/results/r6_x.csv
    PYTHONPATH=research python3 -m grasp_bench.r6 table research/results/r6_*.csv

One row per case: the policy retries itself from servo position and load only
(``feedback.py``), the trial is judged once at the end by the benchmark's usual
rule (lifted 10 cm and held after 2 s). ``time_s`` is simulated time from the
start of the policy to the end of the last move. The per-check log (verdict
against truth) goes to ``--checks`` as CSV.
"""
import argparse
import csv
import multiprocessing as mp
import sys
import time

from grasp_bench import cases as cs
from grasp_bench import metrics as mt


def judge(sim, policy):
    """The benchmark's judge (hold 2 s after the last command, then score),
    with the policy's dwell counted inside the 2 s so that every mode is
    scored the same time after its last lift."""
    from grasp_bench import sim as gs
    sim.sleep(max(0.0, gs.HOLD_S - policy.final_wait_s))
    result = sim.score()
    return result


def run_trial(job):
    """One case with one mode (module level for multiprocessing)."""
    from dev_snapshot import arm_logic as al
    from grasp_bench import feedback as fb
    from grasp_bench import sim as gs
    mode, case, err_m, form, frames, thr = job
    policy = fb.Feedback(mode, empty_units=thr[0], hold_load=thr[1],
                         dwell_s=thr[2])
    if 'episode' in case:                      # TUNE-seed episode (tuning)
        ep = case['episode']
        err_m = ep.err_m
    else:
        ep = cs.episode_from_case(case, err_m, form, frames)
    sim = gs.GraspSim(ep, al.DEFAULT_POSES['stow'])
    t0 = sim.clock()
    info = policy.run(sim)
    t_policy = sim.clock() - t0
    result = judge(sim, policy) if info.get('attempted') else {
        'success': 0, 'lifted': 0, 'floor_hard': 0}
    row = {'mode': mode, 'case': case['id'], 'reachable': int(case['reachable']),
           'object': case['object']['bench_name'],
           'error_mm': round(err_m * 1000, 2), 'attempted': int(
               info.get('attempted', 0)), 'success': int(result['success']),
           'lifted': int(result['lifted']), 'floor_hard': int(
               result['floor_hard']), 'tries': info.get('tries', 0),
           'time_s': round(t_policy, 2), 'reason': info.get('reason', '')}
    checks = [dict(c, mode=mode, case=case['id'],
                   object=row['object'], final_success=row['success'])
              for c in policy.log]
    return row, checks


def write_csv(path, rows):
    if not rows:
        return
    with open(path, 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)


def tune_cases(n_seeds):
    """TUNE-seed episodes (objects.TUNE_SEEDS, errors 0-3 cm) as case-like
    dicts, for choosing thresholds without touching the common test set."""
    from grasp_bench import objects as ob
    out = []
    for name in ob.OBJECT_NAMES:
        for err in ob.POSITION_ERRORS_CM:
            for seed in ob.TUNE_SEEDS[:n_seeds]:
                ep = ob.sample_episode(seed, name, err)
                out.append({'id': 'tune-%s-e%d-s%d' % (name, err, seed),
                            'reachable': 1, 'object': {'bench_name': name},
                            'episode': ep})
    return out


def cmd_run(args):
    case_list = (tune_cases(args.tune_seeds) if args.cases == 'tune'
                 else cs.load(args.cases))
    if args.limit:
        case_list = case_list[:args.limit]
    thr = (args.empty_units, args.hold_load, args.dwell)
    jobs = [(m, c, args.err_mm / 1000.0, args.err_form, cs.FRAMES, thr)
            for m in args.modes.split(',') for c in case_list]
    start = time.time()
    with mp.Pool(args.workers) as pool:
        out = pool.map(run_trial, jobs, chunksize=2)
    rows = [r for r, _ in out]
    write_csv(args.out, rows)
    if args.checks:
        write_csv(args.checks, [c for _, cc in out for c in cc])
    print('%d trials, %.0f s wall' % (len(rows), time.time() - start))
    print(format_table(rows))
    return 0


def format_table(rows):
    """Text table: per mode, successes with Wilson interval, tries, time."""
    by = {}
    for r in rows:
        by.setdefault(r['mode'], []).append(r)
    lines = ['%-14s %5s %9s %17s %7s %8s %7s' % (
        'mode', 'n', 'success', 'wilson 95', 'tries', 'time_s', 'floor')]
    for mode, rs in by.items():
        n = len(rs)
        k = sum(int(r['success']) for r in rs)
        lo, hi = mt.wilson(k, n)
        att = [r for r in rs if int(r['attempted'])]
        tries = sum(int(r['tries']) for r in att) / max(len(att), 1)
        t = sum(float(r['time_s']) for r in att) / max(len(att), 1)
        hard = sum(int(r['floor_hard']) for r in rs)
        lines.append('%-14s %5d %4d %.3f %8.3f-%.3f %7.2f %8.1f %7d' % (
            mode, n, k, k / n, lo, hi, tries, t, hard))
    return '\n'.join(lines)


def cmd_table(args):
    rows = []
    for path in args.files:
        with open(path) as fh:
            rows.extend(csv.DictReader(fh))
    print(format_table(rows))
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    sub = ap.add_subparsers(dest='cmd', required=True)
    r = sub.add_parser('run')
    r.add_argument('--modes', default='none,retry_same,retry_search')
    r.add_argument('--cases', required=True)
    r.add_argument('--err-mm', type=float, default=5.0)
    r.add_argument('--err-form', choices=('per_trial', 'per_frame'),
                   default='per_trial')
    r.add_argument('--empty-units', type=float, default=4.0)
    r.add_argument('--hold-load', type=float, default=0.30)
    r.add_argument('--dwell', type=float, default=1.0)
    r.add_argument('--tune-seeds', type=int, default=10)
    r.add_argument('--out', required=True)
    r.add_argument('--checks', default='')
    r.add_argument('--workers', type=int, default=2)
    r.add_argument('--limit', type=int, default=0)
    r.set_defaults(func=cmd_run)
    t = sub.add_parser('table')
    t.add_argument('files', nargs='+')
    t.set_defaults(func=cmd_table)
    args = ap.parse_args(argv)
    return args.func(args)


if __name__ == '__main__':
    sys.exit(main())
