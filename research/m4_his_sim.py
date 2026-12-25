"""Run Christopher's planner in Christopher's own simulator (M4, SIM ONLY).

His code is not in this repository's tree (it lives on branch
``christopher/geometry-grasping``, PR #87, and must not be copied here). Check
that branch out somewhere and point ``--his-dir`` at its ``research/christopher_grasp``:

    git fetch --depth=1 origin "+refs/heads/christopher/geometry-grasping:refs/remotes/origin/christopher/geometry-grasping"
    mkdir /tmp/his && git archive origin/christopher/geometry-grasping research/christopher_grasp | tar -x -C /tmp/his
    mkdir -p /tmp/his/research/christopher_grasp/vendor
    ln -s "$PWD/research/models/SO-ARM100" /tmp/his/research/christopher_grasp/vendor/SO-ARM100
    pip install --target /tmp/mj337 mujoco==3.3.7 gymnasium   # his camera needs this mujoco
    PYTHONPATH=/tmp/mj337 python3 research/m4_his_sim.py --his-dir /tmp/his/research/christopher_grasp \
        --level offset5 --friction 0.3 --out /tmp/his_offset5_mu0.3.csv

It calls his own ``phase3.integrated.run_path`` unchanged (3 attempts, mask
planner, his retry rule), on his ``library(33401, 150)`` cases, optionally with
one jaw-and-object friction for every case. His success rule is his own
(>= 30 mm rise, both pads, 0.5 s), NOT the shared rule of grasp_bench.
"""
import argparse
import csv
import gc
import os
import subprocess
import sys


def run_cases(his, level, friction, cases):
    """Rows (dicts) for ``cases``, one after the other in this process."""
    os.chdir(his)
    sys.path.insert(0, his)
    from phase3.integrated import run_path
    from phase3.world import build
    rows = []
    for case in cases:
        if friction:
            case = dict(case, friction=friction)
        env = build(case)
        trace = run_path(env, case, level)['trace']
        env.close()
        del env
        gc.collect()
        rows.append({
            'id': case['id'], 'kind': case['kind'],
            'width_mm': case['size_mm'][0], 'length_mm': case['size_mm'][1],
            'height_mm': case['size_mm'][2], 'friction': case['friction'],
            'attempts': len(trace),
            'first_try': int(bool(trace) and bool(trace[0].get('success'))),
            'with_retries': int(any(t.get('success') for t in trace)),
            'reasons': '|'.join(str(t.get('reason')) for t in trace)})
    return rows


def write_rows(path, rows):
    """CSV file of ``rows`` (written in one go, sorted by case id)."""
    rows = sorted(rows, key=lambda r: int(r['id']))
    with open(path, 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--his-dir', required=True)
    ap.add_argument('--level', default='offset5',
                    help='his camera condition: clean, offset5, shared5, ...')
    ap.add_argument('--friction', type=float, default=0.0)
    ap.add_argument('--limit', type=int, default=0)
    ap.add_argument('--workers', type=int, default=2,
                    help='separate processes, each with its own share of cases')
    ap.add_argument('--shard', default='',
                    help='internal: "k/n" runs every n-th case from k')
    ap.add_argument('--out', required=True)
    args = ap.parse_args(argv)
    his = os.path.abspath(args.his_dir)
    out = os.path.abspath(args.out)
    sys.path.insert(0, his)
    cwd = os.getcwd()
    os.chdir(his)
    from phase3.world import library
    cases, rejected = library(33401, 150)
    os.chdir(cwd)
    if args.limit:
        cases = cases[:args.limit]
    if args.shard:
        k, n = map(int, args.shard.split('/'))
        write_rows(out, run_cases(his, args.level, args.friction,
                                  cases[k::n]))
        return 0
    n = max(1, args.workers)
    procs = []
    for k in range(n):
        cmd = [sys.executable, os.path.abspath(__file__), '--his-dir', his,
               '--level', args.level, '--friction', str(args.friction),
               '--limit', str(args.limit), '--shard', '%d/%d' % (k, n),
               '--out', '%s.part%d' % (out, k)]
        procs.append(subprocess.Popen(cmd, cwd=cwd))
    for p in procs:
        if p.wait() != 0:
            raise SystemExit('a shard failed (out of memory?): rerun')
    rows = []
    for k in range(n):
        part = '%s.part%d' % (out, k)
        with open(part, newline='') as fh:
            rows += list(csv.DictReader(fh))
        os.remove(part)
    write_rows(out, rows)
    first = sum(int(r['first_try']) for r in rows)
    anyk = sum(int(r['with_retries']) for r in rows)
    print('his planner in his sim, level %s, friction %s: %d cases, first try '
          '%d, with retries %d (%d of 209 proposals screened out)' % (
              args.level, args.friction or 'case', len(rows), first, anyk,
              len(rejected)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
