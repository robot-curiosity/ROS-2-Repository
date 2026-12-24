"""Reproduce research/notes/2026-12-23-contact-stiffness.md with v2 settings.

SIM ONLY, TUNE seeds only (a development table, not a reported TEST row).

    PYTHONPATH=research python3 -m grasp_bench.contact_tables --out-dir research/results

Stage 1 picks, per object, the best of a grid over gripper opening, grasp
height (``z``, gripper frame) and gap (``off``, how far the frame sits back
from the object) for the ``yaw_aligned`` straight-down grasp at jaw friction
0.8 on the first 5 TUNE seeds. Stage 2 holds those settings and runs 20 TUNE
seeds per cell at each jaw friction (its own variable, 0.2-1.0, never drawn at
random). Stage 3 adds an aim error in mm at friction 0.8. The yaw is the true
yaw (oracle), no aim error in stage 1 and 2, as in the note.
"""
import argparse
import csv
import json
import math
import multiprocessing as mp
import sys
from dataclasses import replace

from dev_snapshot import arm_logic as al
from grasp_bench import objects as ob
from grasp_bench import scripted as sc
from grasp_bench import sim as gs

OPENINGS = (50, 75, 100)
HEIGHTS = (0.012, 0.02, 0.03)
GAPS = (0.03, 0.04, 0.05)
FRICTIONS = (0.2, 0.3, 0.4, 0.5, 0.6, 0.8, 1.0)
AIM_MM = (0, 5, 10, 15, 20)
AIM_OBJECTS = ('can_lying', 'can_crushed', 'bottle_lying', 'paper_ball')
TUNE_MU = 0.8
STAGE1_SEEDS = 5
STAGE2_SEEDS = 20


def episode(seed, name, mu, aim_mm=0, contact_scale=1.0):
    """The episode with jaw friction mu and an aim error of aim_mm."""
    ep = ob.sample_episode(seed, name, 1)       # the 1 cm draw gives the angle
    ang = math.atan2(ep.est_dy, ep.est_dx)
    d = aim_mm / 1000.0
    return replace(ep, obj_friction=mu, err_cm=0,
                   est_dx=d * math.cos(ang), est_dy=d * math.sin(ang))


def run_cell(job):
    """One grasp. job = (name, params, seed, mu, aim_mm, contact_scale)."""
    name, params, seed, mu, aim_mm, scale = job
    ep = episode(seed, name, mu, aim_mm)
    sim = gs.GraspSim(ep, al.DEFAULT_POSES['stow'], contact_scale=scale)
    info = sc.Scripted('yaw_aligned', params).run(sim)
    if not info.get('attempted'):
        return 0
    return sim.judge()['success']


def write(path, rows):
    with open(path, 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out-dir', required=True)
    ap.add_argument('--contact-scale', type=float, default=1.0)
    ap.add_argument('--workers', type=int, default=2)
    args = ap.parse_args(argv)
    seeds = ob.TUNE_SEEDS
    grid = [{'open': o, 'z': z, 'off': g} for o in OPENINGS for z in HEIGHTS
            for g in GAPS]
    tag = '' if args.contact_scale == 1.0 else '_x%g' % args.contact_scale
    with mp.Pool(args.workers) as pool:
        # stage 1
        jobs = [(n, p, s, TUNE_MU, 0, args.contact_scale)
                for n in ob.OBJECT_NAMES for p in grid
                for s in seeds[:STAGE1_SEEDS]]
        res = pool.map(run_cell, jobs, chunksize=8)
        score = {}
        for (n, p, *_), r in zip(jobs, res):
            score[(n, json.dumps(p, sort_keys=True))] = \
                score.get((n, json.dumps(p, sort_keys=True)), 0) + r
        best = {}
        for n in ob.OBJECT_NAMES:
            key = max((k for k in score if k[0] == n), key=lambda k: score[k])
            best[n] = json.loads(key[1])
            print(n, 'best', best[n], 'on tuning seeds %d/%d' % (
                score[key], STAGE1_SEEDS), flush=True)
        # stage 2
        jobs = [(n, best[n], s, mu, 0, args.contact_scale)
                for n in ob.OBJECT_NAMES for mu in FRICTIONS for s in seeds]
        res = pool.map(run_cell, jobs, chunksize=8)
        by_mu = {}
        for (n, _, s, mu, *_), r in zip(jobs, res):
            by_mu[(n, mu)] = by_mu.get((n, mu), 0) + r
        rows = [dict({'object': n, 'trials': len(seeds)},
                     **{'mu_%g' % mu: by_mu[(n, mu)] for mu in FRICTIONS},
                     params=json.dumps(best[n], sort_keys=True))
                for n in ob.OBJECT_NAMES]
        write('%s/grasp_bench_v2_contact_by_friction%s.csv' % (
            args.out_dir, tag), rows)
        for r in rows:
            print(r, flush=True)
        # stage 3
        jobs = [(n, best[n], s, TUNE_MU, a, args.contact_scale)
                for n in AIM_OBJECTS for a in AIM_MM for s in seeds]
        res = pool.map(run_cell, jobs, chunksize=8)
        by_aim = {}
        for (n, _, s, _, a, _), r in zip(jobs, res):
            by_aim[(n, a)] = by_aim.get((n, a), 0) + r
        rows = [dict({'object': n, 'trials': len(seeds)},
                     **{'aim_%dmm' % a: by_aim[(n, a)] for a in AIM_MM})
                for n in AIM_OBJECTS]
        write('%s/grasp_bench_v2_contact_by_aim%s.csv' % (
            args.out_dir, tag), rows)
        for r in rows:
            print(r, flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
