"""R8 sweep: four trajectory generators on four arm tasks (SIM ONLY).

    export PYTHONPATH=research:src/trash_vision
    python3 -m trajectory.run --out research/results/r8_trajectory.csv

Tasks (every end pose comes from IK, so a straight Cartesian line is a fair
question; ``hover`` is not used because it is not an IK pose):

* ``approach``: a ready pose over the shelf (gripper frame x 0.50, y 0,
  z 0.30, pitch 60) to the pre-grasp pose (10 cm above the grasp).
* ``descend``: pre-grasp to grasp (10 cm straight down).
* ``lift``: grasp to the lift pose (15 cm straight up), item in the gripper.
* ``carry``: a raised pose 0.30 m above the floor over a 4 x 5 grid (x 0.41-0.56,
  |y| <= 0.10; pitch 90, 75, 60 or 45, whichever has IK, the arm cannot hold
  the gripper that high further out) to the nearest collision-free release pose over
  the bag mouth, item in the gripper. Needs a bin. The bin layouts are
  ILLUSTRATIVE, not the real robot: no real bin position is on any branch, and
  the arm only reaches a bag mouth when the front rail is at x 0.58 m with a
  low rim (0.22 m), see RESULTS.md M6; such a bin overlaps the pick zone, so the
  carry starts above the rim.

Pick points: 3 x 3 over the pick zone (x 0.35, 0.47, 0.56; y -0.20, 0, 0.20).
Layouts: ``none`` (shelf and mast only, bin 5 m away), ``bin58`` (front rail
x 0.58 m, top 0.22 m, no hoop) and ``bin58_hoop`` (the same with a hoop 0.05 m
above the rim; its height is assumed).
"""
import argparse
import csv

import numpy as np

from shelf_tolerance import frame as fr
from shelf_tolerance import route as rt
from trajectory import traj as tj

PICK_XS = (0.35, 0.47, 0.56)
PICK_YS = (-0.20, 0.0, 0.20)
LAYOUTS = {
    'none': dict(rail_x=5.0, rail_top_z=0.30, hoop_rise=0.0),
    'bin58': dict(rail_x=0.58, rail_top_z=0.22, hoop_rise=0.0),
    'bin58_hoop': dict(rail_x=0.58, rail_top_z=0.22, hoop_rise=0.05),
}
SHELF_MM = 200.5
CARRY_Z = 0.30
CARRY_XS = (0.41, 0.47, 0.53, 0.56)
CARRY_YS = (-0.10, -0.05, 0.0, 0.05, 0.10)
READY = ([0.50, 0.0, 0.30], 60, 0)


def tasks_for(layout, judge, shelf_z):
    """List of (task, point, qa, qb, payload, carry) for one layout."""
    out = []
    ready = None
    with tj.mount_for(shelf_z):
        ready = tj.ik.solve(*READY, guess=[0, 40, 40, 0])
        if layout == 'none':
            for x in PICK_XS:
                for y in PICK_YS:
                    plan = rt.pick_plan(shelf_z, x, y)
                    if plan is None or ready is None:
                        continue
                    _, qp, qg, ql = plan
                    out.append(('approach', (x, y), ready, qp, False, False))
                    out.append(('descend', (x, y), qp, qg, False, False))
                    out.append(('lift', (x, y), qg, ql, True, True))
        else:
            p = judge.chk.params
            rel, _ = rt.release_poses(judge.chk, fr.release_targets(p))
            for x in CARRY_XS:
                for y in CARRY_YS:
                    ql = None
                    with tj.mount_for(shelf_z):
                        for pitch in (90, 75, 60, 45):
                            ql = tj.ik.solve([x, y, CARRY_Z], pitch, 0, guess=[0, 30, 30, 0])
                            if ql is not None:
                                break
                    if ql is None or not rel or judge.chk.hits(ql, True):
                        continue
                    ql = np.asarray(ql, float)
                    best = min(rel, key=lambda r: float(np.linalg.norm(r[2][:5] - ql[:5])))
                    out.append(('carry', (x, y), list(ql), list(best[2]), True, True))
    return out


def sweep(layouts, seed=1, log=None):
    rows = []
    shelf_z = fr.shelf_z_m(SHELF_MM)
    for name in layouts:
        params = fr.FrameParams(shelf_z=shelf_z, **LAYOUTS[name])
        judge = tj.Judge(params)
        tasks = tasks_for(name, judge, shelf_z)
        if log:
            log('%s: %d tasks' % (name, len(tasks)))
        for k, (task, pt, qa, qb, payload, carry) in enumerate(tasks):
            with tj.mount_for(shelf_z):
                for method in tj.METHODS:
                    rng = np.random.default_rng([seed, k, len(method)])
                    r = tj.run_method(method, judge, qa, qb, payload, carry, rng)
                    r.update({'layout': name, 'task': task, 'x': pt[0], 'y': pt[1]})
                    rows.append(r)
    return rows


def write(path, rows):
    keys = []
    for r in rows:
        for k in r:
            if k not in keys:
                keys.append(k)
    lead = ['layout', 'task', 'x', 'y', 'method']
    keys = lead + [k for k in keys if k not in lead]
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        for r in rows:
            w.writerow({k: (round(v, 4) if isinstance(v, float) else v)
                        for k, v in r.items()})


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--layouts', default=','.join(LAYOUTS))
    ap.add_argument('--line-tol', type=float, default=tj.LINE_TOL_M,
                    help='IK tolerance (m) at each Cartesian line point')
    a = ap.parse_args(argv)
    tj.LINE_TOL_M = a.line_tol
    rows = sweep(a.layouts.split(','), log=print)
    write(a.out, rows)
    print('wrote %d rows to %s' % (len(rows), a.out))


if __name__ == '__main__':
    main()
