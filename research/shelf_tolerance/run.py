"""M6 sweep: shelf height x rail height x bin position (SIM ONLY).

    PYTHONPATH=research:src/trash_vision python3 -m shelf_tolerance.run \\
        --out research/results/shelf_tolerance_v1.csv

One row per pickup request (25 floor points over the pick zone) per setting.
Kinematic checks only (no dynamics): "route found" means a collision-free
joint-space route exists for: pre-grasp -> grasp, lift with the payload, travel
(RRT-Connect, 400 iterations, seed fixed) to a release pose over the bag mouth.
"""
import argparse
import csv
import sys

import numpy as np

from grasp_bench.metrics import wilson
from shelf_tolerance import frame as fr
from shelf_tolerance import route as rt

# Bin position = x of the front rail's outer face. A is the cube centred on
# base_link (STATE.md/ROBOT_GEOMETRY.md numbers); C and D are ILLUSTRATIVE
# layouts moved forward until the bag mouth falls inside the arm's pan range.
LAYOUTS = {'A_centred': 0.21, 'C_fwd35': 0.35, 'D_fwd40': 0.40}
RAIL_TOPS = (0.22, 0.25, 0.30)


def sweep(shelves_mm, rails, layouts, targets, seed=1, log=None):
    """List of ``RouteResult`` for every combination."""
    rows = []
    plans = {}
    for mm in shelves_mm:
        for (x, y) in targets:
            plans[(mm, x, y)] = rt.pick_plan(fr.shelf_z_m(mm), x, y)
    for lname in layouts:
        for rail in rails:
            for mm in shelves_mm:
                p = fr.FrameParams(shelf_z=fr.shelf_z_m(mm), rail_top_z=rail,
                                   rail_x=LAYOUTS[lname])
                chk = rt.Checker(p)
                rel, solved = rt.release_poses(chk, fr.release_targets(p))
                rng = np.random.default_rng([seed, int(mm * 10), int(rail * 1000)])
                if log:
                    log('%s rail %.2f shelf %.1f: release poses free %d (IK %d)'
                        % (lname, rail, mm, len(rel), solved))
                for (x, y) in targets:
                    r = rt.route(chk, plans[(mm, x, y)], rel, rng, x, y)
                    r.layout = lname
                    rows.append(r)
    return rows


def summarize(rows):
    """Per (layout, rail, shelf): successes, trials, Wilson interval, step counts."""
    out = {}
    for r in rows:
        k = (r.layout, r.rail_top_m, r.shelf_mm)
        out.setdefault(k, []).append(r)
    table = []
    for k, rs in sorted(out.items()):
        n, ok = len(rs), sum(r.ok for r in rs)
        lo, hi = wilson(ok, n)
        steps = {s: sum(r.failed_step == s for r in rs)
                 for s in ('pickup', 'lift', 'release', 'travel')}
        bx, bf = fr.best_parking_x(rs)
        table.append({'layout': k[0], 'rail_top_m': k[1], 'shelf_mm': k[2],
                      'ok': ok, 'n': n, 'rate': round(ok / n, 3),
                      'ci_lo': round(lo, 3), 'ci_hi': round(hi, 3),
                      'fail_pickup': steps['pickup'], 'fail_lift': steps['lift'],
                      'fail_release': steps['release'],
                      'fail_travel': steps['travel'],
                      'best_x_m': bx, 'best_x_rate': round(bf, 2)})
    return table


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--summary', default='')
    ap.add_argument('--shelves', default=','.join(str(h) for h in fr.SHELF_HEIGHTS_MM))
    ap.add_argument('--rails', default=','.join(str(r) for r in RAIL_TOPS))
    ap.add_argument('--layouts', default=','.join(LAYOUTS))
    ap.add_argument('--seed', type=int, default=1)
    a = ap.parse_args(argv)
    shelves = [float(v) for v in a.shelves.split(',')]
    rails = [float(v) for v in a.rails.split(',')]
    layouts = a.layouts.split(',')
    rows = sweep(shelves, rails, layouts, fr.pick_targets(), a.seed,
                 log=lambda m: print(m, file=sys.stderr, flush=True))
    with open(a.out, 'w', newline='') as f:
        w = None
        for r in rows:
            d = dict(r.row(), layout=r.layout)
            if w is None:
                w = csv.DictWriter(f, fieldnames=list(d))
                w.writeheader()
            w.writerow(d)
    table = summarize(rows)
    path = a.summary or a.out.replace('.csv', '_summary.csv')
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(table[0]))
        w.writeheader()
        w.writerows(table)
    for t in table:
        print(t['layout'], t['rail_top_m'], t['shelf_mm'], '%d/%d' % (t['ok'], t['n']),
              'pickup', t['fail_pickup'], 'lift', t['fail_lift'],
              'release', t['fail_release'], 'travel', t['fail_travel'])


if __name__ == '__main__':
    main()
