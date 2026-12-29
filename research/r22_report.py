"""R22: markdown tables from research/results/r22 and the single-layer rows.

    python3 research/r22_report.py [tune|test] > research/results/r22/tables.md
SIM ONLY. Intervals on per-episode numbers are normal-approximation 95
percent over the 120 episodes; paired differences pair the same
(layout, litter, seed) with the chosen reference row. The single-layer rows
are the TEST CSVs of R14, R16, R17, R19 and R20 (same bench version, same
seeds, nothing rerun).
"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
from nav_bench import metrics as mt  # noqa: E402
from r14_pick import read  # noqa: E402
from r19_report import r4_success  # noqa: E402
from r19_pick import STAND, pick_points  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
RES = os.path.join(HERE, 'results')
OUT = os.path.join(RES, 'r22')
REF_OLD = os.path.join(RES, 'nav_bench_v2_dev_baseline_test.csv')

# (label, file relative to results/) one layer at a time on dev
SINGLE = (
    ('pose: gyro (R20)', 'r20/test_trk_gyro.csv'),
    ('search: expanding square (R14)', 'r14/test_expanding_square.csv'),
    ('order: nearest, 2 sightings (R16)', 'r16/test_order_nearest_ms_2.csv'),
    ('avoid: potential field, 2 s memory (R17)',
     'r17/test_local_potfield_k_rep_0.016_mem_2.csv'),
    ('approach: tight stop rule, lat=1 (R19)',
     'r19/test_appr_dev_lat_1_tolx_0.01_ltol_0.015.csv'),
)
STACK = (
    ('FULL stack', 'full'),
    ('full without pose (odom)', 'no_pose'),
    ('full without search (dev lawnmower)', 'no_search'),
    ('full without order (no item memory)', 'no_order'),
    ('full without avoidance (dev rules)', 'no_avoid'),
    ('full without approach (dev tolerances)', 'no_appr'),
    ('full with belief search instead of square', 'belief'),
)


def key(r):
    """Pairing key of an episode."""
    return (r['layout'], r['litter'], int(r['seed']))


def col(rows, name):
    """Mean and interval of a column."""
    return mt.mean_ci([r[name] for r in rows])


def paired(rows, base, fn):
    """Mean of fn(row) - fn(base row) over matching episodes, with interval."""
    b = {key(r): fn(r) for r in base}
    return mt.mean_ci([fn(r) - b[key(r)] for r in rows if key(r) in b])


def fmt(t, nd=2):
    """'m (lo-hi)'; '-' when there is no number."""
    if t[0] != t[0]:
        return '-'
    return '%.*f (%.*f-%.*f)' % (nd, t[0], nd, t[1], nd, t[2])


def grasp_ub(row):
    """Items per minute if every pick succeeded with the R4 yaw-aligned
    first-try rate for its position error (UPPER bound: oracle yaw, no
    retries, picks on a false detection count as zero)."""
    if 'pick_errors' not in row:
        return float('nan')
    pts = pick_points([row])
    s = sum(r4_success(math.hypot(x - STAND[0], y - STAND[1]))
            for x, y in pts)
    return s / (row['duration_s'] / 60.0) if 'duration_s' in row else \
        s / 10.0


def table(title, rows_by_label):
    """One markdown table; entries are (label, rows, reference rows)."""
    print('### %s\n' % title)
    print('| Row | items/min | collected / items (Wilson) | paired change in '
          'items/min vs its dev row | grasp-adjusted items/min (upper '
          'bound) | collisions/ep | false picks/ep | coverage |')
    print('|---|---|---|---|---|---|---|---|')
    for label, rows, ref in rows_by_label:
        s = mt.summarize(rows)
        pc = '-' if rows is ref else fmt(paired(
            rows, ref, lambda r: r['items_per_min']))
        print('| %s | %s | %d / %d = %.2f (%.2f-%.2f) | %s | %s | %.1f | '
              '%.1f | %.2f |' % (
                  label, fmt(col(rows, 'items_per_min')), s['collected'],
                  s['items'], s['frac_collected'], s['frac_lo'],
                  s['frac_hi'], pc,
                  fmt(mt.mean_ci([grasp_ub(r) for r in rows])), s['collisions'],
                  sum(r['false_picks'] for r in rows) / len(rows),
                  s['coverage']))
    print()


def main(phase='test'):
    """Print the tables."""
    base = None
    if phase == 'test':
        base = read(os.path.join(OUT, 'test_dev.csv'))
        old = read(REF_OLD)
    stack = {}
    for label, tag in STACK:
        path = os.path.join(OUT, '%s_%s.csv' % (phase, tag))
        if os.path.exists(path):
            stack[tag] = (label, read(path))
    if not stack:
        raise SystemExit('no %s rows in %s' % (phase, OUT))
    if phase == 'test':
        rows = [('dev_baseline, rerun now (the reference for the stack '
                 'rows)', base, base)]
        for label, rel in SINGLE:
            p = os.path.join(RES, rel)
            if os.path.exists(p):
                # earlier items: their own dev row (older code state)
                ref = base if rel.startswith(('r19', 'r20')) else old
                rows.append((label + ', alone on dev, as run in its own item',
                             read(p), ref))
        rows += [(stack[t][0], stack[t][1], base) for _, t in STACK
                 if t in stack]
        table('R22 end to end, TEST seeds (SIM ONLY)', rows)
        full = stack.get('full')
        if full:
            print('### What each layer adds INSIDE the stack (full minus the '
                  'row without it; paired, items/min, SIM ONLY)\n')
            print('| Layer | full - without it | alone on dev (vs dev) |')
            print('|---|---|---|')
            names = {'no_pose': 'pose: gyro', 'no_search': 'search: square',
                     'no_order': 'order: nearest', 'no_avoid':
                     'avoid: potfield', 'no_appr': 'approach: tight'}
            alone = {k: lab for k, lab in zip(
                ('no_pose', 'no_search', 'no_order', 'no_avoid', 'no_appr'),
                (lab for lab, _ in SINGLE))}
            files = dict(zip(alone, (p for _, p in SINGLE)))
            for k, nm in names.items():
                if k not in stack:
                    continue
                inside = paired(full[1], stack[k][1],
                                lambda r: r['items_per_min'])
                p = os.path.join(RES, files[k])
                ref = base if files[k].startswith(('r19', 'r20')) else old
                solo = fmt(paired(read(p), ref, lambda r: r['items_per_min'])
                           ) if os.path.exists(p) else '-'
                print('| %s | %s | %s |' % (nm, fmt(inside), solo))
            print()
        if full:
            print('### The full stack against each layer alone on dev '
                  '(paired, items/min, SIM ONLY)\n')
            print('| Layer alone | full - that row |')
            print('|---|---|')
            for label, rel in SINGLE:
                p = os.path.join(RES, rel)
                if os.path.exists(p):
                    print('| %s | %s |' % (label, fmt(paired(
                        full[1], read(p), lambda r: r['items_per_min']))))
            print()
        print('### Per layout, items/min (mean over 30 episodes each)\n')
        print('| Row | open_yard | yard_obstacles | walls_corners | corridor |')
        print('|---|---|---|---|---|')
        for label, rws in [('dev_baseline', base)] + [
                stack[t] for _, t in STACK if t in stack][:1]:
            cells = []
            for lay in ('open_yard', 'yard_obstacles', 'walls_corners',
                        'corridor'):
                v = [r['items_per_min'] for r in rws if r['layout'] == lay]
                cells.append('%.2f' % (sum(v) / len(v)))
            print('| %s | %s |' % (label, ' | '.join(cells)))
    else:
        print('### R22 TUNE sanity rows (2 seeds, SIM ONLY)\n')
        for _, (label, rws) in stack.items():
            print('* %s: %s items/min' % (label, fmt(col(rws, 'items_per_min'))))


if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else 'test')
