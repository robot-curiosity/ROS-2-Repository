"""Summary tables of the M4 runs from their CSVs (SIM ONLY).

    PYTHONPATH=research python3 -m grasp_bench.m4_table research/results

Reads ``grasp_bench_v2_m4_<method>_<set>_<setting>.csv`` (written by
``m4_sweep.sh``) and, when present, the CSVs of ``m4_his_sim.py``. Prints
markdown and writes ``grasp_bench_v2_m4_summary.csv``. Every number comes from
those files.
"""
import csv
import glob
import os
import sys

from grasp_bench import metrics as mt
from grasp_bench import run_cases as rc

PREFIX = 'grasp_bench_v2_m4_'
METHODS = ('scripted_yaw_aligned', 'christopher_mask')
SETS = ('full', 'small')
SETTINGS = (
    ('none_0mm', '0 mm'),
    ('per_trial_5mm', '5 mm per trial'),
    ('per_frame_5mm', '5 mm per frame x5'),
    ('per_frame_5mm_open56', '5 mm per frame, open 56 (his 0.9 rad)'),
    ('per_frame_5mm_mu0.55', 'friction 0.55 (his set)'),
    ('per_frame_5mm_mu0.85', 'friction 0.85 (his set)'),
    ('per_frame_5mm_mu1.2', 'friction 1.2 (his set)'),
    ('per_frame_5mm_open100_mu0.2', 'friction 0.2, open 100'),
    ('per_frame_5mm_open100_mu0.3', 'friction 0.3, open 100'),
    ('per_frame_5mm_open100_mu0.4', 'friction 0.4, open 100'),
)


def parse_name(base):
    """``(method, set, setting)`` of a file name without prefix, or None."""
    for m in METHODS:
        for s in SETS:
            head = '%s_%s_' % (m, s)
            if base.startswith(head):
                return m, s, base[len(head):]
    return None


def load(folder):
    """{(method, set, setting): attempt rows}."""
    out = {}
    for path in sorted(glob.glob(os.path.join(folder, PREFIX + '*.csv'))):
        base = os.path.basename(path)[len(PREFIX):-4]
        key = parse_name(base)
        if key:
            with open(path, newline='') as fh:
                out[key] = list(csv.DictReader(fh))
    return out


def cell(rows):
    """(first, any, n, first ci, any ci, attempted) of attempt rows."""
    s = rc.summarize(rows)['all']
    return s


def fmt(c, key):
    lo, hi = c[key + '_ci']
    return '%d (%.2f-%.2f)' % (c['first' if key == 'first' else 'any'], lo, hi)


def overlap(a, b):
    """True when two (lo, hi) intervals overlap."""
    return a[0] <= b[1] and b[0] <= a[1]


def table(data):
    """(markdown, csv rows) for every (set, setting) with both methods."""
    lines = ['| Set | Setting | Method | First try of 150 | With retries | '
             'Attempted | Intervals overlap? |', '|---|---|---|---|---|---|---|']
    rows = []
    for s in SETS:
        for tag, label in SETTINGS:
            cells = {m: cell(data[(m, s, tag)]) for m in METHODS
                     if (m, s, tag) in data}
            if not cells:
                continue
            both = len(cells) == 2
            same = overlap(cells[METHODS[0]]['first_ci'],
                           cells[METHODS[1]]['first_ci']) if both else None
            for m, c in cells.items():
                lines.append('| %s | %s | %s | %s | %s | %d | %s |' % (
                    s, label, m, fmt(c, 'first'), fmt(c, 'any'),
                    c['attempted'],
                    '' if same is None else ('yes' if same else 'NO')))
                rows.append({'set': s, 'setting': tag, 'method': m,
                             'n': c['n'], 'first': c['first'],
                             'any': c['any'], 'attempted': c['attempted']})
    return '\n'.join(lines), rows


def by_object(data, tag='per_frame_5mm'):
    """Text: first try / with retries per object for both methods."""
    lines = []
    for s in SETS:
        for m in METHODS:
            if (m, s, tag) not in data:
                continue
            res = rc.summarize(data[(m, s, tag)])
            lines.append('%s, %s set, %s:' % (m, s, tag))
            for name, c in res['by_object'].items():
                lines.append('  %-13s %2d / %2d of %2d' % (
                    name, c['first'], c['any'], c['n']))
    return '\n'.join(lines)


def his_sim_rows(folder):
    """Rows (dict) of the his-sim CSVs: friction label, n, first, any."""
    out = []
    for path in sorted(glob.glob(os.path.join(folder, PREFIX +
                                              '*_planner_his_sim_*.csv'))):
        if path.endswith('.rerun'):
            continue
        with open(path, newline='') as fh:
            r = list(csv.DictReader(fh))
        n = len(r)
        first = sum(int(x['first_try']) for x in r)
        anyk = sum(int(x['with_retries']) for x in r)
        out.append({'file': os.path.basename(path), 'n': n, 'first': first,
                    'any': anyk, 'first_ci': mt.wilson(first, n),
                    'any_ci': mt.wilson(anyk, n)})
    return out


def main(argv=None):
    """Print the tables for the folder given as the first argument."""
    folder = (argv or sys.argv[1:] or ['research/results'])[0]
    data = load(folder)
    text, rows = table(data)
    print(text)
    print()
    print(by_object(data))
    his = his_sim_rows(folder)
    if his:
        print()
        for h in his:
            print('%s: n %d first %d (%.2f-%.2f) with retries %d (%.2f-%.2f)'
                  % (h['file'], h['n'], h['first'], h['first_ci'][0],
                     h['first_ci'][1], h['any'], h['any_ci'][0],
                     h['any_ci'][1]))
    with open(os.path.join(folder, PREFIX + 'summary.csv'), 'w',
              newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=['set', 'setting', 'method', 'n',
                                           'first', 'any', 'attempted'])
        w.writeheader()
        w.writerows(rows)
    return 0


if __name__ == '__main__':
    sys.exit(main())
