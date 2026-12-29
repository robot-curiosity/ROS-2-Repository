"""R20: markdown tables from research/results/r20.

    python3 research/r20_report.py [tune|test] > research/results/r20/tables.md
SIM ONLY. Intervals on per-episode numbers are normal-approximation 95
percent over the 120 episodes; paired differences pair the same
(layout, litter, seed) with the ``odom`` row.
"""
import csv
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
from nav_bench import metrics as mt  # noqa: E402

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'results',
                   'r20')
MODES = ('odom', 'gyro', 'gps', 'gyro+gps', 'gyro+tags', 'gyro+tags8',
         'gyro+gps+tags', 'vo', 'gyro+vo')
# What Bryan has (docs/TODO.md and the task: GPS/IMU are on the robot list).
OWNED = {
    'odom': 'yes (encoders)', 'gyro': 'IMU listed; model TODO: Bryan',
    'gps': 'GPS listed; model TODO: Bryan',
    'tags': 'NO: print and survey tags',
    'vo': 'camera yes; the algorithm and Pi 5 cost NOT built or timed',
}


def read(phase, mode):
    """Rows of one CSV, numbers converted; None if the file is missing."""
    path = os.path.join(OUT, '%s_trk_%s.csv' % (phase, mode.replace('+', '_')))
    if not os.path.exists(path):
        return None
    rows = []
    with open(path) as fh:
        for r in csv.DictReader(fh):
            for k, v in r.items():
                try:
                    r[k] = float(v)
                except ValueError:
                    pass
            rows.append(r)
    return rows


def key(r):
    """Pairing key of an episode."""
    return (r['layout'], r['litter'], int(r['seed']))


def col(rows, name):
    """Mean and interval of a column."""
    return mt.mean_ci([r[name] for r in rows])


def paired(rows, base, name):
    """Mean difference rows - base over matching episodes, with interval."""
    b = {key(r): r[name] for r in base}
    d = [r[name] - b[key(r)] for r in rows if key(r) in b]
    return mt.mean_ci(d)


def fmt(t, nd=2):
    """'m (lo-hi)'."""
    return '%.*f (%.*f-%.*f)' % (nd, t[0], nd, t[1], nd, t[2])


def main(phase='test'):
    """Print the tables."""
    data = {m: read(phase, m) for m in MODES}
    data = {m: r for m, r in data.items() if r}
    base = data.get('odom')
    print('### R20 position tracking, %s seeds (SIM ONLY)\n' % phase)
    print('| Source | items/min | collected / items (Wilson) | paired change '
          'in items/min vs odom | coverage | collisions/episode |')
    print('|---|---|---|---|---|---|')
    for m, rows in data.items():
        s = mt.summarize(rows)
        pc = '-' if m == 'odom' else fmt(paired(rows, base, 'items_per_min'))
        print('| %s | %s | %d / %d = %.2f (%.2f-%.2f) | %s | %.2f | %.1f |' % (
            m, fmt(col(rows, 'items_per_min')), s['collected'], s['items'],
            s['frac_collected'], s['frac_lo'], s['frac_hi'], pc,
            s['coverage'], s['collisions']))
    print('\n| Source | mean position error m | max m | final m | mean yaw '
          'error deg | return error after 30 s | 60 s | 120 s | 300 s |')
    print('|---|---|---|---|---|---|---|---|---|')
    for m, rows in data.items():
        print('| %s | %s | %.2f | %.2f | %.1f | %s | %s | %s | %s |' % (
            m, fmt(col(rows, 'pose_err_mean_m')),
            sum(r['pose_err_max_m'] for r in rows) / len(rows),
            sum(r['pose_err_final_m'] for r in rows) / len(rows),
            sum(r['yaw_err_mean_deg'] for r in rows) / len(rows),
            fmt(col(rows, 'return_err_30s_m')),
            fmt(col(rows, 'return_err_60s_m')),
            fmt(col(rows, 'return_err_120s_m')),
            fmt(col(rows, 'return_err_300s_m'))))
    print('\n| Source | mean position error m by layout: open_yard / '
          'yard_obstacles / walls_corners / corridor |')
    print('|---|---|')
    for m, rows in data.items():
        cells = []
        for lay in ('open_yard', 'yard_obstacles', 'walls_corners',
                    'corridor'):
            sub = [r['pose_err_mean_m'] for r in rows if r['layout'] == lay]
            cells.append('%.2f' % (sum(sub) / len(sub)) if sub else '-')
        print('| %s | %s |' % (m, ' / '.join(cells)))
    print('\nHardware (what Bryan has):')
    for k, v in OWNED.items():
        print('* %s: %s' % (k, v))


if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else 'test')
