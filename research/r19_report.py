"""R19: markdown tables from research/results/r19.

    python3 research/r19_report.py > research/results/r19/tables.md
SIM ONLY. Intervals on items per minute are over episodes; shares of picks
use Wilson intervals over picks (picks in one episode are correlated, so
these are too narrow).
"""
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
from nav_bench import metrics as mt  # noqa: E402
from r14_pick import read  # noqa: E402
from r19_pick import (GRID, OUT, STAND, pick_points, tag,  # noqa: E402
                      test_rows)

# R4 `scripted_yaw_aligned` (ORACLE yaw), grasp_bench v2, first try, share of
# 420 episodes per position error: 0, 1, 2, 3 cm = 161, 113, 53, 34.
R4_CM = (0.0, 1.0, 2.0, 3.0)
R4_SUCCESS = (161 / 420, 113 / 420, 53 / 420, 34 / 420)


def r4_success(err_m):
    """R4 success at a position error, linear between its levels; beyond
    3 cm held at the 3 cm value (an UPPER bound: R4 has no data there)."""
    cm = err_m * 100.0
    if cm >= R4_CM[-1]:
        return R4_SUCCESS[-1]
    for k in range(len(R4_CM) - 1):
        if cm <= R4_CM[k + 1]:
            f = (cm - R4_CM[k]) / (R4_CM[k + 1] - R4_CM[k])
            return R4_SUCCESS[k] + f * (R4_SUCCESS[k + 1] - R4_SUCCESS[k])
    return R4_SUCCESS[-1]


def pick_stats(rows):
    """Numbers over the picks that had an item within 1 m."""
    pts = pick_points(rows)
    n = len(pts)
    if not n:
        return None
    ex = [x - STAND[0] for x, _ in pts]
    ey = [y - STAND[1] for _, y in pts]
    rad = sorted(math.hypot(a, b) for a, b in zip(ex, ey))
    window = sum(0.35 <= x <= 0.56 and abs(y) <= 0.10 for x, y in pts)
    return {
        'n': n, 'ex': sum(ex) / n, 'ey': sum(ey) / n,
        'rms': math.sqrt(sum(r * r for r in rad) / n),
        'median': rad[n // 2], 'p90': rad[min(n - 1, int(0.9 * n))],
        'within1': sum(r <= 0.01 for r in rad), 'within2': sum(
            r <= 0.02 for r in rad), 'within3': sum(r <= 0.03 for r in rad),
        'outside': n - window,
        'success_ub': sum(r4_success(r) for r in rad) / n,
    }


def fmt_share(k, n):
    """'0.42 (0.36-0.48)'."""
    lo, hi = mt.wilson(k, n)
    return '%.2f (%.2f-%.2f)' % (k / n, lo, hi)


def tune_table():
    """The TUNE table."""
    path = os.path.join(OUT, 'chosen.json')
    if not os.path.exists(path):
        return
    with open(path) as fh:
        chosen = json.load(fh)
    print('TUNE (first 2 TUNE seeds, 24 episodes per value, lat=1): RMS pick '
          'error in m, lower is better\n')
    print('| law | setting | values tried: RMS error m | chosen |')
    print('|---|---|---|---|')
    for law, (key, _) in GRID.items():
        c = chosen.get(law)
        if not c:
            continue
        tried = ', '.join('%s=%s: %.4f' % (key, k, v) for k, v in sorted(
            c['tune_rms_m'].items(), key=lambda kv: float(kv[0])))
        print('| %s | %s | %s | %s=%g |' % (law, key, tried, key,
                                             c['opt'][1]))
    g = chosen.get('relook_gate')
    if g:
        tried = ', '.join('gate=%s: %.4f' % (k, v) for k, v in sorted(
            g['tune_rms_m'].items(), key=lambda kv: float(kv[0])))
        print('| relook 3 | gate m | %s | gate=%g |' % (tried, g['opt']))


def paired(data, base_key):
    """Paired difference in items/min and false picks against one row."""
    if base_key not in data:
        return
    base = {(r['layout'], r['litter'], r['seed']): r
            for r in data[base_key][1]}
    print('\nPaired difference in items/min against %s (same world and '
          'seed):\n' % base_key)
    print('| row | items/min | false picks per episode |')
    print('|---|---|---|')
    for label, (_, rows) in data.items():
        if label == base_key:
            continue
        pairs = [(base[(r['layout'], r['litter'], r['seed'])], r)
                 for r in rows]
        d = [r['items_per_min'] - b['items_per_min'] for b, r in pairs]
        f = [r['false_picks'] - b['false_picks'] for b, r in pairs]
        m, lo, hi = mt.mean_ci(d)
        fm, flo, fhi = mt.mean_ci(f)
        print('| %s | %+.2f (%+.2f to %+.2f) | %+.2f (%+.2f to %+.2f) |'
              % (label, m, lo, hi, fm, flo, fhi))


def main():
    """Print every table that has data."""
    tune_table()
    data = {}
    for label, name in test_rows():
        f = os.path.join(OUT, 'test_%s.csv' % tag(name))
        if os.path.exists(f):
            data[label] = (name, read(f))
    if not data:
        return
    base_key = 'dev_baseline (lat=0)'
    print('\nTEST (10 TEST seeds, 120 episodes per row, run once; items/min '
          'with 95% over episodes):\n')
    print('| row | method name | items/min | collected | picks per episode '
          '| false picks per episode |')
    print('|---|---|---|---|---|---|')
    for label, (name, rows) in data.items():
        s = mt.summarize(rows)
        picks = sum(r['picks_started'] for r in rows) / len(rows)
        false = sum(r['false_picks'] for r in rows) / len(rows)
        print('| %s | `%s` | %.2f (%.2f-%.2f) | %d/%d | %.1f | %.1f |' % (
            label, name, s['items_per_min'], s['ipm_lo'], s['ipm_hi'],
            s['collected'], s['items'], picks, false))
    for base_key in (base_key, 'dev + seen_pose'):
        paired(data, base_key)
    print('\nPICK POSE ERROR: true item position in base_link when a pick '
          'finishes, against the stand-off point (0.48, 0), over picks with '
          'an item within 1 m (picks on a false detection are not in this '
          'table). ex = forward, ey = sideways (left +) mean in cm; radial '
          'error in cm; share within 1 / 2 / 3 cm; "R4 upper bound" = mean '
          'R4 `scripted_yaw_aligned` success at that radial error (held at '
          'the 3 cm value beyond 3 cm):\n')
    print('| row | picks | mean ex | mean ey | RMS | median | 90th pct | '
          '<= 1 cm | <= 2 cm | <= 3 cm | outside sim pick window | R4 upper '
          'bound |')
    print('|---|---|---|---|---|---|---|---|---|---|---|---|')
    for label, (_, rows) in data.items():
        st = pick_stats(rows)
        if st is None:
            continue
        n = st['n']
        print('| %s | %d | %+.1f | %+.1f | %.1f | %.1f | %.1f | %s | %s | %s '
              '| %d | %.3f |' % (
                  label, n, 100 * st['ex'], 100 * st['ey'], 100 * st['rms'],
                  100 * st['median'], 100 * st['p90'],
                  fmt_share(st['within1'], n), fmt_share(st['within2'], n),
                  fmt_share(st['within3'], n), st['outside'],
                  st['success_ub']))


if __name__ == '__main__':
    main()
