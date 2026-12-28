"""R15: markdown tables from research/results/r15 (+ the R14 and dev rows).

    python3 research/r15_report.py
Intervals are over episodes (items per minute). SIM ONLY.
"""
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
from nav_bench import metrics as mt  # noqa: E402
from r14_pick import read  # noqa: E402

HERE = os.path.join(os.path.dirname(__file__), 'results')
R15 = os.path.join(HERE, 'r15')
VARIANTS = ['belief', 'belief:find=4', 'belief:scan=1',
            'belief:find=4,scan=1', 'belief:edge=2']
ROWS = [('dev_baseline', os.path.join(HERE,
                                      'nav_bench_v2_dev_baseline_test.csv')),
        ('expanding_square (R14)', os.path.join(HERE, 'r14',
                                                'test_expanding_square.csv')),
        ('frontier (R14)', os.path.join(HERE, 'r14', 'test_frontier.csv'))]


def tag(v):
    """File tag of a variant name (as in r15_sweep.sh)."""
    return v.replace(':', '_').replace('=', '_').replace(',', '_')


def tune_table():
    """Rows (variant, items/min, collected fraction) from the TUNE files."""
    out = []
    for v in VARIANTS:
        f = os.path.join(R15, 'tune_%s.csv' % tag(v))
        if os.path.exists(f):
            s = mt.summarize(read(f))
            out.append((v, s['items_per_min'], s['frac_collected']))
    return out


def best_candidate():
    """The best of the four candidates (not the edge test) on TUNE."""
    cands = [t for t in tune_table() if 'edge' not in t[0]]
    return max(cands, key=lambda t: t[1])[0] if cands else None


def main():
    """Print the TUNE, overall and per-layout/litter tables."""
    print('TUNE (2 seeds, 24 episodes each):\n')
    print('| variant | items/min | collected fraction |')
    print('|---|---|---|')
    for v, ipm, fr in tune_table():
        print('| %s | %.2f | %.3f |' % (v, ipm, fr))
    print('\nHeadline variant (best candidate on TUNE): %s\n' % best_candidate())
    rows = {k: read(f) for k, f in ROWS if os.path.exists(f)}
    for v in VARIANTS:
        f = os.path.join(R15, 'test_%s.csv' % tag(v))
        if os.path.exists(f):
            rows[v] = read(f)
    print('| method | items/min (95%) | collected | coverage | outside s |'
          ' distance m | turning rad | collisions | near miss | final err m |')
    print('|---|---|---|---|---|---|---|---|---|---|')
    for k, v in rows.items():
        s = mt.summarize(v)
        print('| %s | %.2f (%.2f-%.2f) | %d/%d = %.3f | %.2f | %.0f | %.0f |'
              ' %.0f | %.1f | %.1f | %.1f |' % (
                  k, s['items_per_min'], s['ipm_lo'], s['ipm_hi'],
                  s['collected'], s['items'], s['frac_collected'],
                  s['coverage'], s['time_outside_s'], s['distance_m'],
                  s['turning_rad'], s['collisions'], s['near_misses'],
                  s['final_pos_error_m']))
    for key, title in (('layout', 'layout'), ('litter', 'litter set')):
        names = sorted({r[key] for r in next(iter(rows.values()))})
        print('\nItems per minute by %s (mean, 95%% over episodes):\n' % title)
        print('| method | ' + ' | '.join(names) + ' |')
        print('|---|' + '---|' * len(names))
        for k, v in rows.items():
            cells = []
            for n in names:
                m, lo, hi = mt.mean_ci([r['items_per_min'] for r in v
                                        if r[key] == n])
                cells.append('%.2f (%.2f-%.2f)' % (m, lo, hi))
            print('| %s | %s |' % (k, ' | '.join(cells)))


if __name__ == '__main__':
    main()
