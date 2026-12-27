"""R14: markdown tables from research/results/r14/test_*.csv (+ the dev row).

    python3 research/r14_report.py > /dev/stdout
Intervals are over the 120 episodes (items per minute); 'items' is the pooled
Wilson interval, too narrow because items in one episode are correlated.
"""
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
from nav_bench import metrics as mt  # noqa: E402
from r14_pick import OUT, PATTERNS, read  # noqa: E402

DEV = os.path.join(os.path.dirname(__file__), 'results',
                   'nav_bench_v2_dev_baseline_test.csv')


def main():
    """Print the overall and per-layout tables."""
    rows = {'dev_baseline': read(DEV)}
    for p in PATTERNS:
        f = os.path.join(OUT, 'test_%s.csv' % p)
        if os.path.exists(f):
            rows[p] = read(f)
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
    layouts = sorted({r['layout'] for r in rows['dev_baseline']})
    print()
    print('Items per minute by layout (mean, 95% over 30 episodes):')
    print()
    print('| method | ' + ' | '.join(layouts) + ' |')
    print('|---|' + '---|' * len(layouts))
    for k, v in rows.items():
        cells = []
        for lay in layouts:
            m, lo, hi = mt.mean_ci([r['items_per_min'] for r in v
                                    if r['layout'] == lay])
            cells.append('%.2f (%.2f-%.2f)' % (m, lo, hi))
        print('| %s | %s |' % (k, ' | '.join(cells)))


if __name__ == '__main__':
    main()
