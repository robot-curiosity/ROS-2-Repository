"""R16: markdown tables from research/results/r16 (+ the dev baseline row).

    python3 research/r16_report.py          # TUNE table, TEST tables
    python3 research/r16_report.py tune      # also writes chosen_ms.txt
Intervals are over episodes (items per minute). SIM ONLY.
"""
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
from nav_bench import metrics as mt  # noqa: E402
from r14_pick import read  # noqa: E402

HERE = os.path.join(os.path.dirname(__file__), 'results')
R16 = os.path.join(HERE, 'r16')
POLICIES = ['nearest', 'tour', 'orient', 'row']
BASE = os.path.join(HERE, 'nav_bench_v2_dev_baseline_test.csv')


def tag(v):
    """File tag of a method name (as in r16_sweep.sh)."""
    return v.replace(':', '_').replace('=', '_').replace(',', '_')


def tune_rows():
    """[(ms, items/min, collected fraction)] from the TUNE files."""
    out = []
    for ms in (2, 3):
        f = os.path.join(R16, 'tune_order_nearest_ms_%d.csv' % ms)
        if os.path.exists(f):
            s = mt.summarize(read(f))
            out.append((ms, s['items_per_min'], s['frac_collected']))
    return out


def main():
    """Print the TUNE table and the TEST tables."""
    rows = tune_rows()
    print('TUNE (`order:nearest`, 2 seeds, 24 episodes each):\n')
    print('| min sightings | items/min | collected fraction |')
    print('|---|---|---|')
    for ms, ipm, fr in rows:
        print('| %d | %.2f | %.3f |' % (ms, ipm, fr))
    if rows:
        best = max(rows, key=lambda r: r[1])[0]
        print('\nShared setting (best on TUNE): ms=%d\n' % best)
        if 'tune' in sys.argv[1:]:
            with open(os.path.join(R16, 'chosen_ms.txt'), 'w') as fh:
                fh.write('%d\n' % best)
    ms = 2
    p = os.path.join(R16, 'chosen_ms.txt')
    if os.path.exists(p):
        ms = int(open(p).read().strip())
    data = {}
    if os.path.exists(BASE):
        data['dev_baseline (forgets, takes what it sees)'] = read(BASE)
    for pol in POLICIES:
        f = os.path.join(R16, 'test_%s.csv' % tag('order:%s,ms=%d' % (pol, ms)))
        if os.path.exists(f):
            data['order:%s' % pol] = read(f)
    print('| method | items/min (95%) | collected | false picks | distance m |'
          ' m per item | collisions | near miss | coverage |')
    print('|---|---|---|---|---|---|---|---|---|')
    for k, v in data.items():
        s = mt.summarize(v)
        per_item = sum(r['distance_m'] for r in v) / max(1, s['collected'])
        print('| %s | %.2f (%.2f-%.2f) | %d/%d = %.3f | %.1f | %.0f | %.1f |'
              ' %.1f | %.1f | %.2f |' % (
                  k, s['items_per_min'], s['ipm_lo'], s['ipm_hi'],
                  s['collected'], s['items'], s['frac_collected'],
                  s['false_picks'], s['distance_m'], per_item,
                  s['collisions'], s['near_misses'], s['coverage']))
    base_key = next(iter(data), None)
    if base_key:
        print('\nPaired difference in items/min against dev_baseline (same '
              'world and seed, mean over 120 episodes, 95%):\n')
        print('| method | mean difference | better | equal | worse |')
        print('|---|---|---|---|---|')
        base = {(r['layout'], r['litter'], r['seed']): r['items_per_min']
                for r in data[base_key]}
        for k, v in list(data.items())[1:]:
            d = [r['items_per_min'] - base[(r['layout'], r['litter'],
                                            r['seed'])] for r in v]
            m, lo, hi = mt.mean_ci(d)
            better = sum(x > 1e-9 for x in d) / len(d)
            worse = sum(x < -1e-9 for x in d) / len(d)
            print('| %s | %+.2f (%+.2f to %+.2f) | %.2f | %.2f | %.2f |' % (
                k, m, lo, hi, better, 1 - better - worse, worse))
    for key, title in (('layout', 'layout'), ('litter', 'litter set')):
        if not data:
            break
        names = sorted({r[key] for r in next(iter(data.values()))})
        print('\nItems per minute by %s (mean, 95%% over episodes):\n' % title)
        print('| method | ' + ' | '.join(names) + ' |')
        print('|---|' + '---|' * len(names))
        for k, v in data.items():
            cells = []
            for n in names:
                m, lo, hi = mt.mean_ci([r['items_per_min'] for r in v
                                        if r[key] == n])
                cells.append('%.2f (%.2f-%.2f)' % (m, lo, hi))
            print('| %s | %s |' % (k, ' | '.join(cells)))


if __name__ == '__main__':
    main()
