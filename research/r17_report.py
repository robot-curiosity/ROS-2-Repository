"""R17: markdown tables from research/results/r17 (+ the dev baseline row).

    python3 research/r17_report.py > research/results/r17/tables.md
Intervals are over episodes (items per minute) unless said otherwise. SIM ONLY.
"""
import json
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
from nav_bench import metrics as mt  # noqa: E402
from r14_pick import read  # noqa: E402
from r17_pick import (GRID, STRESS_GAP, STRESS_STALE, final_names,  # noqa: E402
                      stress_name, tag)

HERE = os.path.join(os.path.dirname(__file__), 'results')
R17 = os.path.join(HERE, 'r17')
BASE = os.path.join(HERE, 'nav_bench_v2_dev_baseline_test.csv')
OBSTACLE_LAYOUTS = ('yard_obstacles', 'walls_corners', 'corridor')


def fmt_ci(m, lo, hi):
    """'0.61 (0.54-0.68)'."""
    return '%.2f (%.2f-%.2f)' % (m, lo, hi)


def tune_tables(chosen):
    """TUNE tables: the planner setting, then the sonar memory."""
    print('TUNE, planner setting (first 2 TUNE seeds, 24 episodes each, '
          'sonar memory 0):\n')
    print('| planner | setting | values tried: items/min | chosen |')
    print('|---|---|---|---|')
    for planner, (key, _) in GRID.items():
        c = chosen.get(planner, {})
        tried = ', '.join('%s=%s: %.2f' % (key, k, v)
                          for k, v in sorted(c.get('tune', {}).items(),
                                             key=lambda kv: float(kv[0])))
        print('| %s | %s | %s | %s=%g |' % (
            planner, key, tried, key, c.get('opt', [key, float('nan')])[1]))
    print('\nTUNE, sonar memory (chosen setting, 2 TUNE seeds):\n')
    print('| planner | memory s: items/min | chosen memory s |')
    print('|---|---|---|')
    for planner in ['filter'] + list(GRID):
        c = chosen.get(planner, {})
        tried = ', '.join('%s: %.2f' % (k, v) for k, v in sorted(
            c.get('tune_mem', {}).items(), key=lambda kv: float(kv[0])))
        print('| %s | %s | %g |' % (planner, tried, c.get('mem', 0.0)))


def load_rows(prefix, names, base_path=None):
    """{label: rows} for the files that exist."""
    data = {}
    if base_path and os.path.exists(base_path):
        data['dev_baseline (dev rules)'] = read(base_path)
    for planner, name in names.items():
        f = os.path.join(R17, '%s_%s.csv' % (prefix, tag(name)))
        if os.path.exists(f):
            data[name.replace('local:', '')] = read(f)
    return data


def main_table(data):
    """Overall table."""
    print('| method | items/min (95%) | collected | collisions | near miss | '
          'distance m | coverage |')
    print('|---|---|---|---|---|---|---|')
    for k, v in data.items():
        s = mt.summarize(v)
        print('| %s | %s | %d/%d = %.3f | %.1f | %.1f | %.0f | %.2f |' % (
            k, fmt_ci(s['items_per_min'], s['ipm_lo'], s['ipm_hi']),
            s['collected'], s['items'], s['frac_collected'], s['collisions'],
            s['near_misses'], s['distance_m'], s['coverage']))


def paired(data, base_key=None):
    """Paired difference against a row, in items/min and collisions."""
    base_key = base_key or next(iter(data))
    base = {(r['layout'], r['litter'], r['seed']): r for r in data[base_key]}
    print('\nPaired difference against %s (same world and seed; mean over '
          'episodes, 95%%):\n' % base_key)
    print('| method | items/min | collisions per episode | better / equal / '
          'worse (items/min) |')
    print('|---|---|---|---|')
    for k, v in data.items():
        if k == base_key:
            continue
        keyed = [(base.get((r['layout'], r['litter'], r['seed'])), r)
                 for r in v]
        keyed = [(b, r) for b, r in keyed if b is not None]
        if not keyed:
            continue
        d = [r['items_per_min'] - b['items_per_min'] for b, r in keyed]
        c = [r['collisions'] - b['collisions'] for b, r in keyed]
        m, lo, hi = mt.mean_ci(d)
        cm, clo, chi = mt.mean_ci(c)
        better = sum(x > 1e-9 for x in d) / len(d)
        worse = sum(x < -1e-9 for x in d) / len(d)
        print('| %s | %+.2f (%+.2f to %+.2f) | %+.1f (%+.1f to %+.1f) | '
              '%.2f / %.2f / %.2f |' % (k, m, lo, hi, cm, clo, chi, better,
                                        1 - better - worse, worse))


def by_layout(data):
    """Items per minute and collisions per layout."""
    names = sorted({r['layout'] for r in next(iter(data.values()))})
    print('\nItems per minute (mean, 95% over episodes) by layout:\n')
    print('| method | ' + ' | '.join(names) + ' |')
    print('|---|' + '---|' * len(names))
    for k, v in data.items():
        cells = []
        for n in names:
            m, lo, hi = mt.mean_ci([r['items_per_min'] for r in v
                                    if r['layout'] == n])
            cells.append(fmt_ci(m, lo, hi))
        print('| %s | %s |' % (k, ' | '.join(cells)))
    print('\nCollisions per episode by layout (mean):\n')
    print('| method | ' + ' | '.join(names) + ' |')
    print('|---|' + '---|' * len(names))
    for k, v in data.items():
        cells = []
        for n in names:
            rows = [r['collisions'] for r in v if r['layout'] == n]
            cells.append('%.1f' % (sum(rows) / max(1, len(rows))))
        print('| %s | %s |' % (k, ' | '.join(cells)))


def main():
    """Print every table that has data."""
    chosen = {}
    cp = os.path.join(R17, 'chosen.json')
    if os.path.exists(cp):
        with open(cp) as fh:
            chosen = json.load(fh)
        tune_tables(chosen)
        names = final_names()
    else:
        return
    data = load_rows('test', names, BASE)
    if data:
        print('\nTEST (10 TEST seeds, 120 episodes per method, run once; '
              'collisions, near miss and distance are means per episode):\n')
        main_table(data)
        paired(data)
        control = next((k for k in data if k.startswith('filter')), None)
        if control:
            paired(data, control)
        by_layout(data)
    # Stress: the first 5 TEST seeds, so the dev row is recomputed from the
    # first 5 seeds of the same slow-sonar run.
    stress = load_rows('stress', {k: stress_name(v) for k, v in names.items()})
    stress = {k.replace(',stale=%g' % STRESS_STALE, ''): v
              for k, v in stress.items()}
    f = os.path.join(R17, 'stress_%s.csv' % tag(stress_name('dev_baseline')))
    if os.path.exists(f):
        stress = dict([('dev_baseline (dev rules)', read(f))]
                      + list(stress.items()))
    if stress:
        seeds5 = {r['seed'] for r in next(iter(stress.values()))}
        print('\nSLOWER SONAR CYCLE (settle gap %.2f s instead of 0.06 s, '
              'first 5 TEST seeds, 60 episodes per method); the same methods '
              'at the normal gap on the same 5 seeds in brackets:\n'
              % STRESS_GAP)
        print('| method | items/min slow (95%) | at normal gap | collisions '
              'slow | at normal gap |')
        print('|---|---|---|---|---|')
        normal = dict(load_rows('test', names, BASE))
        for k, v in stress.items():
            s = mt.summarize(v)
            nv = [r for r in normal.get(k, []) if r['seed'] in seeds5]
            ns = mt.summarize(nv) if nv else None
            print('| %s | %s | %s | %.1f | %s |' % (
                k, fmt_ci(s['items_per_min'], s['ipm_lo'], s['ipm_hi']),
                ('%.2f' % ns['items_per_min']) if ns else '-',
                s['collisions'],
                ('%.1f' % ns['collisions']) if ns else '-'))


if __name__ == '__main__':
    main()
