"""R18: choose the TUNE winners and print the tables (SIM ONLY).

    python3 research/r18_report.py chosen   # method names to run on TEST
    python3 research/r18_report.py          # markdown tables
Intervals are over episodes (items per minute) unless said otherwise.
"""
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
from nav_bench import metrics as mt  # noqa: E402
from r14_pick import read  # noqa: E402
from r17_report import fmt_ci, paired  # noqa: E402

HERE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'results')
R18 = os.path.join(HERE, 'r18')
R17 = os.path.join(HERE, 'r17')
BASE = os.path.join(HERE, 'nav_bench_v2_dev_baseline_test.csv')
POT = os.path.join(R17, 'test_local_potfield_k_rep_0.016_mem_2.csv')
FAMILIES = ('glob:astar', 'glob:thetastar', 'glob:rrtstar',
            'glob:astar,map=prior', 'glob:dstarlite', 'glob:hybrid',
            'glob:astar,map=prior,perr=0.2,pyaw=10')
RADII = (0.30, 0.40)
LAYOUTS = ('yard_obstacles', 'walls_corners', 'corridor')


def tag(name):
    """File tag of a method name."""
    return name.replace(':', '_').replace('=', '_').replace(',', '_')


def full(family, radius):
    """'glob:astar,inflate=0.30' for a family name."""
    return '%s,inflate=%.2f' % (family, radius)


def tune_scores(family):
    """{radius: items/min on the TUNE episodes} for the files that exist."""
    out = {}
    for r in RADII:
        path = os.path.join(R18, 'tune_%s.csv' % tag(full(family, r)))
        if os.path.exists(path):
            out[r] = mt.summarize(read(path))['items_per_min']
    return out


def chosen_name(family):
    """Better radius on TUNE; a tie goes to the smaller one."""
    sc = tune_scores(family)
    best = min(sc, key=lambda r: (-sc[r], r)) if sc else RADII[0]
    return full(family, best)


def tune_table():
    """Markdown table of the TUNE runs."""
    print('TUNE (first TUNE seed, 12 episodes per cell), items/min by planning '
          'radius:\n')
    print('| planner | 0.30 m | 0.40 m | chosen |')
    print('|---|---|---|---|')
    for fam in FAMILIES:
        sc = tune_scores(fam)
        cells = ['%.2f' % sc[r] if r in sc else 'n/a' for r in RADII]
        print('| %s | %s | %s | %s |' % (fam, cells[0], cells[1],
                                         chosen_name(fam).split('inflate=')[1]))


def main():
    """Print the chosen names or every table."""
    if len(sys.argv) > 1 and sys.argv[1] == 'chosen':
        for fam in FAMILIES:
            print(chosen_name(fam))
        return
    tune_table()
    data = {}
    if os.path.exists(BASE):
        data['dev_baseline'] = read(BASE)
    if os.path.exists(POT):
        data['R17 potfield (mem 2)'] = read(POT)
    for fam in FAMILIES:
        name = chosen_name(fam)
        path = os.path.join(R18, 'test_%s.csv' % tag(name))
        if os.path.exists(path):
            data[name.replace('glob:', '')] = read(path)
    if len(data) < 3:
        return
    print('\nTEST (10 TEST seeds, 120 episodes per method, run once):\n')
    print('| method | items/min (95%) | collected | collisions | near miss | '
          'distance m | coverage |')
    print('|---|---|---|---|---|---|---|')
    for k, v in data.items():
        s = mt.summarize(v)
        print('| %s | %s | %d/%d = %.3f | %.1f | %.1f | %.0f | %.2f |' % (
            k, fmt_ci(s['items_per_min'], s['ipm_lo'], s['ipm_hi']),
            s['collected'], s['items'], s['frac_collected'], s['collisions'],
            s['near_misses'], s['distance_m'], s['coverage']))
    paired(data, 'R17 potfield (mem 2)')
    print('\nItems per minute by layout (mean, 95% over episodes):\n')
    print('| method | ' + ' | '.join(LAYOUTS) + ' |')
    print('|---|' + '---|' * len(LAYOUTS))
    for k, v in data.items():
        cells = []
        for n in LAYOUTS:
            m, lo, hi = mt.mean_ci([r['items_per_min'] for r in v
                                    if r['layout'] == n])
            cells.append(fmt_ci(m, lo, hi))
        print('| %s | %s |' % (k, ' | '.join(cells)))


if __name__ == '__main__':
    main()
