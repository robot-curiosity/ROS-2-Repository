"""R14 phase 2: pick the best spacing per pattern on TUNE, run TEST once.

Reads research/results/r14/tune_*.csv, writes tune_summary.csv and then runs
each pattern on the TEST seeds (skipping a pattern whose CSV exists).
"""
import csv
import glob
import os
import subprocess
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__)))
from nav_bench import metrics as mt  # noqa: E402

OUT = os.path.join(os.path.dirname(__file__), 'results', 'r14')
PATTERNS = ['lawnmower', 'spiral_in', 'expanding_square', 'perimeter_rows',
            'cells', 'random_bounce', 'frontier']


def read(path):
    """Rows of a nav_bench CSV with numbers converted."""
    rows = []
    with open(path) as fh:
        for r in csv.DictReader(fh):
            rows.append({k: (float(v) if k not in (
                'layout', 'litter', 'method', 'seeds', 'pick_errors') else v)
                for k, v in r.items()})
    return rows


def best_spacing():
    """{pattern: spacing or None} chosen by items/min on the TUNE rows."""
    chosen, table = {}, []
    for pat in PATTERNS:
        files = sorted(glob.glob(os.path.join(OUT, 'tune_%s*.csv' % pat)))
        files = [f for f in files if os.path.basename(f).startswith(
            'tune_%s_' % pat) or os.path.basename(f) == 'tune_%s.csv' % pat]
        best = None
        for f in files:
            s = mt.summarize(read(f))
            sp_ = os.path.basename(f)[len('tune_%s' % pat):-4].lstrip('_')
            table.append((pat, sp_ or 'none', s['items_per_min'],
                          s['frac_collected'], s['coverage']))
            if best is None or s['items_per_min'] > best[0]:
                best = (s['items_per_min'], sp_ or None)
        chosen[pat] = best[1] if best else None
    with open(os.path.join(OUT, 'tune_summary.csv'), 'w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(['pattern', 'spacing_m', 'items_per_min', 'frac_collected',
                    'coverage'])
        w.writerows(table)
    return chosen


def main():
    """Run TEST once per pattern at its tuned spacing."""
    env = dict(os.environ, PYTHONPATH=os.path.dirname(__file__))
    for pat, sp_ in best_spacing().items():
        out = os.path.join(OUT, 'test_%s.csv' % pat)
        if os.path.exists(out):
            continue
        name = 'pat:%s%s' % (pat, '@' + sp_ if sp_ else '')
        subprocess.check_call([sys.executable, '-m', 'nav_bench.run',
                               '--method', name, '--seeds', 'test',
                               '--out', out], env=env)


if __name__ == '__main__':
    main()
