"""Summary table of the M3 sweep from its CSVs (SIM ONLY).

    PYTHONPATH=research python3 -m grasp_bench.m3_table research/results

Reads ``grasp_bench_v2_m3_<method>_<setting>.csv`` (written by
``m3_sweep.sh``), prints a markdown table and writes
``grasp_bench_v2_m3_summary.csv``. Every number comes from those files.
"""
import csv
import glob
import os
import sys

from grasp_bench import run_cases as rc

SETTINGS = (('none_0mm', '0 mm'), ('per_trial_5mm', '5 mm per trial'),
            ('per_frame_5mm', '5 mm per frame x5'))


def load(folder):
    """{(method, setting): attempt rows} for every M3 CSV in ``folder``."""
    out = {}
    for path in sorted(glob.glob(os.path.join(folder,
                                              'grasp_bench_v2_m3_*.csv'))):
        base = os.path.basename(path)[len('grasp_bench_v2_m3_'):-4]
        for tag, _ in SETTINGS:
            if base.endswith('_' + tag):
                with open(path, newline='') as fh:
                    out[(base[:-len(tag) - 1], tag)] = list(csv.DictReader(fh))
    return out


def table(data):
    """(markdown text, csv rows)."""
    methods = sorted({m for m, _ in data})
    lines = ['| Method | Error | Reachable 150: first try | with retries | '
             'Full 200: first try | with retries | mean sim s per trial |',
             '|---|---|---|---|---|---|---|']
    rows = []
    for m in methods:
        for tag, label in SETTINGS:
            if (m, tag) not in data:
                continue
            s = rc.summarize(data[(m, tag)])
            r, a = s['reachable'], s['all']

            def ci(c, key):
                lo, hi = c[key + '_ci']
                return '%d (%.2f-%.2f)' % (c['first' if key == 'first'
                                              else 'any'], lo, hi)
            lines.append('| %s | %s | %s | %s | %s | %s | %.0f |' % (
                m, label, ci(r, 'first'), ci(r, 'any'), ci(a, 'first'),
                ci(a, 'any'), r['time_s']))
            rows.append({
                'method': m, 'error': tag, 'reach_n': r['n'],
                'reach_first': r['first'], 'reach_any': r['any'],
                'reach_attempted': r['attempted'], 'full_n': a['n'],
                'full_first': a['first'], 'full_any': a['any'],
                'mean_time_s_reachable': round(r['time_s'], 1)})
    return '\n'.join(lines), rows


def details(data, tag='per_trial_5mm', methods=('scripted_yaw_aligned',
                                                 'scripted_top_down')):
    """Text: per object, why trials stopped, unreachable cases attempted."""
    lines = []
    for m in methods:
        rows = data.get((m, tag))
        if not rows:
            continue
        s = rc.summarize(rows)
        lines.append('%s, %s, reachable 150 and full 200 by object '
                     '(first try / with retries of n):' % (m, tag))
        for name, c in s['by_object'].items():
            lines.append('  %-13s %2d / %2d of %2d' % (
                name, c['first'], c['any'], c['n']))
        last = {}
        for r in rows:
            last[r['case']] = r
        stops = {}
        for r in last.values():
            stops[r['stop']] = stops.get(r['stop'], 0) + 1
        lines.append('  trial ended by: ' + ', '.join(
            '%s %d' % kv for kv in sorted(stops.items())))
        extra = sum(1 for r in last.values()
                    if r['reachable'] == '0' and r['attempted'] == '1')
        lines.append('  unreachable-flag cases that were attempted: %d of 50'
                     % extra)
    return '\n'.join(lines)


def main(argv=None):
    """Print the table and write the summary CSV."""
    args = list(sys.argv[1:] if argv is None else argv)
    folder = args[0] if args else 'research/results'
    data = load(folder)
    text, rows = table(data)
    print(text)
    print()
    print(details(data))
    with open(os.path.join(folder, 'grasp_bench_v2_m3_summary.csv'), 'w',
              newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    return 0


if __name__ == '__main__':
    sys.exit(main())
