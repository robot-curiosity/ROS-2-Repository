"""Summaries of the R8 CSV (pure python, no MuJoCo).

    python3 research/trajectory/report.py research/results/r8_trajectory.csv

Per task and method: how many trajectories were planned, how many were also
free of contact, and the median of each measure over the planned ones.
Medians are over different sets when methods fail on different tasks, so
``paired`` compares two methods only on the tasks both planned.
"""
import csv
import statistics
import sys

MEASURES = ('duration_s', 'peak_acc', 'peak_jerk', 'tool_dev_m',
            'clear_frame_m', 'tau_peak_frac', 'tau_dyn_frac')


def read(path):
    with open(path, newline='') as f:
        return list(csv.DictReader(f))


def _f(row, key):
    v = row.get(key, '')
    return float(v) if v not in ('', None) else None


def summarize(rows):
    """List of dicts, one per (task, method), in file order."""
    groups = {}
    for r in rows:
        groups.setdefault((r['task'], r['method']), []).append(r)
    out = []
    for (task, method), rs in groups.items():
        planned = [r for r in rs if r['planned'] == '1']
        clean = [r for r in planned if r['hit'] == '0' and r['out_of_limits'] == '0']
        row = {'task': task, 'method': method, 'tasks': len(rs),
               'planned': len(planned), 'clean': len(clean),
               'blocked_joint_path': sum(1 for r in rs if r['blocked'] == '1')}
        for k in MEASURES:
            vals = [_f(r, k) for r in planned if _f(r, k) is not None]
            row[k] = round(statistics.median(vals), 4) if vals else ''
        out.append(row)
    return out


def paired(rows, a, b, key):
    """(median of b/a, n) over the (layout, task, x, y) planned by both."""
    idx = {}
    for r in rows:
        if r['planned'] == '1' and _f(r, key):
            idx.setdefault((r['layout'], r['task'], r['x'], r['y']), {})[r['method']] = _f(r, key)
    ratios = [v[b] / v[a] for v in idx.values() if a in v and b in v and v[a] > 0]
    return (round(statistics.median(ratios), 3), len(ratios)) if ratios else (None, 0)


def markdown(rows):
    s = summarize(rows)
    cols = ['task', 'method', 'planned', 'clean', 'duration_s', 'peak_acc', 'peak_jerk',
            'tool_dev_m', 'clear_frame_m', 'tau_peak_frac', 'tau_dyn_frac']
    lines = ['| ' + ' | '.join(cols) + ' |', '|' + '---|' * len(cols)]
    for r in s:
        cells = []
        for c in cols:
            if c == 'planned':
                cells.append('%d of %d' % (r['planned'], r['tasks']))
            elif c == 'clean':
                cells.append('%d' % r['clean'])
            else:
                cells.append(str(r[c]))
        lines.append('| ' + ' | '.join(cells) + ' |')
    return '\n'.join(lines)


if __name__ == '__main__':
    data = read(sys.argv[1])
    print(markdown(data))
    for key in ('duration_s', 'peak_jerk', 'tau_peak_frac', 'tool_dev_m'):
        for a, b in (('joint_stepped', 'joint_minjerk'), ('joint_minjerk', 'cartesian_minjerk')):
            print(key, a, '->', b, paired(data, a, b, key))
