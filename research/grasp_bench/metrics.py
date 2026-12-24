"""Summary statistics for grasp_bench: success with Wilson 95 percent intervals."""
import math

Z95 = 1.959964


def wilson(successes, trials, z=Z95):
    """Wilson score interval (low, high) for a proportion."""
    if trials <= 0:
        return (float('nan'), float('nan'))
    p = successes / trials
    den = 1.0 + z * z / trials
    centre = (p + z * z / (2 * trials)) / den
    half = z * math.sqrt(p * (1 - p) / trials + z * z / (4 * trials ** 2)) / den
    return (max(0.0, centre - half), min(1.0, centre + half))


def _group(rows, key):
    out = {}
    for r in rows:
        out.setdefault(r[key], []).append(r)
    return out


def _cell(rows):
    n = len(rows)
    k = sum(int(r['success']) for r in rows)
    lo, hi = wilson(k, n)
    attempted = sum(int(r['attempted']) for r in rows)
    times = [float(r['time_s']) for r in rows if int(r['attempted'])]
    return {
        'trials': n, 'successes': k, 'rate': k / n if n else float('nan'),
        'lo': lo, 'hi': hi, 'attempted': attempted,
        'lifted': sum(int(r['lifted']) for r in rows),
        'floor_contact': sum(int(r['floor_contact']) for r in rows
                             if int(r['attempted'])),
        'floor_hard': sum(int(r['floor_hard']) for r in rows
                          if int(r['attempted'])),
        'mean_time_s': sum(times) / len(times) if times else float('nan'),
    }


def summarize(rows):
    """Overall, per object and per position-error cells (dicts)."""
    out = {
        'overall': _cell(rows),
        'by_object': {k: _cell(v) for k, v in _group(rows, 'object').items()},
        'by_err_cm': {k: _cell(v) for k, v in
                      sorted(_group(rows, 'err_cm').items(),
                             key=lambda kv: float(kv[0]))},
    }
    mus = _group(rows, 'obj_mu') if rows and 'obj_mu' in rows[0] else {}
    if 1 < len(mus) <= 10:      # fixed jaw friction levels were requested
        out['by_mu'] = {k: _cell(v) for k, v in
                        sorted(mus.items(), key=lambda kv: float(kv[0]))}
    return out


def format_table(summary):
    """Plain-text table of a summary."""
    lines = ['%-14s %6s %9s %-17s %9s %6s %5s %9s' % (
        'group', 'trials', 'success', 'rate (Wilson 95%)', 'attempted',
        'lifted', 'floor', 'time (s)')]

    def line(label, c):
        lines.append('%-14s %6d %9d %.3f (%.3f-%.3f) %9d %6d %5d %9.1f' % (
            label, c['trials'], c['successes'], c['rate'], c['lo'], c['hi'],
            c['attempted'], c['lifted'], c['floor_contact'],
            c['mean_time_s']))
    line('ALL', summary['overall'])
    for k, c in summary['by_object'].items():
        line(str(k), c)
    for k, c in summary['by_err_cm'].items():
        line('err %s cm' % k, c)
    for k, c in summary.get('by_mu', {}).items():
        line('jaw mu %s' % k, c)
    return '\n'.join(lines)
