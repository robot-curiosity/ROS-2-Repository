"""Summary statistics for nav_bench: Wilson and t intervals, tables."""
import math

import numpy as np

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


def mean_ci(values, z=Z95):
    """Mean and a normal-approximation 95 percent interval over episodes."""
    v = np.asarray([x for x in values if not math.isnan(x)], dtype=float)
    if len(v) == 0:
        return (float('nan'),) * 3
    m = float(v.mean())
    if len(v) < 2:
        return m, m, m
    half = z * float(v.std(ddof=1)) / math.sqrt(len(v))
    return m, m - half, m + half


def summarize(rows):
    """Aggregate a list of episode dicts (see ``Episode.metrics``)."""
    n = len(rows)
    items = sum(r['items'] for r in rows)
    got = sum(r['collected'] for r in rows)
    lo, hi = wilson(got, items)
    ipm = mean_ci([r['items_per_min'] for r in rows])
    out = {
        'episodes': n, 'items': items, 'collected': got,
        'frac_collected': got / items if items else float('nan'),
        'frac_lo': lo, 'frac_hi': hi,
        'items_per_min': ipm[0], 'ipm_lo': ipm[1], 'ipm_hi': ipm[2],
    }
    for key in ('coverage', 'distance_m', 'turning_rad', 'collisions',
                'near_misses', 'final_pos_error_m', 'false_picks',
                'time_outside_s'):
        out[key] = float(np.mean([r[key] for r in rows])) if rows else float('nan')
    return out


def table(rows, group_keys=('layout', 'litter')):
    """{group tuple: summary} for the rows, plus ('all',): summary."""
    groups = {}
    for r in rows:
        groups.setdefault(tuple(r[k] for k in group_keys), []).append(r)
    out = {k: summarize(v) for k, v in sorted(groups.items())}
    out[('all',)] = summarize(rows)
    return out
