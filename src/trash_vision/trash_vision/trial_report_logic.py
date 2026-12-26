"""Results analysis for pickup trials (pure Python, no ROS, no plotting libs).

Reads the JSON Lines attempt logs written by ``trial_log`` and computes:
pickup rate with a Wilson 95 percent confidence interval by litter type,
surface and lighting, time per collected item, and failure-reason counts.
Output is a markdown report and small SVG bar charts.

Every number comes from the log files; with no logs the report holds only
the placeholder "TODO: Bryan, from real trials". Records of simulated runs
(run id starting with 'sim') are left out unless asked for, so sim numbers
are never mixed into trial results.
"""
import html
import math

from trash_vision import trial_log as tl

PLACEHOLDER = 'TODO: Bryan, from real trials'
UNKNOWN = tl.UNKNOWN
Z95 = 1.959964

# (record key, heading) in report order.
DIMENSIONS = (
    ('litter_type', 'litter type'),
    ('surface', 'surface'),
    ('lighting', 'lighting'),
)


def wilson_interval(successes, n, z=Z95):
    """Wilson score interval (low, high) for a proportion; (0, 1) if n=0."""
    if n <= 0:
        return 0.0, 1.0
    p = successes / n
    z2 = z * z
    denom = 1.0 + z2 / n
    centre = (p + z2 / (2.0 * n)) / denom
    half = z * math.sqrt(p * (1.0 - p) / n + z2 / (4.0 * n * n)) / denom
    return max(0.0, centre - half), min(1.0, centre + half)


def is_sim(record):
    """True for records written by the simulator (run id 'sim...')."""
    return (str(record.get('run') or '').startswith('sim')
            or record.get('mode') == 'sim')


def usable(records, include_sim=False):
    """Keep dict records; drop simulated ones unless include_sim."""
    return [r for r in records
            if isinstance(r, dict) and (include_sim or not is_sim(r))]


def _label(record, key):
    value = record.get(key)
    if value is None or str(value).strip() == '':
        return UNKNOWN
    return str(value).strip()


def duration(record):
    """Seconds from attempt start to end, or None if not recorded."""
    try:
        t0 = float(record['t_start'])
        t1 = float(record['t_end'])
    except (KeyError, TypeError, ValueError):
        return None
    if not (math.isfinite(t0) and math.isfinite(t1)) or t1 < t0:
        return None
    return t1 - t0


def _median(values):
    values = sorted(values)
    n = len(values)
    if not n:
        return None
    mid = n // 2
    return values[mid] if n % 2 else (values[mid - 1] + values[mid]) / 2.0


def failure_counts(records):
    """Failure reason -> count, over the unsuccessful attempts."""
    counts = {}
    for r in records:
        if not r.get('success'):
            key = r.get('failure_reason') or UNKNOWN
            counts[key] = counts.get(key, 0) + 1
    return counts


def group_stats(records):
    """Statistics for one group of attempt records."""
    n = len(records)
    ok = sum(1 for r in records if r.get('success'))
    lo, hi = wilson_interval(ok, n)
    times = [d for d in (duration(r) for r in records if r.get('success'))
             if d is not None]
    return {
        'attempts': n, 'successes': ok,
        'rate': ok / n if n else 0.0, 'low': lo, 'high': hi,
        'mean_time': sum(times) / len(times) if times else None,
        'median_time': _median(times),
        'timed': len(times),
        'failures': failure_counts(records),
    }


def by_dimension(records, key):
    """Sorted list of (label, stats) grouping the records by ``key``."""
    groups = {}
    for r in records:
        groups.setdefault(_label(r, key), []).append(r)
    return [(name, group_stats(groups[name])) for name in sorted(groups)]


def analyze(records, include_sim=False):
    """All statistics for a report."""
    kept = usable(records, include_sim)
    return {
        'overall': group_stats(kept),
        'dimensions': {key: by_dimension(kept, key)
                       for key, _ in DIMENSIONS},
        'dropped_sim': len(records) - len(kept),
        'records': len(kept),
    }


# ------------------------------------------------------------- markdown

def _pct(x):
    return '%.0f%%' % (100.0 * x)


def _secs(x):
    return '-' if x is None else '%.1f' % x


def _failure_text(failures):
    if not failures:
        return '-'
    return ', '.join('%s %d' % kv for kv in sorted(
        failures.items(), key=lambda kv: (-kv[1], kv[0])))


def _table(rows):
    lines = ['| group | attempts | picked up | rate | 95% CI (Wilson) | '
             'mean s/item | median s/item | failures |',
             '|---|---|---|---|---|---|---|---|']
    for name, s in rows:
        lines.append('| %s | %d | %d | %s | %s to %s | %s | %s | %s |' % (
            name.replace('|', '/'), s['attempts'], s['successes'],
            _pct(s['rate']), _pct(s['low']), _pct(s['high']),
            _secs(s['mean_time']), _secs(s['median_time']),
            _failure_text(s['failures'])))
    return lines


def failure_table(failures):
    lines = ['| failure reason | count |', '|---|---|']
    for reason, n in sorted(failures.items(), key=lambda kv: (-kv[1], kv[0])):
        lines.append('| %s | %d |' % (reason, n))
    return lines


def markdown_report(result, sources=(), charts=None):
    """Markdown for ``analyze`` output. ``charts`` maps heading -> file name."""
    charts = charts or {}
    out = ['# Pickup trial results', '']
    if sources:
        out.append('Logs: %s' % ', '.join(str(s) for s in sources))
        out.append('')
    overall = result['overall']
    if not overall['attempts']:
        out += ['No real pickup attempts found: %s.' % PLACEHOLDER, '']
        if result['dropped_sim']:
            out += ['(%d simulated record(s) were ignored.)' % (
                result['dropped_sim']), '']
        return '\n'.join(out)
    out += ['Rates are pickups (litter deposited in the bag) divided by '
            'attempts, with the Wilson score 95 percent confidence '
            'interval. Time per item is attempt start to deposit, over '
            'successful attempts only (%d of %d timed).' % (
                overall['timed'], overall['successes']), '']
    if result['dropped_sim']:
        out += ['%d simulated record(s) were ignored.' % (
            result['dropped_sim']), '']
    out += ['## Overall', ''] + _table([('all', overall)]) + ['']
    if overall['attempts'] < 10:
        out += ['Only %d attempt(s): the interval is wide, do not quote '
                'the rate as a result yet.' % overall['attempts'], '']
    for key, heading in DIMENSIONS:
        rows = result['dimensions'][key]
        out += ['## By %s' % heading, '']
        if len(rows) == 1 and rows[0][0] == UNKNOWN:
            hint = ('' if key == 'litter_type' else
                    ' (set `trial_%s` in `robot.yaml` before a run)' % key)
            out += ['Not recorded in these logs%s.' % hint, '']
            continue
        out += _table(rows) + ['']
        if key in charts:
            out += ['![rate by %s](%s)' % (heading, charts[key]), '']
    out += ['## Failure reasons', '']
    if overall['failures']:
        out += failure_table(overall['failures']) + ['']
        if 'failures' in charts:
            out += ['![failure reasons](%s)' % charts['failures'], '']
    else:
        out += ['No failed attempts.', '']
    return '\n'.join(out)


# ------------------------------------------------------------------ svg

BAR = '#2a6fb0'
FAIL_BAR = '#b0452a'
TEXT = '#222222'
GRID = '#bbbbbb'


def _svg(width, height, parts, title):
    head = ('<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" '
            'viewBox="0 0 %d %d" font-family="sans-serif" font-size="12" '
            'role="img" aria-label="%s">' % (
                width, height, width, height, html.escape(title, True)))
    bg = '<rect width="%d" height="%d" fill="#ffffff"/>' % (width, height)
    return '\n'.join([head, bg] + parts + ['</svg>', ''])


def svg_rate_chart(title, rows):
    """Horizontal bars of pickup rate (0-100%) with CI whiskers.

    rows: list of (label, stats) from ``by_dimension``.
    """
    left, right, top, row_h = 150, 60, 34, 28
    plot_w = 300
    width = left + plot_w + right
    height = top + row_h * max(len(rows), 1) + 30
    parts = ['<text x="%d" y="20" fill="%s" font-size="14">%s</text>' % (
        10, TEXT, html.escape(title))]
    for frac in (0.0, 0.25, 0.5, 0.75, 1.0):
        x = left + plot_w * frac
        parts.append('<line x1="%.1f" y1="%d" x2="%.1f" y2="%d" '
                     'stroke="%s" stroke-width="1"/>' % (
                         x, top - 4, x, height - 24, GRID))
        parts.append('<text x="%.1f" y="%d" fill="%s" '
                     'text-anchor="middle">%d%%</text>' % (
                         x, height - 8, TEXT, round(frac * 100)))
    for i, (name, s) in enumerate(rows):
        y = top + i * row_h
        mid = y + row_h / 2.0
        w = plot_w * s['rate']
        label = '%s (n=%d)' % (name, s['attempts'])
        parts.append('<text x="%d" y="%.1f" fill="%s" text-anchor="end">'
                     '%s</text>' % (left - 8, mid + 4, TEXT,
                                    html.escape(label)))
        parts.append('<rect x="%d" y="%.1f" width="%.1f" height="%d" '
                     'fill="%s"/>' % (left, y + 5, w, row_h - 12, BAR))
        x0 = left + plot_w * s['low']
        x1 = left + plot_w * s['high']
        parts.append('<line x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f" '
                     'stroke="%s" stroke-width="2"/>' % (
                         x0, mid, x1, mid, TEXT))
        for x in (x0, x1):
            parts.append('<line x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f" '
                         'stroke="%s" stroke-width="2"/>' % (
                             x, mid - 5, x, mid + 5, TEXT))
        parts.append('<text x="%.1f" y="%.1f" fill="%s">%s</text>' % (
            left + plot_w + 8, mid + 4, TEXT, _pct(s['rate'])))
    return _svg(width, height, parts, title)


def svg_failure_chart(title, failures):
    """Horizontal bars of failure counts, most frequent first."""
    items = sorted(failures.items(), key=lambda kv: (-kv[1], kv[0]))
    left, top, row_h, plot_w = 170, 34, 26, 280
    width = left + plot_w + 50
    height = top + row_h * max(len(items), 1) + 10
    parts = ['<text x="10" y="20" fill="%s" font-size="14">%s</text>' % (
        TEXT, html.escape(title))]
    peak = max([n for _, n in items] or [1])
    for i, (reason, n) in enumerate(items):
        y = top + i * row_h
        w = plot_w * n / peak
        parts.append('<text x="%d" y="%.1f" fill="%s" text-anchor="end">'
                     '%s</text>' % (left - 8, y + 16, TEXT,
                                    html.escape(reason)))
        parts.append('<rect x="%d" y="%d" width="%.1f" height="%d" '
                     'fill="%s"/>' % (left, y + 4, w, row_h - 10, FAIL_BAR))
        parts.append('<text x="%.1f" y="%.1f" fill="%s">%d</text>' % (
            left + w + 6, y + 16, TEXT, n))
    return _svg(width, height, parts, title)


def build_outputs(records, sources=(), include_sim=False):
    """Return (markdown, {file name: svg text}) for a set of records."""
    result = analyze(records, include_sim)
    charts = {}
    files = {}
    if result['overall']['attempts']:
        for key, heading in DIMENSIONS:
            rows = result['dimensions'][key]
            if len(rows) == 1 and rows[0][0] == UNKNOWN:
                continue
            name = 'rate_by_%s.svg' % key
            files[name] = svg_rate_chart(
                'Pickup rate by %s (95%% Wilson interval)' % heading, rows)
            charts[key] = name
        if result['overall']['failures']:
            files['failure_reasons.svg'] = svg_failure_chart(
                'Failure reasons', result['overall']['failures'])
            charts['failures'] = 'failure_reasons.svg'
    return markdown_report(result, sources, charts), files
