"""Write the R3 CSVs. No randomness except the fixed Monte Carlo seed.

    PYTHONPATH=research python3 -m camera_gap.run --out research/results
"""
import argparse
import csv
import os
from dataclasses import replace
from math import radians, tan

from camera_gap import geometry as g

APPROACH_SPEED = 0.2      # m/s, dev behavior approach_speed
X_TARGET = 0.40           # m, dev blind_pick_x
HEIGHTS = (0.45, 0.55, 0.627, 0.75, 0.85)
PITCHES = (25, 30, 35, 40, 45, 50, 55, 60)


def fmt(x, nd=3):
    if x is None:
        return ''
    return 'inf' if x == float('inf') else round(x, nd)


def footprint_rows():
    rows = []
    for orient, base in (('landscape', g.CURRENT), ('portrait', g.CURRENT.portrait())):
        for h in HEIGHTS:
            for p in PITCHES:
                m = replace(base, height=h, pitch_deg=p)
                near0, far0 = g.visible_x_range(m, 0.0)
                nears = [g.visible_x_range(m, y)[0] for y in (-0.10, 0.10)]
                nears = [n for n in nears if n is not None]
                rows.append({
                    'orientation': orient, 'height_m': h, 'pitch_deg': p,
                    'near_x_y0_m': fmt(near0), 'far_x_y0_m': fmt(far0),
                    'near_x_worst_of_y_pm0.10_m': fmt(max(nears) if len(nears) == 2 else None),
                    'zone_visible_fraction_pm0.10': fmt(g.zone_fraction(m), 2),
                    'zone_visible_fraction_pm0.10_no_margin': fmt(
                        g.zone_fraction(m, margin_bottom=0.0, margin_other=0.0), 2),
                    'width_at_0.455m': fmt(g.ground_width(m, 0.455), 2),
                    'width_at_1.0m': fmt(g.ground_width(m, 1.0), 2)})
    return rows


def window_rows():
    rows = []
    for orient, base in (('landscape', g.CURRENT), ('portrait', g.CURRENT.portrait())):
        for h in HEIGHTS:
            for hw in (0.0, 0.05, 0.10):
                m = replace(base, height=h)
                for label, kw in (('with_margins', {}),
                                  ('no_margins', {'margin_bottom': 0.0, 'margin_other': 0.0})):
                    w = g.full_zone_pitches(m, hw, **kw)
                    far = None
                    if w:
                        far = g.visible_x_range(replace(m, pitch_deg=w[0]), 0.0, **kw)[1]
                    rows.append({'orientation': orient, 'height_m': h,
                                 'zone_half_width_m': hw, 'margins': label,
                                 'min_pitch_deg': fmt(w[0], 1) if w else 'none',
                                 'max_pitch_deg': fmt(w[1], 1) if w else 'none',
                                 'far_x_at_min_pitch_m': fmt(far) if w else ''})
    return rows


def options():
    """(name, mount, note). Pitches for the 'whole zone' rows come from the search."""
    cur = g.CURRENT
    out = [('current, blind final drive', cur, 'dev as configured')]
    for p in (45, 55):
        out.append(('landscape, pitch %d' % p, replace(cur, pitch_deg=p), 'mount change'))
    w = g.full_zone_pitches(cur, 0.10)
    out.append(('landscape, pitch %.1f (smallest that shows the whole zone)' % w[0],
                replace(cur, pitch_deg=w[0]), 'mount change'))
    port = cur.portrait()
    out.append(('portrait, pitch 35', replace(port, pitch_deg=35.0), 'mount change'))
    out.append(('portrait, pitch 50', replace(port, pitch_deg=50.0), 'mount change'))
    wp = g.full_zone_pitches(port, 0.05)
    if wp:
        out.append(('portrait, pitch %.1f (whole zone for |y|<=0.05 only)' % wp[0],
                    replace(port, pitch_deg=wp[0]), 'mount change'))
    low = g.Mount('second camera', x=0.30, y=0.0, height=0.30, pitch_deg=45.0)
    wl = g.full_zone_pitches(low, 0.10)
    if wl:
        out.append(('second camera, h 0.30 x 0.30 y 0, pitch %.1f' % wl[0],
                    replace(low, pitch_deg=wl[0]),
                    'ILLUSTRATIVE mount, not in the CAD; arm occlusion not checked'))
    return out


def fix_rows():
    rows = []
    for name, m, note in options():
        near0, far0 = g.visible_x_range(m, 0.0)
        for y in (0.0, 0.10, -0.10):
            for odom in g.ODOM_LEVELS:
                r = g.blind_error(m, odom, y_item=y, x_target=X_TARGET)
                row = {'option': name, 'note': note, 'item_y_m': y,
                       'odom_level': odom.name,
                       'far_x_y0_m': fmt(far0)}
                if r['x_loss'] is None:
                    row.update({'x_item_lost_m': 'never visible'})
                else:
                    row.update({
                        'x_item_lost_m': fmt(r['x_loss']),
                        'blind_drive_m': fmt(r['blind_m']),
                        'blind_drive_s': fmt(r['blind_m'] / APPROACH_SPEED, 1),
                        'median_err_cm': fmt(r['median_cm'], 2),
                        'p90_err_cm': fmt(r['p90_cm'], 2),
                        'p_err_le_1cm': fmt(r['p_le_1cm'], 3),
                        'p_err_le_2cm': fmt(r['p_le_2cm'], 3),
                        'p_err_le_3cm': fmt(r['p_le_3cm'], 3)})
                rows.append(row)
    return rows


def wrist_rows():
    rows = []
    for h in (0.15, 0.25):
        for pitch in (90.0, 60.0):
            m = g.Mount('wrist', x=0.45, y=0.0, height=h, pitch_deg=pitch)
            rows.append({'height_m': h, 'pitch_deg': pitch,
                         'whole_zone_visible_fraction_pm0.10': fmt(g.zone_fraction(m, 0.10), 2),
                         'straight_down_width_m': fmt(
                             2 * h * tan(radians(33.0)) * 0.9, 2) if pitch == 90.0 else ''})
    return rows


def write(path, rows):
    keys = []
    for r in rows:
        for k in r:
            if k not in keys:
                keys.append(k)
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)
    print('wrote', path, len(rows), 'rows')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default='research/results')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    write(os.path.join(a.out, 'camera_gap_v2_footprint.csv'), footprint_rows())
    write(os.path.join(a.out, 'camera_gap_v2_pitch_windows.csv'), window_rows())
    write(os.path.join(a.out, 'camera_gap_v2_fixes.csv'), fix_rows())
    write(os.path.join(a.out, 'camera_gap_v2_wrist.csv'), wrist_rows())


if __name__ == '__main__':
    main()
