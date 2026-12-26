"""Where must the bag mouth be so the arm can drop into it? (M6 run 2, SIM ONLY)

Needs no bin position. For each shelf height and each release height (payload
centre above the floor) it tests a grid of world points (x ahead of base_link,
y left): is there a collision-free release pose with the payload on the
gripper? Only the shelf and the camera mast are obstacles here (the bin is put
far away), so the map is an upper bound: a real rail, hoop or bin wall only
removes points. Kinematic only, simplified frame, nothing measured.

    PYTHONPATH=research:src/trash_vision python3 -m shelf_tolerance.reach_map \\
        --out research/results/shelf_tolerance_v2_reach.csv
"""
import argparse
import csv

from shelf_tolerance import frame as fr

SHELVES_MM = (180.0, 190.0, 200.5, 210.0, 225.0)
RELEASE_Z = (0.26, 0.30, 0.35, 0.40)   # payload centre above the floor (m)
XS = tuple(round(0.0 + 0.04 * i, 2) for i in range(14))      # 0.00 .. 0.52
YS = tuple(round(-0.24 + 0.04 * i, 2) for i in range(13))    # -0.24 .. 0.24
FAR_RAIL_X = 5.0                      # bin parked out of the way


def mouth_fraction(reach, rail_x, half=fr.CUBE / 2 - fr.BAR, ys=None):
    """Share of grid points over a bin mouth that are reachable.

    ``reach`` maps (x, y) -> bool for one shelf height and release height.
    The mouth spans x in [rail_x - CUBE + BAR, rail_x - BAR] and |y| <= half.
    Returns (reachable points, points on the mouth); (0, 0) if the grid has
    no point inside the mouth.
    """
    x0, x1 = rail_x - fr.CUBE + fr.BAR, rail_x - fr.BAR
    pts = [k for k in reach if x0 <= k[0] <= x1 and abs(k[1]) <= half]
    return sum(1 for k in pts if reach[k]), len(pts)


def best_rail_x(reach, candidates=None):
    """Rail x (outer face of the front rail) with the most reachable mouth
    points, ties to the smaller x (bin nearer base_link). None if none."""
    cands = candidates or [round(0.20 + 0.01 * i, 2) for i in range(0, 41)]
    best = None
    for c in cands:
        n, tot = mouth_fraction(reach, c)
        if tot and (best is None or n > best[1]):
            best = (c, n, tot)
    return best if best and best[1] > 0 else None


def sweep(shelves=SHELVES_MM, zs=RELEASE_Z, xs=XS, ys=YS, log=None):
    from shelf_tolerance import route as rt
    rows = []
    for mm in shelves:
        # the bin is parked 5 m ahead, so only the shelf and mast can be hit
        p = fr.FrameParams(shelf_z=fr.shelf_z_m(mm), rail_x=FAR_RAIL_X)
        chk = rt.Checker(p)
        for z in zs:
            pts = [(x, y, z) for x in xs for y in ys]
            poses, _ = rt.release_poses(chk, pts)
            ok = {(t[0], t[1]) for (t, _, _) in poses}
            if log:
                log('shelf %.1f z %.2f: %d of %d points free' % (mm, z, len(ok), len(pts)))
            for x in xs:
                for y in ys:
                    rows.append({'shelf_mm': mm, 'release_z_m': z, 'x_m': x,
                                 'y_m': y, 'free': int((x, y) in ok)})
    return rows


def summarize(rows):
    out = []
    keys = sorted({(r['shelf_mm'], r['release_z_m']) for r in rows})
    for (mm, z) in keys:
        reach = {(r['x_m'], r['y_m']): bool(r['free']) for r in rows
                 if r['shelf_mm'] == mm and r['release_z_m'] == z}
        free = [k for k, v in reach.items() if v]
        b = best_rail_x(reach)
        out.append({'shelf_mm': mm, 'release_z_m': z, 'free_points': len(free),
                    'min_x_m': min((k[0] for k in free), default=''),
                    'max_x_m': max((k[0] for k in free), default=''),
                    'max_abs_y_m': max((abs(k[1]) for k in free), default=''),
                    'best_rail_x_m': b[0] if b else '',
                    'mouth_points_free': b[1] if b else 0,
                    'mouth_points': b[2] if b else 0})
    return out


def _read(path):
    with open(path, newline='') as f:
        return [{'shelf_mm': float(r['shelf_mm']),
                 'release_z_m': float(r['release_z_m']),
                 'x_m': float(r['x_m']), 'y_m': float(r['y_m']),
                 'free': int(r['free'])} for r in csv.DictReader(f)]


def _write(path, data):
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(data[0]))
        w.writeheader()
        w.writerows(data)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--xmin', type=float, default=XS[0])
    ap.add_argument('--xmax', type=float, default=XS[-1])
    ap.add_argument('--zs', type=float, nargs='+', default=list(RELEASE_Z))
    ap.add_argument('--merge', help='CSV of an earlier run whose rows are '
                    'added before summarizing (grid extension)')
    a = ap.parse_args(argv)
    n0 = int(round(a.xmin / 0.04))
    n1 = int(round(a.xmax / 0.04))
    xs = tuple(round(0.04 * i, 2) for i in range(n0, n1 + 1))
    rows = sweep(zs=tuple(a.zs), xs=xs, log=print)
    if a.merge:
        rows = _read(a.merge) + rows
    _write(a.out, rows)
    s = summarize(rows)
    _write(a.out.replace('.csv', '_summary.csv'), s)
    for r in s:
        print(r)


if __name__ == '__main__':
    main()
