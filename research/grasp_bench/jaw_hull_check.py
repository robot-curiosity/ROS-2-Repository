"""M2: how far do the CoACD jaw pieces stick out of the real jaw STL? (SIM ONLY)

For each jaw: volume of the real STL, volume of the union of the pieces
(sampled), the part of the pieces outside the STL, and the largest distance
of any piece vertex from the STL surface. Needs trimesh (not in
requirements.txt; the result is in RESULTS.md).

    PYTHONPATH=research python3 -m grasp_bench.jaw_hull_check --out research/results/grasp_bench_v2_jaw_hull_check.csv
"""
import argparse
import csv
import json
import sys

import numpy as np
import trimesh
from scipy.spatial import cKDTree

from grasp_bench import scene

ASSETS = scene.ROOT / 'models/SO-ARM100/Simulation/SO101/assets'
N_SAMPLES = 3000


def check(key, data, rng):
    """Numbers for one jaw (see module doc)."""
    mesh = trimesh.load(str(ASSETS / data['mesh']))
    hulls = [trimesh.convex.convex_hull(np.asarray(h)) for h in data['hulls']]
    pts = np.vstack([h.sample(N_SAMPLES // len(hulls)) for h in hulls])
    inside_mesh = np.concatenate([mesh.contains(c) for c in
                                  np.array_split(pts, max(1, len(pts) // 300))])
    hull_vol = sum(h.volume for h in hulls)
    # distance to the real surface from a dense surface sample (a slight
    # over-estimate, the sample spacing is well under 0.3 mm)
    tree = cKDTree(mesh.sample(300000))
    dist = tree.query(pts)[0]
    outside = dist[~inside_mesh]
    verts = np.vstack([np.asarray(h) for h in data['hulls']])
    vin = np.concatenate([mesh.contains(c) for c in
                          np.array_split(verts, max(1, len(verts) // 300))])
    dv = tree.query(verts)[0][~vin]
    dv = dv if len(dv) else np.zeros(1)
    return {
        'jaw': key,
        'stl_volume_cm3': round(mesh.volume * 1e6, 2),
        'stl_convex_hull_cm3': round(mesh.convex_hull.volume * 1e6, 2),
        'pieces_volume_cm3': round(hull_vol * 1e6, 2),
        'pieces_to_stl_volume': round(hull_vol / mesh.volume, 3),
        'sampled_points_outside_stl': round(float(1 - inside_mesh.mean()), 3),
        'outside_mean_mm': round(float(outside.mean() * 1e3) if len(outside) else 0.0, 2),
        'outside_p95_mm': round(float(np.percentile(outside, 95) * 1e3) if len(outside) else 0.0, 2),
        'outside_max_mm': round(float(dv.max() * 1e3), 2),
        'pieces': len(hulls),
    }


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', required=True)
    args = ap.parse_args(argv)
    data = json.loads(scene.HULLS.read_text())
    rng = np.random.default_rng(0)
    rows = [check(k, v, rng) for k, v in data.items()]
    with open(args.out, 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    for r in rows:
        print(r)
    return 0


if __name__ == '__main__':
    sys.exit(main())
