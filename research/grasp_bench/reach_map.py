"""Farthest reachable gripper-frame x per height and approach pitch (SIM ONLY).

    PYTHONPATH=research python3 -m grasp_bench.reach_map --out research/results/grasp_bench_v2_reach.csv

Uses ``ik.solve`` at y = 0 with the mount x 0.267 m (ROBOT_GEOMETRY.md), roll 0 and
robot.yaml joint limits. Empty = no x in 0.30-0.60 m is reachable.
"""
import argparse
import csv
import sys

import numpy as np

from grasp_bench import ik

HEIGHTS = (0.02, 0.03, 0.05, 0.07, 0.10)
PITCHES = (90, 75, 60, 45, 30, 15, 0)


def reach_rows():
    """One row per (height, pitch)."""
    rows = []
    for z in HEIGHTS:
        for pitch in PITCHES:
            best = None
            for x in np.arange(0.30, 0.601, 0.01):
                if ik.solve([x, 0.0, z], pitch, 0) is not None:
                    best = round(float(x), 2)
            rows.append({'frame_z_m': z, 'pitch_deg': pitch,
                         'max_x_m': '' if best is None else best})
    return rows


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', required=True)
    args = ap.parse_args(argv)
    rows = reach_rows()
    with open(args.out, 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    return 0


if __name__ == '__main__':
    sys.exit(main())
