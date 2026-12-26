"""Where can the gripper frame be above the shelf? (M6, SIM ONLY)

    PYTHONPATH=research:src/trash_vision python3 -m shelf_tolerance.envelope \\
        --out research/results/shelf_tolerance_v1_envelope.csv

At pan 0 (so the pan limit plays no part), shelf 0.2005 m: for each height
above the shelf top and radius from the arm base, which approach pitches
(degrees below horizontal, negative = up) have an IK solution within the
robot.yaml joint limits. The pan limit (+-110 degrees) is a separate cut:
see ``pan_limit_x``.
"""
import argparse
import csv
import math

from grasp_bench import ik
from grasp_bench import scene
from grasp_bench.baseline_dev import JOINT_MAX
from shelf_tolerance import frame as fr

Z_REL = (-0.17, -0.10, 0.0, 0.05, 0.10, 0.15, 0.20, 0.25)
RADII = (0.05, 0.10, 0.15, 0.20, 0.25, 0.30)
PITCHES = (90, 60, 30, 0, -30, -60)


def pan_limit_x(y, r_limit=None):
    """Smallest world x the arm can point at for a given y: |pan| <= limit.

    Pointing at (x, y) needs |atan2(|y|, x - mount_x)| <= JOINT_MAX[0].
    """
    lim = math.radians(JOINT_MAX[0])
    return fr.MOUNT_X + abs(y) / math.tan(lim) if abs(y) > 0 else None


def rows(shelf_z=0.2005):
    old = scene.MOUNT
    scene.MOUNT = (fr.MOUNT_X, 0.0, shelf_z)
    out = []
    try:
        for zr in Z_REL:
            for r in RADII:
                ok = [p for p in PITCHES
                      if ik.solve([fr.MOUNT_X + r, 0.0, shelf_z + zr], p, 0) is not None]
                out.append({'z_above_shelf_m': zr, 'radius_m': r,
                            'pitches_ok': ' '.join(str(p) for p in ok)})
    finally:
        scene.MOUNT = old
    return out


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    a = ap.parse_args(argv)
    data = rows()
    with open(a.out, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(data[0]))
        w.writeheader()
        w.writerows(data)
    for y in (0.10, 0.15, 0.19):
        print('pan limit: at y=%.2f the arm cannot point at x below %.3f m'
              % (y, pan_limit_x(y)))


if __name__ == '__main__':
    main()
