"""Mid-air hold check: can the jaws physically hold each object at all?

The object is placed between the open jaws a few centimetres above the
fingertip (floating, gravity on), the jaws are commanded closed, and after
1.5 s the object counts as held if it is within 8 cm of the gripper frame.
Nominal conditions (friction 0.8, no servo lag, full torque, seed 1000).
This separates "the physics cannot hold it" from "the approach from the
floor cannot reach the holding position" (the floor grasps are scored by
the benchmark proper). Needs the SO-101 model (research/fetch_models.sh).

    PYTHONPATH=research python3 -m grasp_bench.hold_check \
        --out research/results/grasp_bench_v2_hold_check.csv
"""
import argparse
import csv
from dataclasses import replace
import math
import sys

import numpy as np

from dev_snapshot import arm_logic as al
from grasp_bench import objects as ob
from grasp_bench import scene
from grasp_bench import sim as gs

HEIGHTS = (0.0, 0.01, 0.02, 0.03, 0.04, 0.05)    # object centre above site
OFFSETS = (0.030, 0.036, 0.042, 0.048)           # object centre along x
HELD_DIST = 0.08
SITE_HEIGHT = 0.20      # arm pose with the fingertip well above the floor


def held_placements(name):
    """Return the list of (height, offset, distance) placements that held."""
    out = []
    cfg = replace(al.PickConfig(), grasp_height=SITE_HEIGHT, zone_max_x=0.9,
                  jaw_offset=0.0, clearance=0.06)   # the Dec 24 dev values
    poses, _ = al.plan_pick_poses(0.40, 0.0, cfg)
    for dz in HEIGHTS:
        for dx in OFFSETS:
            ep = replace(ob.sample_episode(1000, name, 0), servo_lag_s=0.0,
                         torque_scale=1.0, obj_friction=0.8)
            sim = gs.GraspSim(ep, al.DEFAULT_POSES['stow'])
            sim.set_arm(list(poses['grasp'][:5]) + [50.0])
            site = sim.data.site_xpos[sim.site].copy()
            spec = ep.spec
            yaw = math.pi / 2 if spec.kind == 'box' else 0.0
            sim.set_object([site[0] + dx, site[1], site[2] + dz],
                           scene.object_quat(spec.lying, yaw))
            sim.write(list(poses['grasp'][:5]) + [0.0])
            sim.sleep(1.5)
            dist = float(np.linalg.norm(
                sim.object_pos() - sim.data.site_xpos[sim.site]))
            if dist < HELD_DIST:
                out.append((dz, dx, round(dist, 3)))
    return out


def main(argv=None):
    """Command line entry point."""
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', required=True)
    args = ap.parse_args(argv)
    total = len(HEIGHTS) * len(OFFSETS)
    rows = []
    for name in ob.OBJECT_NAMES:
        held = held_placements(name)
        rows.append({'object': name, 'placements': total, 'held': len(held),
                     'heights_held_m': sorted({h for h, _, _ in held})})
        print('%-13s held in %2d of %d placements' % (name, len(held), total))
    with open(args.out, 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    return 0


if __name__ == '__main__':
    sys.exit(main())
