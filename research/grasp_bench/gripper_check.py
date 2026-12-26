"""Does the gripper open wide enough? Pinch-window test on the real geometry.

Arm in a vertical top-down pose at x = 0.40, pan 0, so the jaws close along
x. The object (nominal size, resting on the floor, long side across the
jaws) is moved along x relative to the gripper frame. An offset is a *pinch
position* when (a) with the jaws open at ``open_deg`` the object touches no
jaw (it can be lowered into the open gripper), and (b) with the jaws closed
the moving jaw overlaps the object and the fixed finger is within 20 mm (so
closing squeezes it). The window of pinch positions is the along-axis
position tolerance of a top-down grasp. No window = the gripper cannot take
that object in that orientation. The check uses the jaw hulls only.
"""
import math

import mujoco
import numpy as np

from grasp_bench import objects as ob
from grasp_bench import scene
from dev_snapshot import arm_logic as al

SITE_Z = 0.03           # fingertip height used for the test (m)
MARGIN = 0.0005         # clearance needed to count as "not touching" (m)
FIXED_CONTACT = 0.02    # fixed finger must be this close when closed (m)
OFFSETS = np.arange(-0.03, 0.12, 0.002)
DEV_OPEN_DEG = scene.gripper_deg(50.0)     # robot.yaml gripper_open 50
MAX_OPEN_DEG = scene.gripper_deg(100.0)
CLOSED_DEG = scene.gripper_deg(0.0)


def _hull_ids(model, key):
    return [i for i in range(model.ngeom)
            if model.geom(i).name.startswith(key + '_hull')]


def _dist(model, data, a, ids):
    buf = np.zeros(6)
    return min(mujoco.mj_geomDistance(model, data, a, b, 0.2, buf)
               for b in ids)


def _yaw_across(spec):
    """Yaw that puts the narrow horizontal side across the jaws (x)."""
    if spec.kind == 'box':
        return math.pi / 2
    return 0.0


def pinch_window(name, open_deg=DEV_OPEN_DEG, site_z=SITE_Z):
    """Return (low, high) object-centre offsets from the gripper frame (m).

    None if no offset pinches. Offsets are along the closing axis.
    """
    spec = ob.OBJECTS[name]
    ep = ob.sample_episode(1000, name, 0)
    from dataclasses import replace
    ep = replace(ep, spec=spec, yaw=_yaw_across(spec))
    model = scene.build(ep)
    data = mujoco.MjData(model)
    from dataclasses import replace as _replace
    cfg = _replace(al.PickConfig(), grasp_height=site_z,
                   jaw_offset=0.0, clearance=0.06)   # the Dec 24 dev values
    poses, _ = al.plan_pick_poses(0.40, 0.0, cfg)
    if poses is None:
        return None      # dev's IK cannot put the fingertip that low here
    q = np.radians(poses['grasp'])
    adr = model.joint(model.body('litter').jntadr[0]).qposadr[0]
    gid = model.geom('litter_geom').id
    fixed, moving = _hull_ids(model, 'fixed_jaw'), _hull_ids(model, 'moving_jaw')
    ok = []
    for off in OFFSETS:
        results = []
        for grip in (open_deg, CLOSED_DEG):
            qq = q.copy()
            qq[5] = math.radians(grip)
            data.qpos[:6] = qq
            data.qpos[adr:adr + 3] = [0.40 + off, 0.0, spec.rest_z]
            data.qpos[adr + 3:adr + 7] = model.body('litter').quat
            mujoco.mj_forward(model, data)
            results.append((_dist(model, data, gid, fixed),
                            _dist(model, data, gid, moving)))
        (f_open, m_open), (f_shut, m_shut) = results
        free_open = min(f_open, m_open) > MARGIN
        squeezed = m_shut < 0.0 and f_shut < FIXED_CONTACT
        ok.append(free_open and squeezed)
    idx = [i for i, v in enumerate(ok) if v]
    if not idx:
        return None
    return float(OFFSETS[idx[0]]), float(OFFSETS[idx[-1]])


def opening_report():
    """Rows: per object, the pinch window at the dev open angle and at max."""
    rows = []
    for name in ob.OBJECT_NAMES:
        row = {'object': name}
        for label, deg in (('dev50', DEV_OPEN_DEG), ('max100', MAX_OPEN_DEG)):
            w = pinch_window(name, deg)
            row[label + '_lo_m'] = None if w is None else round(w[0], 3)
            row[label + '_hi_m'] = None if w is None else round(w[1], 3)
            row[label + '_window_m'] = 0.0 if w is None else round(
                w[1] - w[0] + 0.002, 3)
        rows.append(row)
    return rows


def main(argv=None):
    """Print the pinch-window table and write it to --out (CSV)."""
    import argparse
    import csv
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', required=True)
    args = ap.parse_args(argv)
    rows = opening_report()
    for r in rows:
        print(r)
    with open(args.out, 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    return 0


if __name__ == '__main__':
    import sys
    sys.exit(main())
