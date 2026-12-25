"""M2: does the contact solver hold what real friction would hold? (SIM ONLY)

A 13.5 g box rests on a plane tilted by an angle theta (gravity is rotated).
With coulomb friction mu the box must stay put when tan(theta) < mu and slide
when tan(theta) > mu. The check uses the same contact settings as
``scene.build`` and reports how far the box moves in 2 s at 0.8 mu (should be
about 0) and at 1.2 mu (should be a long slide). Lets us tell a physical
effect from a solver artefact.

    PYTHONPATH=research python3 -m grasp_bench.friction_check --out research/results/grasp_bench_v2_friction_check.csv
"""
import argparse
import csv
import math
import sys

import mujoco
import numpy as np

from grasp_bench import scene

MU = 0.6
MASS = 0.0135
HOLD_S = 2.0
SETTINGS = {
    'v2 (impratio 10, no noslip)': {},
    'impratio 30': {'impratio': 30.0},
    'impratio 100': {'impratio': 100.0},
    'impratio 10 + noslip 5': {'noslip': 5},
    'impratio 10 + noslip 20': {'noslip': 20},
    'impratio 1': {'impratio': 1.0},
    'pyramidal': {'cone': mujoco.mjtCone.mjCONE_PYRAMIDAL},
}


def slide_m(settings, ratio):
    """Distance (m) the box moves in HOLD_S at tan(theta) = ratio * MU."""
    theta = math.atan(ratio * MU)
    spec = mujoco.MjSpec()
    spec.option.timestep = scene.TIMESTEP
    spec.option.cone = settings.get('cone', scene.CONE)
    spec.option.impratio = settings.get('impratio', scene.IMPRATIO)
    spec.option.noslip_iterations = settings.get('noslip', 0)
    spec.option.gravity = [9.81 * math.sin(theta), 0.0, -9.81 * math.cos(theta)]
    spec.worldbody.add_geom(name='floor', type=mujoco.mjtGeom.mjGEOM_PLANE,
                            size=[2, 2, 0.1], friction=[MU, 0.004, 0.0002],
                            condim=4)
    body = spec.worldbody.add_body(name='box', pos=[0, 0, 0.0175])
    body.add_freejoint()
    body.add_geom(name='box', type=mujoco.mjtGeom.mjGEOM_BOX,
                  size=[0.045, 0.027, 0.0175], mass=MASS,
                  friction=[MU, 0.004, 0.0002], condim=4)
    model = spec.compile()
    scene.set_contacts(model)
    data = mujoco.MjData(model)
    for _ in range(int(0.3 / model.opt.timestep)):    # settle
        mujoco.mj_step(model, data)
    start = data.qpos[:2].copy()
    for _ in range(int(HOLD_S / model.opt.timestep)):
        mujoco.mj_step(model, data)
    return float(np.linalg.norm(data.qpos[:2] - start))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', required=True)
    args = ap.parse_args(argv)
    rows = []
    for name, st in SETTINGS.items():
        row = {'setting': name,
               'slide_mm_at_0.8mu': round(slide_m(st, 0.8) * 1e3, 2),
               'slide_mm_at_1.2mu': round(slide_m(st, 1.2) * 1e3, 1)}
        rows.append(row)
        print(row)
    with open(args.out, 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    return 0


if __name__ == '__main__':
    sys.exit(main())
