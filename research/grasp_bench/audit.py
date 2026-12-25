"""M2: audit grasp_bench's own physics, one change at a time (SIM ONLY).

Runs the best scripted family (yaw_aligned, tuned, oracle yaw) on the lying
cans and lying bottles with no position error, on the TUNE seeds only, at jaw
friction 0.3, 0.6 and 1.0 (120 episodes per variant, the same episodes every time),
and changes ONE thing per variant. The effect of a variant is its held count
minus the baseline's, on the same episodes (paired), with the number of
episodes that changed outcome each way. Variants whose cause is a modelling
choice (not a measurement) say so in ``VARIANTS``.

    PYTHONPATH=research python3 -m grasp_bench.audit --out research/results/grasp_bench_v2_audit.csv [--only name,name]
"""
import argparse
import csv
import multiprocessing as mp
import sys
import time
from dataclasses import replace

import mujoco

from dev_snapshot import arm_logic as al
from grasp_bench import objects as ob
from grasp_bench import scene
from grasp_bench import scripted
from grasp_bench import sim as gs

OBJECTS = ('can_lying', 'bottle_lying')
FRICTIONS = (0.3, 0.6, 1.0)
SOLIMP_DEFAULT = (0.9, 0.95, 0.001, 0.5, 2.0)

# name: (what, scene attribute overrides, episode overrides, contact scale)
VARIANTS = {
    'baseline': ('v2 as shipped', {}, {}, 1.0),
    # contacts and solver
    'contact_x2': ('twice the contact stiffness (1 ms step)', {}, {}, 2.0),
    'contact_x0.5': ('half the contact stiffness', {}, {}, 0.5),
    'step_1ms': ('time step 1 ms, same solref', {'TIMESTEP': 0.001}, {}, 1.0),
    'solimp_default': ('MuJoCo default solimp', {'CONTACT_SOLIMP': SOLIMP_DEFAULT}, {}, 1.0),
    'impratio_3': ('friction cone impratio 3', {'IMPRATIO': 3.0}, {}, 1.0),
    'impratio_30': ('friction cone impratio 30', {'IMPRATIO': 30.0}, {}, 1.0),
    'impratio_1': ('friction cone impratio 1 (default)', {'IMPRATIO': 1.0}, {}, 1.0),
    'cone_pyramidal': ('pyramidal cone', {'CONE': mujoco.mjtCone.mjCONE_PYRAMIDAL}, {}, 1.0),
    'condim_3': ('no torsional friction (condim 3)', {'CONDIM': 3}, {}, 1.0),
    'noslip_5': ('noslip solver, 5 iterations', {'NOSLIP_ITER': 5}, {}, 1.0),
    # gripper force and mapping
    'grip_force_0.25': ('gripper torque limit 25 percent of 3.35 N m', {'GRIPPER_FORCE_FRACTION': 0.25}, {}, 1.0),
    'grip_force_0.35': ('gripper torque limit 35 percent', {'GRIPPER_FORCE_FRACTION': 0.35}, {}, 1.0),
    'grip_force_0.75': ('gripper torque limit 75 percent', {'GRIPPER_FORCE_FRACTION': 0.75}, {}, 1.0),
    'grip_force_1.0': ('gripper torque limit 100 percent', {'GRIPPER_FORCE_FRACTION': 1.0}, {}, 1.0),
    'map_max_80': ('gripper 100 = jaw 80 deg (not 100)', {'GRIPPER_MAX_DEG': 80.0}, {}, 1.0),
    'map_max_60': ('gripper 100 = jaw 60 deg', {'GRIPPER_MAX_DEG': 60.0}, {}, 1.0),
    'map_min_0': ('gripper 0 = jaw 0 deg (not -10)', {'GRIPPER_MIN_DEG': 0.0}, {}, 1.0),
    # episode randomization
    'lag_0': ('servo lag 0 (v2 draws 0-0.12 s)', {}, {'servo_lag_s': 0.0}, 1.0),
    'lag_0.12': ('servo lag 0.12 s always', {}, {'servo_lag_s': 0.12}, 1.0),
    'torque_1.0': ('arm torque scale 1.0 (v2 draws 0.7-1.0)', {}, {'torque_scale': 1.0}, 1.0),
    'torque_0.7': ('arm torque scale 0.7 always', {}, {'torque_scale': 0.7}, 1.0),
    'floor_mu_0.7': ('floor friction 0.7 (v2 draws 0.4-1.0)', {}, {'floor_friction': 0.7}, 1.0),
    'mass_x0.5': ('object mass halved', {}, {'mass_scale_x': 0.5}, 1.0),
    'mass_x2': ('object mass doubled', {}, {'mass_scale_x': 2.0}, 1.0),
    # arm mount
    'mount_x-0.02': ('arm base 2 cm closer to the robot', {'MOUNT': (0.247, 0.0, 0.2005)}, {}, 1.0),
    'mount_x+0.02': ('arm base 2 cm farther forward', {'MOUNT': (0.287, 0.0, 0.2005)}, {}, 1.0),
    'mount_z-0.01': ('arm base 1 cm lower', {'MOUNT': (0.267, 0.0, 0.1905)}, {}, 1.0),
    'mount_z+0.01': ('arm base 1 cm higher', {'MOUNT': (0.267, 0.0, 0.2105)}, {}, 1.0),
}
_DEFAULTS = {}


def _apply(attrs):
    """Reset every scene attribute a variant touches, then set the new ones."""
    for name in {k for v in VARIANTS.values() for k in v[1]}:
        if name not in _DEFAULTS:
            _DEFAULTS[name] = getattr(scene, name)
        setattr(scene, name, _DEFAULTS[name])
    for name, value in attrs.items():
        setattr(scene, name, value)


def grip_force(sim):
    """Sum of normal forces (N) between the object and the arm geoms."""
    m, d = sim.model, sim.data
    litter = m.geom('litter_geom').id
    total = 0.0
    import numpy as np
    buf = np.zeros(6)
    for i in range(d.ncon):
        c = d.contact[i]
        if litter in (c.geom1, c.geom2):
            other = c.geom2 if c.geom1 == litter else c.geom1
            if other in sim.arm_geoms:
                mujoco.mj_contactForce(m, d, i, buf)
                total += float(buf[0])
    return total


def run_job(job):
    """One episode of one variant. Returns a dict row."""
    variant, name, seed, mu = job
    _, attrs, ep_over, scale = VARIANTS[variant]
    _apply(attrs)
    ep = ob.sample_episode(seed, name, 0)
    ep = replace(ep, obj_friction=mu)
    if 'mass_scale_x' in ep_over:
        ep = replace(ep, spec=replace(
            ep.spec, mass=ep.spec.mass * ep_over['mass_scale_x']))
        ep_over = {k: v for k, v in ep_over.items() if k != 'mass_scale_x'}
    if ep_over:
        ep = replace(ep, **ep_over)
    policy = scripted.load_tuned('yaw_aligned')
    sim = gs.GraspSim(ep, al.DEFAULT_POSES['stow'], mount=scene.MOUNT,
                      contact_scale=scale)
    info = policy.run(sim)
    row = {'variant': variant, 'object': name, 'seed': seed, 'mu': mu,
           'attempted': info.get('attempted', 0), 'success': 0, 'lifted': 0,
           'force_n': 0.0, 'reason': info.get('reason', '')}
    if info.get('attempted'):
        res = sim.judge()
        row['success'] = res['success']
        row['lifted'] = res['lifted']
        row['force_n'] = round(grip_force(sim), 2)
    return row


def summarize(rows, names):
    """Per variant: held, attempted, paired change against the baseline."""
    base = {(r['object'], r['seed'], r['mu']): r['success']
            for r in rows if r['variant'] == 'baseline'}
    out = []
    for v in names:
        rs = [r for r in rows if r['variant'] == v]
        if not rs:
            continue
        gained = lost = 0
        for r in rs:
            b = base.get((r['object'], r['seed'], r['mu']))
            if b is None:
                continue
            gained += int(r['success'] == 1 and b == 0)
            lost += int(r['success'] == 0 and b == 1)
        held = sum(r['success'] for r in rs)
        att = sum(r['attempted'] for r in rs)
        forces = [r['force_n'] for r in rs if r['success']]
        out.append({'variant': v, 'what': VARIANTS[v][0], 'episodes': len(rs),
                    'attempted': att, 'held': held,
                    'lifted': sum(r['lifted'] for r in rs),
                    'gained_vs_baseline': gained, 'lost_vs_baseline': lost,
                    'net_vs_baseline': gained - lost,
                    'mean_hold_force_n': round(sum(forces) / len(forces), 2)
                    if forces else ''})
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', required=True)
    ap.add_argument('--only', default='')
    ap.add_argument('--append', action='store_true',
                    help='add to the episode file instead of replacing it')
    ap.add_argument('--workers', type=int, default=2)
    args = ap.parse_args(argv)
    names = [n for n in args.only.split(',') if n] or list(VARIANTS)
    if 'baseline' not in names:
        names.insert(0, 'baseline')
    jobs = [(v, o, s, mu) for v in names for o in OBJECTS
            for s in ob.TUNE_SEEDS for mu in FRICTIONS]
    t0 = time.time()
    with mp.Pool(args.workers) as pool:
        rows = pool.map(run_job, jobs, chunksize=4)
    ep_file = args.out.replace('.csv', '_episodes.csv')
    old = []
    if args.append:
        with open(ep_file) as fh:
            old = [r for r in csv.DictReader(fh)
                   if r['variant'] not in names]
        for r in old:
            for k in ('seed', 'attempted', 'success', 'lifted'):
                r[k] = int(r[k])
            r['mu'] = float(r['mu'])
            r['force_n'] = float(r['force_n'])
    rows = old + rows
    with open(ep_file, 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    summary = summarize(rows, [v for v in VARIANTS])
    with open(args.out, 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(summary[0]))
        w.writeheader()
        w.writerows(summary)
    for s in summary:
        print('%-16s held %3d/%3d att %3d  +%d -%d  %s' % (
            s['variant'], s['held'], s['episodes'], s['attempted'],
            s['gained_vs_baseline'], s['lost_vs_baseline'], s['what']))
    print('%.0f s wall' % (time.time() - t0))
    return 0


if __name__ == '__main__':
    sys.exit(main())
