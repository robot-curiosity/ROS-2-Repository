"""Common test set for grasp_bench and any other simulator (M3, SIM ONLY).

A *case* is everything random about one grasp trial, written down so another
simulator can load the same trial: object, size, mass, friction, true pose,
servo lag, torque, and the random directions of the position error. The error
MAGNITUDE and FORM are not in the case, they are run settings, so one file
serves every error level:

* ``per_trial``: the planner sees ONE estimate that is off by ``err_mm`` in the
  case's ``error.angle_rad`` direction (a calibration or mounting offset).
* ``per_frame``: each of ``frames`` detections is off by ``err_mm`` in its own
  direction (``error.frame_angles_rad``) and the planner sees their mean (noise
  that averaging removes).

Files (``research/cases/``, written by this module, schema
``curiosity.grasp_cases/1``): ``common_150_reachable.json`` and
``common_200_full.json`` (the same 150 plus 50 cases that fail the reach test).
Positions are in the arm base frame of docs/GRASP_LOG_FORMAT.md (floor at
z -0.2005 m, CAD, not measured); ``true_xy_base_link`` repeats x, y in
base_link for convenience.

    PYTHONPATH=research python3 -m grasp_bench.cases make research/cases
    PYTHONPATH=research python3 -m grasp_bench.cases check research/cases/*.json

``make`` needs MuJoCo and the SO-101 model (reach test); everything else is
plain Python.
"""
import json
import math
import sys
from dataclasses import replace

import numpy as np

from grasp_bench import VERSION
from grasp_bench import export as ex
from grasp_bench import objects as ob

SCHEMA = 'curiosity.grasp_cases/1'
CASE_SEED0 = 3000            # TUNE 1000-1019 and TEST 2000-2019 are not reused
N_REACHABLE = 150
N_UNREACHABLE = 50
FRAMES = 5
# Reach test: the gripper frame 3 cm above the floor over the TRUE position,
# approach pitch 90 (straight down) down to 45 degrees, roll 0 (IK of
# grasp_bench.ik). Says nothing about whether a method can grasp there.
REACH_Z = 0.03
REACH_PITCHES = (90, 75, 60, 45)
# Extra area the unreachable cases are drawn from: dev accepts |y| up to 0.30
# (ob.ZONE_ABS_Y is 0.20) and a target may be seen a bit beyond the zone.
WIDE_X = (0.35, 0.68)
WIDE_ABS_Y = 0.30


def quota(n_total, n_objects, index):
    """Cases of object number ``index`` when n_total are spread evenly."""
    return n_total // n_objects + (1 if index < n_total % n_objects else 0)


def reachable(x, y):
    """True when IK finds a floor grasp frame over (x, y) (needs MuJoCo)."""
    from grasp_bench import ik
    return any(ik.solve([x, y, REACH_Z], p, 0) is not None
               for p in REACH_PITCHES)


def case_rng(seed, name):
    """Random generator for the extras of a case (directions, wide draws)."""
    return np.random.default_rng([seed, ob.OBJECT_NAMES.index(name), 4242])


def _draw(seed, name, wide):
    """Episode for (seed, name) at 0 error; ``wide`` moves it to WIDE area."""
    ep = ob.sample_episode(seed, name, 0)
    if wide:
        rng = case_rng(seed, name)
        ep = replace(ep, x=float(rng.uniform(*WIDE_X)),
                     y=float(rng.uniform(-WIDE_ABS_Y, WIDE_ABS_Y)))
    return ep


def case_dict(case_id, ep, name, is_reachable):
    """The JSON form of one case."""
    typ, orient = ex.OBJECT_MAP[name]
    spec = ep.spec
    rng = case_rng(ep.seed, name)
    rng.uniform(size=2)                        # keep apart from the wide draw
    angle = float(rng.uniform(-math.pi, math.pi))
    frame_angles = [float(a) for a in rng.uniform(-math.pi, math.pi, FRAMES)]
    axis = ex._long_axis(spec, ep.yaw)
    nominal = ob.OBJECTS[name]
    return {
        'id': case_id,
        'seed': int(ep.seed),
        'reachable': bool(is_reachable),
        'object': {
            'bench_name': name, 'type': typ, 'orientation': orient,
            'size_m': [round(v, 5) for v in ex.object_size_m(spec)],
            'size_scale': round(spec.size[0] / nominal.size[0], 6),
            'mass_kg': round(spec.mass, 6),
            'friction': round(ep.obj_friction, 4),
            'true_xyz_m': ex.to_arm_frame([ep.x, ep.y, spec.rest_z]),
            'true_xy_base_link': [round(ep.x, 5), round(ep.y, 5)],
            'yaw_rad': round(ep.yaw, 5),
            'long_axis_rad': None if axis is None
            else round(ex.wrap_pi(axis), 5)},
        'floor_friction': round(ep.floor_friction, 4),
        'servo_lag_s': round(ep.servo_lag_s, 4),
        'torque_scale': round(ep.torque_scale, 4),
        'error': {'angle_rad': round(angle, 5),
                  'frame_angles_rad': [round(a, 5) for a in frame_angles]}}


def make_cases(is_reachable=None):
    """(reachable cases, unreachable cases) as lists of case dicts."""
    is_reachable = is_reachable or reachable
    names = ob.OBJECT_NAMES
    good = {n: [] for n in names}
    for k, name in enumerate(names):
        want, seed = quota(N_REACHABLE, len(names), k), CASE_SEED0
        while len(good[name]) < want:
            ep = _draw(seed, name, False)
            if is_reachable(ep.x, ep.y):
                good[name].append(ep)
            seed += 1
    bad = {n: [] for n in names}
    for k, name in enumerate(names):
        want, seed = quota(N_UNREACHABLE, len(names), k), CASE_SEED0
        while len(bad[name]) < want:
            ep = _draw(seed, name, True)
            if not is_reachable(ep.x, ep.y):
                bad[name].append(ep)
            seed += 1
        if seed > CASE_SEED0 + 20000:
            raise RuntimeError('not enough unreachable draws')
    good_cases, bad_cases = [], []
    for i in range(max(map(len, good.values()))):          # interleave objects
        for name in names:
            if i < len(good[name]):
                good_cases.append(case_dict('r%03d' % len(good_cases),
                                            good[name][i], name, True))
    for i in range(max(map(len, bad.values()))):
        for name in names:
            if i < len(bad[name]):
                bad_cases.append(case_dict('u%03d' % len(bad_cases),
                                           bad[name][i], name, False))
    return good_cases, bad_cases


def document(cases, title):
    """A whole file (dict) around a list of cases."""
    return {'schema': SCHEMA, 'title': title, 'grasp_bench_version': VERSION,
            'sim_only': True, 'frames_for_per_frame': FRAMES,
            'frame': 'arm base frame (docs/GRASP_LOG_FORMAT.md); floor at '
                     'z = -%.4f m (CAD, not measured)' % ex.MOUNT[2],
            'reach_test': 'gripper frame %.2f m above the floor over the true '
                          'position, approach pitch %s degrees, grasp_bench.ik'
                          % (REACH_Z, '/'.join(map(str, REACH_PITCHES))),
            'error_forms': 'per_trial: one estimate off by err in direction '
                           'error.angle_rad; per_frame: mean of %d detections '
                           'each off by err in its own direction '
                           '(error.frame_angles_rad)' % FRAMES,
            'cases': cases}


def write_all(folder):
    """Generate and write both files into ``folder``; returns their paths."""
    from pathlib import Path
    good, bad = make_cases()
    out = Path(folder)
    out.mkdir(parents=True, exist_ok=True)
    files = {
        'common_150_reachable.json': document(
            good, '150 reachable cases (M3), SIM ONLY'),
        'common_200_full.json': document(
            good + bad, '150 reachable + 50 unreachable cases (M3), SIM ONLY')}
    for name, doc in files.items():
        with open(out / name, 'w', encoding='utf-8') as fh:
            json.dump(doc, fh, indent=1)
            fh.write('\n')
    return [str(out / n) for n in files]


def load(path):
    """The list of cases of a file (checked)."""
    with open(path, encoding='utf-8') as fh:
        doc = json.load(fh)
    problems = check_document(doc)
    if problems:
        raise ValueError('%s: %s' % (path, '; '.join(problems[:5])))
    return doc['cases']


def error_offset(case, err_m, err_form, frames=FRAMES):
    """(dx, dy) the planner sees, metres. Pure function of case and setting."""
    err = case['error']
    if err_m == 0:
        return 0.0, 0.0
    if err_form == 'per_trial':
        a = err['angle_rad']
        return err_m * math.cos(a), err_m * math.sin(a)
    if err_form == 'per_frame':
        angles = err['frame_angles_rad'][:frames]
        return (err_m * sum(math.cos(a) for a in angles) / len(angles),
                err_m * sum(math.sin(a) for a in angles) / len(angles))
    raise ValueError('err_form must be per_trial or per_frame')


def episode_from_case(case, err_m, err_form, frames=FRAMES):
    """``objects.Episode`` for a case at an error setting."""
    o = case['object']
    nominal = ob.OBJECTS[o['bench_name']]
    scale = o['size_scale']
    size = tuple(s * scale for s in nominal.size)
    if 'half_size_m' in o:                     # small_box: sizes per axis
        size = tuple(o['half_size_m'])
    spec = replace(nominal, size=size, mass=o['mass_kg'])
    dx, dy = error_offset(case, err_m, err_form, frames)
    x, y = o['true_xy_base_link']
    mass_scale = o['mass_kg'] / (nominal.mass * scale ** 3)
    n = frames if err_form == 'per_frame' and err_m else 1
    return ob.Episode(
        case['seed'], spec, x, y, o['yaw_rad'], o['friction'],
        case['floor_friction'], case['servo_lag_s'], case['torque_scale'],
        mass_scale, int(round(err_m * 100)), dx, dy, err_m=err_m,
        err_form=err_form if err_m else 'per_trial', frames=n,
        case_id=case['id'])


def check_document(doc):
    """Problems (list of text) of a loaded case file."""
    out = []
    if doc.get('schema') != SCHEMA:
        out.append('schema is not %s' % SCHEMA)
    cases = doc.get('cases') or []
    ids = [c.get('id') for c in cases]
    if len(set(ids)) != len(ids):
        out.append('duplicate case ids')
    for c in cases:
        try:
            o = c['object']
            if o['bench_name'] not in ob.OBJECTS:
                out.append('%s: unknown object' % c['id'])
            if len(c['error']['frame_angles_rad']) < FRAMES:
                out.append('%s: too few frame angles' % c['id'])
            x, y = o['true_xy_base_link']
            if o['true_xyz_m'][0] != round(x - ex.MOUNT[0], 5):
                out.append('%s: arm-frame x does not match base_link x'
                           % c['id'])
            if c['reachable'] != c['id'].startswith(('r', 's')):
                out.append('%s: id and reachable flag disagree' % c['id'])
        except (KeyError, TypeError) as err:
            out.append('%s: missing %s' % (c.get('id'), err))
    return out


def main(argv=None):
    """``make FOLDER`` or ``check FILE...``."""
    args = list(sys.argv[1:] if argv is None else argv)
    if len(args) == 2 and args[0] == 'make':
        for path in write_all(args[1]):
            print('wrote', path)
        return 0
    if len(args) >= 2 and args[0] == 'check':
        bad = False
        for path in args[1:]:
            with open(path, encoding='utf-8') as fh:
                doc = json.load(fh)
            problems = check_document(doc)
            n_ok = sum(1 for c in doc['cases'] if c['reachable'])
            print('%s: %d cases, %d reachable, %d problems' % (
                path, len(doc['cases']), n_ok, len(problems)))
            for p in problems[:10]:
                print('  ', p)
            bad = bad or bool(problems)
        return 1 if bad else 0
    print(__doc__)
    return 2


if __name__ == '__main__':
    sys.exit(main())
