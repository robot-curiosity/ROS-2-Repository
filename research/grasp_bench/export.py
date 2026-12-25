"""Export grasp_bench episodes as shared-format records (M1, SIM ONLY).

Writes ``curiosity.grasp_trial/1`` lines (docs/GRASP_LOG_FORMAT.md), checked
by ``grasp_log.py`` (the repo's one-file checker, loaded from
src/trash_vision/trash_vision/grasp_log.py). Everything here is plain Python
so the record logic is tested without MuJoCo.

Frame (the format's "arm base frame"): the world of grasp_bench has the arm
base body at ``scene.MOUNT`` with no rotation, so arm frame = world - MOUNT.
The floor is at z = -MOUNT z (-0.2005 m, CAD, not measured).

    PYTHONPATH=research python3 -m grasp_bench.export check records.jsonl.gz
    PYTHONPATH=research python3 -m grasp_bench.export compare results.csv records.jsonl.gz
    PYTHONPATH=research python3 -m grasp_bench.export row records.jsonl.gz
"""
import csv
import gzip
import importlib.util
import math
import subprocess
import sys
from pathlib import Path

from grasp_bench import VERSION
from grasp_bench import metrics

REPO = Path(__file__).resolve().parents[2]
_LOG_PATH = REPO / 'src/trash_vision/trash_vision/grasp_log.py'

# Mount of the arm base in base_link (CAD, not measured). Kept equal to
# scene.MOUNT; a test checks they agree (scene needs mujoco, this does not).
MOUNT = (0.267, 0.0, 0.2005)
GRIPPER_TORQUE_FRACTION = 0.5
PUSHED_AWAY_M = 0.05      # object moved more than this without being lifted

# bench object -> (format type, orientation)
OBJECT_MAP = {
    'can_upright': ('can', 'upright'),
    'can_lying': ('can', 'lying'),
    'can_crushed': ('can_crushed', 'flat'),
    'bottle_lying': ('bottle', 'lying'),
    'paper_cup': ('cup', 'upright'),
    'paper_ball': ('paper_ball', 'unknown'),
    'flat_wrapper': ('wrapper', 'flat'),
    'small_box': ('other', 'unknown'),
}


def load_grasp_log():
    """The shared checker module, loaded from its file."""
    spec = importlib.util.spec_from_file_location('grasp_log', _LOG_PATH)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def to_arm_frame(xyz, mount=MOUNT):
    """World (base_link on the floor) point -> arm base frame, metres."""
    return [round(float(v) - float(m), 5) for v, m in zip(xyz, mount)]


def object_size_m(spec):
    """Length, width, height as the object rests (m)."""
    if spec.kind == 'sphere':
        d = 2 * spec.size[0]
        return [d, d, d]
    if spec.kind == 'cylinder':
        r, half = spec.size[0], spec.size[1]
        return ([2 * half, 2 * r, 2 * r] if spec.lying
                else [2 * r, 2 * r, 2 * half])
    return [2 * spec.size[0], 2 * spec.size[1], 2 * spec.size[2]]


def wrap_pi(angle):
    """Angle in (-pi, pi]."""
    return math.pi - (math.pi - angle) % (2 * math.pi)


def classify_failure(info, result, moved_limit=PUSHED_AWAY_M):
    """Format failure word for an episode that did not succeed.

    Rules (the agent's, from the bench's own measurements): not attempted ->
    ``outside_zone`` or ``unreachable`` from the policy's reason; lifted 10 cm
    and then lost -> ``slipped``; a hard floor contact (over 5 N) ->
    ``collision``; the object moved more than 5 cm without a lift ->
    ``pushed_away``; anything else -> ``missed``.
    """
    if not info.get('attempted'):
        reason = str(info.get('reason', ''))
        return 'outside_zone' if reason.startswith('outside') \
            else 'unreachable'
    if int(result['lifted']):
        return 'slipped'
    if int(result['floor_hard']):
        return 'collision'
    if float(result['moved_m']) > moved_limit:
        return 'pushed_away'
    return 'missed'


def build_record(ep, name, method, info, result, *, run_id, time_utc,
                 commit, engine, command=None, est_yaw=None, params=None,
                 gripper_final=None, attempt=1):
    """One shared-format record (a dict) for one episode.

    ``ep`` is an ``objects.Episode`` (after any friction override), ``info``
    the policy's dict, ``result`` the ``GraspSim.score`` dict (or the empty
    result of an unattempted episode), ``command`` None or
    ``{'xyz_world': [...], 'pitch_deg': .., 'roll_deg': .., 'open': ..}``.
    The estimate z is the true z: the bench's error is horizontal only.
    """
    spec = ep.spec
    typ, orient = OBJECT_MAP[name]
    attempted = bool(info.get('attempted'))
    success = attempted and bool(int(result['success']))
    true_xyz = [ep.x, ep.y, spec.rest_z]
    est_xyz = [ep.est_x, ep.est_y, spec.rest_z]
    axis = _long_axis(spec, ep.yaw)
    err_m = ep.error_m
    cmd = command or {}
    notes = ('grasp_bench v%d, jaw-object friction %.2f, floor friction '
             '%.2f, servo lag %.3f s, torque scale %.2f, mass scale %.2f. '
             'Position error is a fixed magnitude in a random direction '
             '(sigma field = that magnitude%s). Failure word chosen by rule '
             '(export.classify_failure). SIM ONLY.' % (
                 VERSION, ep.obj_friction, ep.floor_friction,
                 ep.servo_lag_s, ep.torque_scale, ep.mass_scale,
                 ', per detection; the planner saw the mean of %d' % ep.frames
                 if ep.frames > 1 else ''))
    failure = None if success else classify_failure(info, result)
    rec = {
        'schema': 'curiosity.grasp_trial/1',
        'run_id': run_id,
        'trial_id': ('%s-%s' % (name, ep.case_id) if ep.case_id else
                     '%s-e%d-s%d-mu%.2f' % (name, ep.err_cm, ep.seed,
                                            ep.obj_friction)),
        'attempt': int(attempt),
        'time_utc': time_utc,
        'source': 'sim',
        'engine': engine,
        'code_commit': commit,
        'planner': {'name': method, 'version': 'grasp_bench v%d' % VERSION,
                    'params': params},
        'setup': {'arm_base_height_m': MOUNT[2],
                  'gripper_torque_fraction': GRIPPER_TORQUE_FRACTION,
                  'camera_id': None, 'seed': int(ep.seed)},
        'object': {'type': typ, 'orientation': orient,
                   'size_m': [round(v, 5) for v in object_size_m(spec)],
                   'mass_kg': round(spec.mass, 5),
                   'friction': round(ep.obj_friction, 4),
                   'true_xyz_m': to_arm_frame(true_xyz),
                   'true_yaw_rad': None if axis is None
                   else round(wrap_pi(axis), 5)},
        'estimate': {'xyz_m': to_arm_frame(est_xyz),
                     'yaw_rad': None if est_yaw is None
                     else round(wrap_pi(est_yaw), 5),
                     'error_model': 'none' if err_m == 0 else ep.err_form,
                     'error_sigma_m': round(err_m, 4),
                     'frames_averaged': ep.frames if err_m and
                     ep.err_form == 'per_frame' else None},
        'command': {
            'grasp_xyz_m': to_arm_frame(cmd['xyz_world'])
            if 'xyz_world' in cmd else None,
            'pitch_deg': cmd.get('pitch_deg'),
            'roll_deg': cmd.get('roll_deg'),
            'gripper_open': cmd.get('open')},
        'result': {
            'attempted': attempted,
            'success': success,
            'failure': failure,
            'max_rise_m': float(result['max_rise_m']) if attempted else None,
            'hold_s': 2.0 if success else None,
            'duration_s': float(result['time_s']) if attempted else None,
            'gripper_final': gripper_final if attempted else None,
            'max_load': None, 'max_temp_c': None},
        'files': {'photo_before': None, 'photo_after': None,
                  'samples': None},
        'notes': notes,
    }
    return rec


def _long_axis(spec, yaw):
    """Direction of the longest horizontal side (None for round shapes)."""
    if spec.kind == 'sphere' or (spec.kind == 'cylinder' and not spec.lying):
        return None
    return yaw + math.pi / 2 if spec.kind == 'cylinder' else yaw


def pose_command(q_deg, gripper_open, fk):
    """Command dict from joint angles (deg, 5 values) with forward
    kinematics ``fk(q) -> (position, approach axis, closing axis)``.

    ``pitch_deg`` is negative below horizontal (-90 = straight down), the
    sign of the format's example; ``roll_deg`` is the wrist roll joint.
    """
    pos, axis, _ = fk(q_deg[:5])
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, float(axis[2])))))
    return {'xyz_world': [float(v) for v in pos],
            'pitch_deg': round(pitch, 2),
            'roll_deg': round(float(q_deg[4]), 2),
            'open': None if gripper_open is None else float(gripper_open)}


def git_commit():
    """Short commit hash of the working tree, or 'unknown'."""
    try:
        out = subprocess.run(['git', '-C', str(REPO), 'rev-parse', '--short',
                              'HEAD'], capture_output=True, text=True,
                             timeout=10)
        return out.stdout.strip() or 'unknown'
    except (OSError, subprocess.SubprocessError):
        return 'unknown'


def open_text(path, mode='rt'):
    """Open a plain or gzip text file."""
    if str(path).endswith('.gz'):
        return gzip.open(path, mode, encoding='utf-8')
    return open(path, mode, encoding='utf-8', newline='')


def write_jsonl(path, records):
    """Write records through ``grasp_log.dumps`` (invalid records raise)."""
    log = load_grasp_log()
    with open_text(path, 'wt') as fh:
        for rec in records:
            fh.write(log.dumps(rec) + '\n')


def read_records(path):
    """(records, problems) of a plain or gzip jsonl file."""
    log = load_grasp_log()
    with open_text(path) as fh:
        return log.read(fh)


def compare(csv_path, jsonl_path):
    """Compare per-episode successes of a bench CSV and its records.

    Returns a list of differences (empty means the totals agree: same number
    of episodes, same success count, and the same attempted count).
    """
    with open(csv_path, newline='') as fh:
        rows = list(csv.DictReader(fh))
    records, problems = read_records(jsonl_path)
    out = list(problems)
    n_csv = len(rows)
    k_csv = sum(int(r['success']) for r in rows)
    a_csv = sum(int(r['attempted']) for r in rows)
    k_rec = sum(1 for r in records if r['result']['success'])
    a_rec = sum(1 for r in records if r['result']['attempted'])
    for label, a, b in (('episodes', n_csv, len(records)),
                        ('successes', k_csv, k_rec),
                        ('attempted', a_csv, a_rec)):
        if a != b:
            out.append('%s: csv %d, records %d' % (label, a, b))
    if len(rows) == len(records):       # same order as the run wrote them
        wrong = sum(
            1 for r, rec in zip(rows, records)
            if bool(int(r['success'])) != rec['result']['success']
            or r['object'] != _bench_name(rec)
            or int(r['seed']) != rec['setup']['seed'])
        if wrong:
            out.append('%d episodes differ one by one' % wrong)
    return out


def _bench_name(rec):
    """Bench object name of a record (inverse of OBJECT_MAP, via trial_id)."""
    return rec['trial_id'].split('-e')[0]


def by_group(records, key):
    """(successes, trials) per value of ``key(record)``."""
    out = {}
    for r in records:
        k, n = out.get(key(r), (0, 0))
        out[key(r)] = (k + int(r['result']['success']), n + 1)
    return out


def row_text(records):
    """The numbers of a RESULTS.md row, computed from the records alone."""
    n = len(records)
    k = sum(1 for r in records if r['result']['success'])
    attempted = sum(1 for r in records if r['result']['attempted'])
    lo, hi = metrics.wilson(k, n)
    mus = sorted({round(r['object']['friction'], 2) for r in records})
    by_mu = by_group(records, lambda r: round(r['object']['friction'], 2))
    by_err = by_group(records, lambda r: r['estimate']['error_sigma_m'])
    return ('%d of %d = %.3f (Wilson %.3f-%.3f), %d attempted; by jaw '
            'friction %s of %s; by position error %s of %s (cm 0/1/2/3)' % (
                k, n, k / n, lo, hi, attempted,
                ' / '.join(str(by_mu[m][0]) for m in mus),
                ' / '.join(str(m) for m in mus),
                ' / '.join(str(v[0]) for _, v in sorted(by_err.items())),
                ' / '.join(str(v[1]) for _, v in sorted(by_err.items()))))


def main(argv=None):
    """``check FILE...``, ``compare CSV FILE`` or ``row FILE``."""
    args = list(sys.argv[1:] if argv is None else argv)
    if len(args) >= 2 and args[0] == 'check':
        bad = False
        for path in args[1:]:
            records, problems = read_records(path)
            for p in problems[:20]:
                print('%s: %s' % (path, p))
            s = load_grasp_log().summary(records)
            print('%s: %d valid, %d problems, %d trials, %d first try, '
                  '%d with retries' % (path, len(records), len(problems),
                                       s['trials'], s['first_try'],
                                       s['with_retries']))
            bad = bad or bool(problems)
        return 1 if bad else 0
    if len(args) == 2 and args[0] == 'row':
        records, problems = read_records(args[1])
        print(row_text(records))
        return 1 if problems else 0
    if len(args) == 3 and args[0] == 'compare':
        diffs = compare(args[1], args[2])
        for d in diffs:
            print('DIFFERENT', d)
        print('totals agree' if not diffs else '%d differences' % len(diffs))
        return 1 if diffs else 0
    print(__doc__)
    return 2


if __name__ == '__main__':
    sys.exit(main())
