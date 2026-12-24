"""Shared grasp-trial log format (docs/GRASP_LOG_FORMAT.md). No dependencies.

One JSON object per line, one line per grasp ATTEMPT. The same format is used
by both simulators and by the real arm, so results can be compared.

Check a file:  python3 grasp_log.py trials.jsonl
"""
import json
import math
import sys

SCHEMA = 'curiosity.grasp_trial/1'

SOURCES = ('sim', 'real', 'dry_run')
OBJECTS = ('can', 'can_crushed', 'bottle', 'cup', 'paper_ball', 'wrapper',
           'other')
ORIENTATIONS = ('upright', 'lying', 'flat', 'unknown')
ERROR_MODELS = ('none', 'per_trial', 'per_frame', 'measured', 'unknown')
FAILURES = ('unreachable', 'outside_zone', 'no_detection', 'plan_rejected',
            'collision', 'missed', 'pushed_away', 'slipped', 'overload',
            'overheat', 'timeout', 'stopped_by_human', 'dry_run', 'other')

LIFT_GOAL_M = 0.10
HOLD_GOAL_S = 2.0

NUM = 'number'
# path -> (type, required, may be null)
FIELDS = {
    'schema': (str, True, False),
    'run_id': (str, True, False),
    'trial_id': (str, True, False),
    'attempt': (int, True, False),
    'time_utc': (str, True, False),
    'source': (str, True, False),
    'engine': (str, True, False),
    'code_commit': (str, True, False),
    'planner.name': (str, True, False),
    'planner.version': (str, True, False),
    'planner.params': (dict, False, True),
    'setup.arm_base_height_m': (NUM, True, False),
    'setup.gripper_torque_fraction': (NUM, True, False),
    'setup.camera_id': (str, False, True),
    'setup.seed': (int, False, True),
    'object.type': (str, True, False),
    'object.orientation': (str, True, False),
    'object.size_m': (list, True, True),
    'object.mass_kg': (NUM, True, True),
    'object.friction': (NUM, False, True),
    'object.true_xyz_m': (list, True, True),
    'object.true_yaw_rad': (NUM, True, True),
    'estimate.xyz_m': (list, True, True),
    'estimate.yaw_rad': (NUM, True, True),
    'estimate.error_model': (str, True, False),
    'estimate.error_sigma_m': (NUM, True, True),
    'estimate.frames_averaged': (int, True, True),
    'command.grasp_xyz_m': (list, True, True),
    'command.pitch_deg': (NUM, False, True),
    'command.roll_deg': (NUM, False, True),
    'command.gripper_open': (NUM, False, True),
    'result.attempted': (bool, True, False),
    'result.success': (bool, True, False),
    'result.failure': (str, True, True),
    'result.max_rise_m': (NUM, True, True),
    'result.hold_s': (NUM, True, True),
    'result.duration_s': (NUM, True, True),
    'result.gripper_final': (NUM, False, True),
    'result.max_load': (NUM, False, True),
    'result.max_temp_c': (NUM, False, True),
    'files': (dict, False, True),
    'notes': (str, False, True),
}
CHOICES = {
    'source': SOURCES,
    'object.type': OBJECTS,
    'object.orientation': ORIENTATIONS,
    'estimate.error_model': ERROR_MODELS,
    'result.failure': FAILURES,
}
_MISSING = object()


def _get(record, path):
    cur = record
    for key in path.split('.'):
        if not isinstance(cur, dict) or key not in cur:
            return _MISSING
        cur = cur[key]
    return cur


def _type_ok(value, kind):
    if kind == NUM or kind is int:
        if isinstance(value, bool):
            return False
        if kind is int:
            return isinstance(value, int)
        return isinstance(value, (int, float)) and math.isfinite(value)
    if kind is list:
        return (isinstance(value, list) and len(value) == 3
                and all(_type_ok(v, NUM) for v in value))
    return isinstance(value, kind)


def validate(record):
    """Return a list of problems; an empty list means the record is valid."""
    if not isinstance(record, dict):
        return ['record is not a JSON object']
    problems = []
    for path, (kind, required, nullable) in FIELDS.items():
        value = _get(record, path)
        if value is _MISSING:
            if required:
                problems.append('%s: missing' % path)
        elif value is None:
            if not nullable:
                problems.append('%s: must not be null' % path)
        elif not _type_ok(value, kind):
            problems.append('%s: wrong type or not finite' % path)
        elif path in CHOICES and value not in CHOICES[path]:
            problems.append('%s: %r is not one of %s' % (
                path, value, ', '.join(CHOICES[path])))
    if problems:
        return problems
    if record['schema'] != SCHEMA:
        problems.append('schema: expected %s' % SCHEMA)
    if record['attempt'] < 1:
        problems.append('attempt: counts from 1')
    result = record['result']
    if result['success']:
        if record['source'] == 'dry_run' or not result['attempted']:
            problems.append('result.success: impossible without an attempt')
        if result['failure'] is not None:
            problems.append('result.failure: must be null on success')
        if (result['max_rise_m'] or 0.0) < LIFT_GOAL_M:
            problems.append('result.max_rise_m: success needs %.2f m'
                            % LIFT_GOAL_M)
        if (result['hold_s'] or 0.0) < HOLD_GOAL_S:
            problems.append('result.hold_s: success needs %.0f s'
                            % HOLD_GOAL_S)
    elif result['failure'] is None:
        problems.append('result.failure: needed when not successful')
    return problems


def dumps(record):
    """Return the record as one JSON line; ValueError if it is invalid."""
    problems = validate(record)
    if problems:
        raise ValueError('; '.join(problems))
    return json.dumps(record, sort_keys=True, allow_nan=False)


def read(lines):
    """Return (records, problems) from JSON lines; blank lines are skipped."""
    records, problems = [], []
    seen = set()
    for number, line in enumerate(lines, 1):
        if not line.strip():
            continue
        try:
            record = json.loads(line)
        except ValueError:
            problems.append('line %d: not valid JSON' % number)
            continue
        found = validate(record)
        if not found:
            key = (record['run_id'], record['trial_id'], record['attempt'])
            if key in seen:
                found = ['duplicate run_id/trial_id/attempt']
            seen.add(key)
        if found:
            problems += ['line %d: %s' % (number, p) for p in found]
        else:
            records.append(record)
    return records, problems


def summary(records):
    """
    Count trials the two ways that matter.

    ``first_try`` counts attempt 1 only; ``with_retries`` counts a trial as
    won if any attempt won. Dry runs are left out.
    """
    first, final = {}, {}
    for r in records:
        if r['source'] == 'dry_run':
            continue
        key = (r['run_id'], r['trial_id'])
        won = r['result']['success']
        final[key] = final.get(key, False) or won
        if r['attempt'] == 1:
            first[key] = won
    return {'trials': len(final), 'first_try': sum(first.values()),
            'with_retries': sum(final.values())}


def main(argv=None):
    """Validate the files named on the command line."""
    paths = sys.argv[1:] if argv is None else argv
    if not paths:
        print(__doc__)
        return 2
    bad = False
    for path in paths:
        with open(path, encoding='utf-8') as f:
            records, problems = read(f)
        for p in problems:
            print('%s: %s' % (path, p))
        s = summary(records)
        print('%s: %d valid attempts, %d problems, %d trials, '
              '%d won on the first try, %d won with retries' % (
                  path, len(records), len(problems), s['trials'],
                  s['first_try'], s['with_retries']))
        bad = bad or bool(problems)
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
