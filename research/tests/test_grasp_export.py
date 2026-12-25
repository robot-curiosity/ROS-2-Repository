"""M1: grasp_bench episodes written as shared-format records (SIM ONLY)."""
import csv
import math

import pytest

from grasp_bench import export as ex
from grasp_bench import objects as ob

try:
    from grasp_bench import scene
    HAVE_MODEL = scene.available()
except ImportError:      # mujoco missing
    scene = None
    HAVE_MODEL = False

needs_model = pytest.mark.skipif(
    not HAVE_MODEL, reason='run research/fetch_models.sh first')

OK_RESULT = {'success': 1, 'lifted': 1, 'max_rise_m': 0.14, 'moved_m': 0.2,
             'floor_hard': 0, 'time_s': 11.8}
FAIL_RESULT = dict(OK_RESULT, success=0, lifted=0, max_rise_m=0.01,
                   moved_m=0.0)


def record(name='can_lying', err=2, seed=2000, result=None, info=None,
           command=None):
    ep = ob.sample_episode(seed, name, err)
    return ep, ex.build_record(
        ep, name, 'test_method', info or {'attempted': 1}, result or OK_RESULT,
        run_id='r1', time_utc='2026-12-24T00:00:00Z', commit='abc1234',
        engine='mujoco test', command=command, gripper_final=3.0)


def test_success_record_is_valid_and_complete():
    log = ex.load_grasp_log()
    _, rec = record()
    assert log.validate(rec) == []
    assert rec['result']['success'] is True
    assert rec['result']['failure'] is None
    assert rec['result']['hold_s'] == 2.0
    assert rec['source'] == 'sim'
    assert rec['setup']['gripper_torque_fraction'] == 0.5


def test_failure_and_unattempted_records_are_valid():
    log = ex.load_grasp_log()
    _, miss = record(result=FAIL_RESULT)
    assert log.validate(miss) == []
    assert miss['result']['failure'] == 'missed'
    assert miss['result']['hold_s'] is None
    _, skipped = record(result=FAIL_RESULT, info={
        'attempted': 0, 'reason': 'target not reachable by the arm'})
    assert log.validate(skipped) == []       # unreachable targets are kept
    assert skipped['result']['attempted'] is False
    assert skipped['result']['failure'] == 'unreachable'
    assert skipped['result']['max_rise_m'] is None


def test_a_success_that_did_not_lift_is_refused_by_the_checker():
    _, rec = record()
    rec['result']['max_rise_m'] = 0.05
    with pytest.raises(ValueError):
        ex.load_grasp_log().dumps(rec)


def test_failure_words():
    no = {'attempted': 0, 'reason': 'outside pick zone (x 0.30 m)'}
    assert ex.classify_failure(no, FAIL_RESULT) == 'outside_zone'
    no = {'attempted': 0, 'reason': 'no IK for pre pose'}
    assert ex.classify_failure(no, FAIL_RESULT) == 'unreachable'
    yes = {'attempted': 1}
    assert ex.classify_failure(yes, FAIL_RESULT) == 'missed'
    assert ex.classify_failure(
        yes, dict(FAIL_RESULT, lifted=1)) == 'slipped'
    assert ex.classify_failure(
        yes, dict(FAIL_RESULT, floor_hard=1)) == 'collision'
    assert ex.classify_failure(
        yes, dict(FAIL_RESULT, moved_m=0.2)) == 'pushed_away'
    # lifted wins over a floor hit, a hit wins over a push
    assert ex.classify_failure(
        yes, dict(FAIL_RESULT, lifted=1, floor_hard=1)) == 'slipped'
    assert ex.classify_failure(
        yes, dict(FAIL_RESULT, floor_hard=1, moved_m=0.2)) == 'collision'


def test_positions_are_in_the_arm_base_frame():
    ep, rec = record(name='can_upright', err=0)
    x, y, z = rec['object']['true_xyz_m']
    assert x == pytest.approx(ep.x - 0.267, abs=1e-5)
    assert y == pytest.approx(ep.y, abs=1e-5)
    # floor is 0.2005 m below the arm base; the can centre is half a can up
    assert z == pytest.approx(ep.spec.rest_z - 0.2005, abs=1e-5)
    assert z < -0.1 and rec['estimate']['xyz_m'][2] == z
    assert rec['estimate']['error_model'] == 'none'
    assert rec['estimate']['error_sigma_m'] == 0.0


def test_error_model_and_distance_match_the_episode():
    for err in (1, 2, 3):
        ep, rec = record(err=err)
        t, e = rec['object']['true_xyz_m'], rec['estimate']['xyz_m']
        assert math.hypot(e[0] - t[0], e[1] - t[1]) == pytest.approx(
            err / 100.0, abs=2e-5)
        assert rec['estimate']['error_model'] == 'per_trial'
        assert rec['estimate']['error_sigma_m'] == err / 100.0
        assert rec['setup']['seed'] == ep.seed


def test_object_sizes_and_types():
    spec = ob.OBJECTS
    assert ex.object_size_m(spec['can_lying']) == pytest.approx(
        [0.121, 0.066, 0.066])
    assert ex.object_size_m(spec['can_upright']) == pytest.approx(
        [0.066, 0.066, 0.121])
    assert ex.object_size_m(spec['paper_ball']) == pytest.approx([0.07] * 3)
    assert ex.object_size_m(spec['flat_wrapper']) == pytest.approx(
        [0.12, 0.08, 0.004])
    assert set(ex.OBJECT_MAP) == set(ob.OBJECT_NAMES) | {'small_box'}   # M4
    log = ex.load_grasp_log()
    for typ, orient in ex.OBJECT_MAP.values():
        assert typ in log.OBJECTS and orient in log.ORIENTATIONS


def test_yaw_is_the_long_side_and_null_for_round_shapes():
    _, can = record(name='can_lying', seed=2001)
    ep = ob.sample_episode(2001, 'can_lying', 2)
    assert can['object']['true_yaw_rad'] == pytest.approx(
        ex.wrap_pi(ep.yaw + math.pi / 2), abs=1e-4)
    _, ball = record(name='paper_ball')
    assert ball['object']['true_yaw_rad'] is None
    assert -math.pi < ex.wrap_pi(7.0) <= math.pi


def test_command_from_forward_kinematics():
    def fake_fk(q):
        return [0.30, 0.0, -0.18], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]
    cmd = ex.pose_command([0, 10, 20, 30, 69, 50], 50, fake_fk)
    assert cmd['pitch_deg'] == -90.0 and cmd['roll_deg'] == 69.0
    _, rec = record(command=cmd)
    assert rec['command']['grasp_xyz_m'] == pytest.approx(
        [0.30 - 0.267, 0.0, -0.18 - 0.2005])
    assert rec['command']['gripper_open'] == 50.0
    _, none = record()
    assert none['command']['grasp_xyz_m'] is None


def test_mount_matches_the_scene():
    if scene is None:
        pytest.skip('mujoco missing')
    assert tuple(scene.MOUNT) == ex.MOUNT


def test_write_read_gzip_and_compare_with_csv(tmp_path):
    records = []
    for seed in range(2000, 2004):
        _, rec = record(seed=seed, result=OK_RESULT if seed % 2 else FAIL_RESULT)
        records.append(rec)
    path = tmp_path / 'r.jsonl.gz'
    ex.write_jsonl(str(path), records)
    back, problems = ex.read_records(str(path))
    assert problems == [] and len(back) == 4
    csv_path = tmp_path / 'r.csv'
    with open(csv_path, 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=['success', 'attempted', 'object',
                                           'seed'])
        w.writeheader()
        for r in records:
            w.writerow({'success': int(r['result']['success']),
                        'attempted': 1, 'object': 'can_lying',
                        'seed': r['setup']['seed']})
    assert ex.compare(str(csv_path), str(path)) == []
    with open(csv_path, 'w', newline='') as fh:     # one success too many
        w = csv.DictWriter(fh, fieldnames=['success', 'attempted', 'object',
                                           'seed'])
        w.writeheader()
        for r in records:
            w.writerow({'success': 1, 'attempted': 1, 'object': 'can_lying',
                        'seed': r['setup']['seed']})
    assert any('successes' in d for d in ex.compare(str(csv_path), str(path)))
    assert ex.main(['check', str(path)]) == 0


def test_groups_count_successes():
    records = [record(seed=s, result=OK_RESULT if s % 2 else FAIL_RESULT)[1]
               for s in range(2000, 2006)]
    got = ex.by_group(records, lambda r: r['object']['type'])
    assert got == {'can': (3, 6)}


@needs_model
def test_one_real_episode_exports_a_valid_record():
    from grasp_bench import run as rn
    job = ('scripted_yaw_aligned', 'can_lying', 0, 2000, 0.8, 1.0,
           'r', '2026-12-24T00:00:00Z', 'abc1234')
    row = rn.run_one(job)
    rec = row.pop('_record')
    assert ex.load_grasp_log().validate(rec) == []
    assert rec['result']['success'] == bool(int(row['success']))
    assert rec['result']['attempted'] == bool(int(row['attempted']))
    assert rec['planner']['params']['roll'] == 'yaw'
    assert rec['command']['pitch_deg'] == pytest.approx(-90.0, abs=1.0)
    assert rec['estimate']['yaw_rad'] is not None


def test_row_text_counts_from_records_alone():
    records = [record(seed=s, err=s % 4,
                      result=OK_RESULT if s % 2 else FAIL_RESULT)[1]
               for s in range(2000, 2008)]
    text = ex.row_text(records)
    assert text.startswith('4 of 8 = 0.500')
    assert '8 attempted' in text
