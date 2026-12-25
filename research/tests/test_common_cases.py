"""M3: common case set, error forms and retries (SIM ONLY)."""
import math
from pathlib import Path

import pytest

from grasp_bench import cases as cs
from grasp_bench import export as ex
from grasp_bench import objects as ob
from grasp_bench import run_cases as rc

CASES = Path(__file__).resolve().parents[1] / 'cases'

try:
    from grasp_bench import scene
    HAVE_MODEL = scene.available()
except ImportError:
    scene = None
    HAVE_MODEL = False

needs_model = pytest.mark.skipif(
    not HAVE_MODEL, reason='run research/fetch_models.sh first')


def test_committed_files_are_valid_and_nested():
    small = cs.load(CASES / 'common_150_reachable.json')
    full = cs.load(CASES / 'common_200_full.json')
    assert len(small) == 150 and len(full) == 200
    assert all(c['reachable'] for c in small)
    assert sum(1 for c in full if not c['reachable']) == 50
    assert [c['id'] for c in full[:150]] == [c['id'] for c in small]
    names = {c['object']['bench_name'] for c in small}
    assert names == set(ob.OBJECT_NAMES)


def test_seeds_are_held_out_from_tune_and_test():
    used = {c['seed'] for c in cs.load(CASES / 'common_200_full.json')}
    assert not used & set(ob.TUNE_SEEDS) and not used & set(ob.TEST_SEEDS)


def test_quota_adds_up():
    assert sum(cs.quota(150, 7, k) for k in range(7)) == 150
    assert sum(cs.quota(50, 7, k) for k in range(7)) == 50


def test_generator_is_deterministic_with_a_fake_reach_test():
    def fake(x, y):
        return x < 0.50
    a = cs.make_cases(fake)
    b = cs.make_cases(fake)
    assert a == b
    assert len(a[0]) == 150 and len(a[1]) == 50
    assert all(c['object']['true_xy_base_link'][0] < 0.50 for c in a[0])
    assert all(c['object']['true_xy_base_link'][0] >= 0.50 for c in a[1])


def test_arm_frame_matches_base_link():
    for c in cs.load(CASES / 'common_200_full.json'):
        x, y = c['object']['true_xy_base_link']
        ax, ay, az = c['object']['true_xyz_m']
        assert ax == pytest.approx(x - ex.MOUNT[0], abs=1e-5)
        assert ay == pytest.approx(y, abs=1e-5)
        assert az < 0        # object is below the arm base


def test_per_trial_offset_has_the_set_magnitude():
    case = cs.load(CASES / 'common_150_reachable.json')[3]
    dx, dy = cs.error_offset(case, 0.005, 'per_trial')
    assert math.hypot(dx, dy) == pytest.approx(0.005)
    assert cs.error_offset(case, 0.0, 'per_trial') == (0.0, 0.0)


def test_per_frame_mean_is_smaller_than_one_frame_on_average():
    cases = cs.load(CASES / 'common_150_reachable.json')
    mags = [math.hypot(*cs.error_offset(c, 0.005, 'per_frame'))
            for c in cases]
    rms = math.sqrt(sum(m * m for m in mags) / len(mags))
    # five independent unit vectors: RMS of the mean is 1/sqrt(5) of one
    assert rms == pytest.approx(0.005 / math.sqrt(5), rel=0.2)
    assert max(mags) <= 0.005 + 1e-12


def test_per_frame_with_one_frame_equals_per_trial_size():
    case = cs.load(CASES / 'common_150_reachable.json')[0]
    dx, dy = cs.error_offset(case, 0.005, 'per_frame', frames=1)
    assert math.hypot(dx, dy) == pytest.approx(0.005)


def test_episode_from_case_keeps_the_case_values():
    case = cs.load(CASES / 'common_150_reachable.json')[10]
    ep = cs.episode_from_case(case, 0.005, 'per_frame')
    o = case['object']
    assert ep.x == pytest.approx(o['true_xy_base_link'][0])
    assert ep.spec.mass == pytest.approx(o['mass_kg'])
    assert ep.obj_friction == pytest.approx(o['friction'])
    assert ep.frames == cs.FRAMES and ep.error_m == pytest.approx(0.005)
    assert ep.case_id == case['id']
    sizes = [2 * v for v in ep.spec.size]
    assert sorted(sizes)[-1] > 0.0         # real size, not nominal


def test_v2_episode_error_is_unchanged():
    ep = ob.sample_episode(2000, 'can_lying', 2)
    assert ep.error_m == pytest.approx(0.02)
    assert ep.frames == 1 and ep.case_id == ''


def test_record_marks_error_form_and_frames():
    log = ex.load_grasp_log()
    case = cs.load(CASES / 'common_150_reachable.json')[0]
    ok = {'success': 0, 'lifted': 0, 'max_rise_m': 0.0, 'moved_m': 0.0,
          'floor_hard': 0, 'time_s': 12.0}
    for form, model, frames in (('per_trial', 'per_trial', None),
                                ('per_frame', 'per_frame', cs.FRAMES)):
        ep = cs.episode_from_case(case, 0.005, form)
        rec = ex.build_record(
            ep, case['object']['bench_name'], 'm', {'attempted': 1}, ok,
            run_id='r', time_utc='2026-12-25T00:00:00Z', commit='x',
            engine='test', attempt=2)
        assert log.validate(rec) == []
        assert rec['estimate']['error_model'] == model
        assert rec['estimate']['frames_averaged'] == frames
        assert rec['estimate']['error_sigma_m'] == 0.005
        assert rec['attempt'] == 2
        assert rec['trial_id'].endswith(case['id'])


def test_retry_decision_rules():
    zone = (0.45, 0.0, 0.03, 1.0, 0.1)
    assert rc.retry_decision(zone, 0.03, True, True) == 'success'
    assert rc.retry_decision(zone, 0.03, False, False) == 'not_attempted'
    assert rc.retry_decision(zone, 0.03, False, True) is None
    assert rc.retry_decision((0.45, 0.0, 0.03, 0.5, 0), 0.03, False, True) \
        == 'tipped'
    assert rc.retry_decision((0.45, 0.0, 0.20, 1.0, 0), 0.03, False, True) \
        == 'not_on_floor'
    assert rc.retry_decision((0.80, 0.0, 0.03, 1.0, 0), 0.03, False, True) \
        == 'left_zone'
    assert rc.retry_decision((0.45, 0.35, 0.03, 1.0, 0), 0.03, False, True) \
        == 'left_zone'


def test_retry_case_changes_only_the_error_and_is_repeatable():
    case = cs.load(CASES / 'common_150_reachable.json')[5]
    a = rc.retry_case(case, 2)
    assert a == rc.retry_case(case, 2)
    assert a['error'] != case['error'] and a['object'] == case['object']
    assert a['error'] != rc.retry_case(case, 3)['error']


def test_summary_counts_first_try_apart_from_retries():
    def row(case, attempt, success, reachable=1, obj='can_lying'):
        return {'method': 'm', 'case': case, 'reachable': reachable,
                'object': obj, 'attempt': attempt, 'attempted': 1,
                'success': success, 'time_s': 10.0}
    rows = [row('r0', 1, 1), row('r1', 1, 0), row('r1', 2, 1),
            row('r2', 1, 0), row('r2', 2, 0), row('r2', 3, 0),
            row('u0', 1, 0, reachable=0)]
    s = rc.summarize(rows)
    assert (s['all']['n'], s['all']['first'], s['all']['any']) == (4, 1, 2)
    assert (s['reachable']['n'], s['reachable']['first'],
            s['reachable']['any']) == (3, 1, 2)
    assert s['all']['time_s'] == pytest.approx(70.0 / 4)
    assert 'first try' in rc.format_summary(s)


@needs_model
def test_trial_runs_and_first_try_equals_one_attempt_run():
    case = cs.load(CASES / 'common_150_reachable.json')[2]
    base = ('dev_baseline', case, 0.005, 'per_trial', 5)
    rows3, recs3 = rc.run_trial(base + (3, 'r', 't', 'c'))
    rows1, recs1 = rc.run_trial(base + (1, 'r', 't', 'c'))
    assert len(rows1) == 1 and 1 <= len(rows3) <= 3
    assert rows3[0]['success'] == rows1[0]['success']
    assert rows3[0]['time_s'] == rows1[0]['time_s']
    log = ex.load_grasp_log()
    assert all(log.validate(r) == [] for r in recs3)
    assert [r['attempt'] for r in recs3] == list(range(1, len(recs3) + 1))
