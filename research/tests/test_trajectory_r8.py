"""R8 trajectory generation: time profiles, shortcutting, summaries, one task."""
import numpy as np
import pytest

from grasp_bench import scene
from trajectory import profiles as pf
from trajectory import report as rp

needs_model = pytest.mark.skipif(
    not scene.available(), reason='run research/fetch_models.sh first')


def test_minjerk_scale_has_zero_slope_at_both_ends():
    s = pf.scale('minjerk', np.linspace(0, 1, 1001))
    assert s[0] == 0 and s[-1] == pytest.approx(1.0)
    assert np.all(np.diff(s) >= 0)
    assert abs(s[1] - s[0]) < 1e-5 and abs(s[-1] - s[-2]) < 1e-5


def test_same_peak_speed_limit_for_both_profiles():
    wp = [[0, 0, 0, 0, 0], [60, 30, -20, 10, 0]]
    for profile in ('stepped', 'minjerk'):
        t, q, qd, qdd, qddd = pf.sample(wp, profile, 30.0)
        assert np.max(np.abs(qd)) == pytest.approx(30.0, rel=0.03)
        assert q[0] == pytest.approx(wp[0]) and q[-1] == pytest.approx(wp[1])


def test_minjerk_takes_1875_times_as_long_for_the_same_limit():
    wp = [[0, 0, 0, 0, 0], [60, 0, 0, 0, 0]]
    ts = pf.sample(wp, 'stepped', 30.0)[0][-1]
    tm = pf.sample(wp, 'minjerk', 30.0)[0][-1]
    assert tm / ts == pytest.approx(pf.PEAK_FACTOR['minjerk'], rel=0.01)


def test_stepped_start_is_an_acceleration_spike_minjerk_is_not():
    wp = [[0, 0, 0, 0, 0], [60, 0, 0, 0, 0]]
    a = pf.smoothness(*[pf.sample(wp, 'stepped', 30.0)[i] for i in (0, 2, 3, 4)])
    b = pf.smoothness(*[pf.sample(wp, 'minjerk', 30.0)[i] for i in (0, 2, 3, 4)])
    assert a['peak_acc'] > 20 * b['peak_acc']
    assert a['peak_jerk'] > 100 * b['peak_jerk']


def test_spline_passes_through_the_waypoints():
    wp = [[0, 0, 0, 0, 0], [20, 10, 0, 0, 0], [30, 40, 5, 0, 0], [10, 50, 5, 0, 0]]
    f = pf.path_function(wp)
    cum = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(wp, axis=0), axis=1))])
    for u, w in zip(cum / cum[-1], wp):
        assert f(np.array([u]))[0] == pytest.approx(w, abs=1e-6)


def test_repeated_waypoints_and_zero_length_path_do_not_crash():
    t, q, qd, qdd, qddd = pf.sample([[1, 2, 3, 4, 5], [1, 2, 3, 4, 5]], 'minjerk', 30.0)
    assert len(t) == 1 and np.all(qd == 0)
    f = pf.path_function([[0, 0], [0, 0], [10, 0]])
    assert f(np.array([1.0]))[0] == pytest.approx([10, 0])


def test_shortcut_removes_detours_only_when_free():
    path = [np.array([0.0, 0]), np.array([0.0, 10]), np.array([10.0, 10]),
            np.array([10.0, 0])]
    rng = np.random.default_rng(0)
    assert len(pf.shortcut(path, lambda a, b: True, rng)) == 2
    assert len(pf.shortcut(path, lambda a, b: False, rng)) == 4


def _row(task, method, planned, hit='0', **kw):
    base = {'layout': 'none', 'task': task, 'x': '0.4', 'y': '0.0',
            'method': method, 'planned': planned, 'blocked': '0', 'hit': hit,
            'out_of_limits': '0', 'duration_s': '2.0', 'peak_acc': '1', 'peak_jerk': '1',
            'tool_dev_m': '0.01', 'clear_frame_m': '0.1', 'tau_peak_frac': '0.2',
            'tau_dyn_frac': '0.1'}
    base.update(kw)
    return base


def test_summary_counts_planned_and_clean():
    rows = [_row('lift', 'a', '1'), _row('lift', 'a', '1', hit='1', x='0.5'),
            _row('lift', 'a', '0', x='0.6', duration_s='')]
    out = rp.summarize(rows)
    assert out[0]['tasks'] == 3 and out[0]['planned'] == 2 and out[0]['clean'] == 1
    assert out[0]['duration_s'] == 2.0


def test_paired_ratio_uses_only_tasks_both_planned():
    rows = [_row('lift', 'a', '1', duration_s='2.0'), _row('lift', 'b', '1', duration_s='4.0'),
            _row('lift', 'a', '1', x='0.5', duration_s='2.0'),
            _row('lift', 'b', '0', x='0.5', duration_s='')]
    assert rp.paired(rows, 'a', 'b', 'duration_s') == (2.0, 1)


@needs_model
def test_descend_task_runs_all_four_methods_and_cartesian_is_straighter():
    from shelf_tolerance import frame as fr
    from shelf_tolerance import route as rt
    from trajectory import traj as tj
    z = 0.2005
    judge = tj.Judge(fr.FrameParams(shelf_z=z, rail_x=5.0, rail_top_z=0.30, margin=0.0))
    plan = rt.pick_plan(z, 0.47, 0.0)
    assert plan is not None
    _, qp, qg, _ = plan
    rows = {}
    with tj.mount_for(z):
        for m in tj.METHODS:
            rows[m] = tj.run_method(m, judge, qp, qg, False, False,
                                    np.random.default_rng(1))
    assert all(r['planned'] == 1 for r in rows.values())
    assert rows['joint_stepped']['duration_s'] < rows['joint_minjerk']['duration_s']
    assert rows['joint_stepped']['peak_jerk'] > rows['joint_minjerk']['peak_jerk']
    assert rows['cartesian_minjerk']['tool_dev_m'] < rows['joint_minjerk']['tool_dev_m']
    assert rows['joint_minjerk']['tau_peak_nm'] > 0
