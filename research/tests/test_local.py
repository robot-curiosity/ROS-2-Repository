"""Fast checks of the R17 local avoidance planners (no full episodes)."""
import math

import numpy as np
import pytest

from nav_bench import interface as itf
from nav_bench import local as lc
from nav_bench import run, sim
from nav_bench import world as wl
from nav_bench.method_local import LocalMethod, parse


def ctx(vg, wg, pts, margin=0.15, seed=0):
    """A planner context for points in the base frame."""
    pts = np.asarray(pts, dtype=float).reshape(-1, 2)
    c0 = lc.start_clearance(pts)
    return lc.Ctx(vg, wg, pts, c0, lc.threshold(c0, margin),
                  np.random.default_rng(seed))


def obs_with(rng_by_name, t=1.0, odom=(0.0, 0.0, 0.0)):
    """An observation with the given sonar ranges, all stamped now."""
    names = itf.SONAR_NAMES
    sonar = {n: rng_by_name.get(n, 4.0) for n in names}
    return itf.Observation(t=t, odom=odom, sonar=sonar,
                           sonar_stamp={n: t for n in names})


# -- geometry ---------------------------------------------------------------

def test_body_sdf_is_the_gap_to_the_rectangle():
    assert lc.body_sdf(np.array([0.25 + 0.3]), np.array([0.0]))[0] == \
        pytest.approx(0.3)
    assert lc.body_sdf(np.array([0.0]), np.array([0.28 + 0.2]))[0] == \
        pytest.approx(0.2)
    assert lc.body_sdf(np.array([0.0]), np.array([0.0]))[0] < 0.0
    corner = lc.body_sdf(np.array([0.25 + 0.3]), np.array([0.28 + 0.4]))[0]
    assert corner == pytest.approx(0.5)


def test_straight_rollout_reaches_the_distance_and_finds_a_wall():
    x, y, th = lc.simulate(np.full((1, 10), 0.2), np.zeros((1, 10)), 0.15)
    assert x[0, -1] == pytest.approx(0.3) and abs(y[0, -1]) < 1e-9
    wall = np.array([[0.25 + 0.2, 0.0]])
    gap = lc.rollout_sdf(wall, x, y, th)[0]
    assert gap[0] == pytest.approx(0.2 - 0.03)
    assert gap[-1] == pytest.approx(0.2 - 0.3, abs=1e-9)


def test_turn_in_place_sweeps_the_corners():
    pt = [[0.0, 0.28 + 0.08]]        # beside the body, outside the corner arc
    assert lc.make_ok(np.array(pt), 0.05)(0.0, 0.0)
    # Turning swings a corner (radius 0.375) through a point 0.36 m out.
    assert not lc.make_ok(np.array(pt), 0.05)(0.0, 1.0)


def test_threshold_never_demands_more_than_the_present_gap():
    assert lc.threshold(1.0, 0.15) == 0.15
    assert lc.threshold(0.05, 0.15) == pytest.approx(0.047)
    assert lc.threshold(-0.02, 0.15) < -0.02


# -- sonar map --------------------------------------------------------------

def test_an_echo_becomes_a_point_at_the_sensor_ray():
    m = lc.SonarMap()
    m.update(obs_with({'front_1': 1.0}))
    pts = m.points_base((0.0, 0.0, 0.0))
    assert len(pts) == 1
    sx, sy, sh = sim.SONAR_POSE['front_1']
    assert pts[0] == pytest.approx([sx + math.cos(sh), sy + math.sin(sh)])


def test_points_follow_the_robot_when_it_moves():
    m = lc.SonarMap(memory_s=5.0)
    m.update(obs_with({'front_1': 1.0}))
    here = m.points_base((0.0, 0.0, 0.0))[0]
    there = m.points_base((0.5, 0.0, 0.0))[0]
    assert there[0] == pytest.approx(here[0] - 0.5)


def test_without_memory_only_the_newest_echo_of_a_sensor_stays():
    m = lc.SonarMap(memory_s=0.0)
    m.update(obs_with({'front_1': 1.0}, t=1.0))
    m.update(obs_with({'front_1': 0.8}, t=1.2))
    assert len(m.points_base((0.0, 0.0, 0.0))) == 1
    m = lc.SonarMap(memory_s=2.0)
    m.update(obs_with({'front_1': 1.0}, t=1.0))
    m.update(obs_with({'front_1': 0.8}, t=1.2))
    assert len(m.points_base((0.0, 0.0, 0.0))) == 2


def test_memory_expires_and_a_stale_sensor_is_dropped():
    m = lc.SonarMap(memory_s=1.0)
    m.update(obs_with({'front_1': 1.0}, t=1.0))
    o = obs_with({}, t=1.0)
    o.sonar_stamp['front_1'] = 1.0      # nothing new
    o.t = 2.5                            # 1.5 s old: beyond memory, kept as newest
    m.update(o)
    assert len(m.points_base((0, 0, 0))) == 1
    o.t = 3.5                            # beyond STALE_KEEP_S
    m.update(o)
    assert len(m.points_base((0, 0, 0))) == 0


def test_a_free_reading_clears_old_points_in_its_cone():
    m = lc.SonarMap(memory_s=5.0)
    m.update(obs_with({'front_1': 1.0}, t=1.0))
    m.update(obs_with({'front_1': 4.0}, t=1.3))
    assert len(m.points_base((0, 0, 0))) == 0


def test_points_far_away_are_ignored():
    m = lc.SonarMap()
    m.update(obs_with({'front_1': 3.0}))
    assert len(m.points_base((0, 0, 0))) == 0


# -- planners ---------------------------------------------------------------

AHEAD = [[0.25 + 0.30, 0.0]]        # 0.30 m gap straight ahead


@pytest.mark.parametrize('name', lc.PLANNERS)
def test_a_clear_world_changes_nothing_much(name):
    plan = lc.make_planner(name)
    v, w = plan(ctx(0.2, 0.0, []))
    assert v == pytest.approx(0.2, abs=0.06)
    assert abs(w) < 0.35


@pytest.mark.parametrize('name', lc.PLANNERS)
def test_every_planner_output_passes_the_shared_check(name):
    plan = lc.make_planner(name)
    pts = np.array(AHEAD + [[0.4, 0.3], [0.2, -0.45]])
    c = ctx(0.2, 0.0, pts)
    v, w = lc.swept_filter(c.pts, *plan(c), c.thr)
    assert lc.make_ok(c.pts, c.thr)(v, w)


@pytest.mark.parametrize('name', ['potfield', 'vfh', 'dwa', 'pursuit', 'mppi'])
def test_an_obstacle_straight_ahead_is_not_driven_into(name):
    plan = lc.make_planner(name)
    pts = np.array([[0.25 + 0.17, 0.0]])       # 0.17 m gap, wanted 0.2 m/s
    c = ctx(0.2, 0.0, pts)
    v, w = lc.swept_filter(c.pts, *plan(c), c.thr)
    x, y, th = lc.simulate(np.full((1, 6), v), np.full((1, 6), w), 0.15)
    assert lc.rollout_sdf(c.pts, x, y, th).min() >= c.thr - 1e-9
    assert v < 0.2 or abs(w) > 0.1


@pytest.mark.parametrize('name', ['vfh', 'dwa'])
def test_steering_planners_go_around_to_the_open_side(name):
    plan = lc.make_planner(name)
    # A wall piece ahead and to the right: the way left is open.
    pts = np.array([[0.65, -0.1], [0.65, -0.3], [0.5, -0.5]])
    c = ctx(0.2, 0.0, pts)
    v, w = lc.swept_filter(c.pts, *plan(c), c.thr)
    assert w >= -1e-9


def test_dwa_prefers_the_wanted_twist_when_it_is_clear():
    v, w = lc.plan_dwa(ctx(0.2, 0.3, [[1.2, 1.2]]))
    assert (v, w) == pytest.approx((0.2, 0.3), abs=0.09)


def test_pursuit_brakes_in_proportion_to_the_free_distance():
    far = lc.plan_pursuit(ctx(0.2, 0.0, [[0.25 + 0.55, 0.0]]), brake=0.4)
    near = lc.plan_pursuit(ctx(0.2, 0.0, [[0.25 + 0.22, 0.0]]), brake=0.4)
    assert far[0] >= near[0]
    stopped = lc.plan_pursuit(ctx(0.2, 0.0, [[0.25 + 0.16, 0.05]]))
    assert stopped[0] == 0.0 and stopped[1] < 0.0   # point on the left: turn right


def test_potfield_pushes_away_from_a_point_on_one_side():
    left = lc.plan_potfield(ctx(0.2, 0.0, [[0.45, 0.2]]), k_rep=0.02)
    right = lc.plan_potfield(ctx(0.2, 0.0, [[0.45, -0.2]]), k_rep=0.02)
    assert left[1] < 0.0 < right[1]


def test_vfh_turn_in_place_flips_away_from_a_blocked_side():
    # Wanted: turn left in place. Points block the left; open on the right.
    pts = np.array([[0.0, 0.5], [0.2, 0.5], [-0.2, 0.5], [0.4, 0.35]])
    v, w = lc.plan_vfh(ctx(0.0, 0.5, pts))
    assert v == 0.0 and w <= 0.0


def test_mppi_brakes_for_a_point_ahead_instead_of_stopping_dead():
    plan = lc.make_planner('mppi')
    v, w = plan(ctx(0.2, 0.0, AHEAD))
    assert 0.0 < v < 0.2


def test_mppi_is_repeatable_for_one_seed_and_keeps_state():
    a, b = lc.make_planner('mppi'), lc.make_planner('mppi')
    pts = np.array(AHEAD)
    assert a(ctx(0.2, 0.0, pts, seed=3)) == b(ctx(0.2, 0.0, pts, seed=3))
    assert a.u is not None


def test_unknown_planner_name_is_refused():
    with pytest.raises(ValueError):
        lc.make_planner('nope')
    with pytest.raises(ValueError):
        parse('local:nope')


# -- the method wrapper -----------------------------------------------------

def test_parse_splits_planner_and_numbers():
    assert parse('local:dwa,w_clear=2,mem=2') == (
        'dwa', {'w_clear': 2.0, 'mem': 2.0})
    assert parse('local') == ('filter', {})


def test_registered_in_run_make_method():
    m = run.make_method('local:dwa,w_clear=2,mem=2,margin=0.2')
    assert isinstance(m, LocalMethod)
    assert m.mem == 2.0 and m.margin == 0.2 and m.options == {'w_clear': 2.0}


def test_the_behavior_is_not_given_the_sonars_while_searching():
    m = run.make_method('local:filter')
    info = itf.EpisodeInfo(search_area=(-2, 2, -2, 2), duration_s=60,
                           rate_hz=10, pick_zone=(0.35, 0.56))
    m.reset(info, np.random.default_rng(0))
    # Dev alone would stop at 0.1 m ahead and spin; the wrapper asks the
    # planner (filter: no steering), whose swept check stops the robot.
    act = m.step(obs_with({'front_1': 0.1, 'front_2': 0.1}, t=1.0))
    assert math.isfinite(act.linear) and math.isfinite(act.angular)
    assert act.linear <= 0.0 + 1e-9


def test_escape_starts_after_two_idle_seconds_and_reverses_if_clear():
    m = run.make_method('local:filter')
    info = itf.EpisodeInfo(search_area=(-2, 2, -2, 2), duration_s=60,
                           rate_hz=10, pick_zone=(0.35, 0.56))
    m.reset(info, np.random.default_rng(0))
    blocked = {'front_1': 0.2, 'front_2': 0.2}
    t = 0.0
    while t < 2.6 and m.stats['escapes'] == 0:
        t += 0.1
        m.step(obs_with(blocked, t=t))
    assert m.stats['escapes'] == 1
    assert m._escape_cmd == (-0.1, 0.0)
    assert m.stats['blocked_ticks'] >= 15


def test_short_episodes_run_for_every_planner_and_stay_finite():
    for name in lc.PLANNERS:
        world = wl.make_world('yard_obstacles', 'dense', 1000)
        method = run.make_method('local:%s' % name)
        row = sim.Episode(world, method, sim.SimParams(duration_s=40.0),
                          seed=1000).run()
        assert all(math.isfinite(v) for v in row.values()
                   if isinstance(v, float) and not math.isnan(v))
        assert row['distance_m'] >= 0.0


def test_slower_sonar_cycle_option_reaches_the_sim():
    jobs = run.jobs_for('dev_baseline', (1000,), sonar_gap=0.15)
    assert all(len(j) == 6 and j[5] == 0.15 for j in jobs)
    assert all(len(j) == 5 for j in run.jobs_for('dev_baseline', (1000,)))


def test_stale_timeout_option_reaches_dev_parameters_and_the_map():
    m = run.make_method('local:potfield,k_rep=0.016,mem=2,stale=4')
    assert m.params['sonar_stale_timeout'] == 4.0
    assert m.options == {'k_rep': 0.016}
    info = itf.EpisodeInfo(search_area=(-2, 2, -2, 2), duration_s=60,
                           rate_hz=10, pick_zone=(0.35, 0.56))
    m.reset(info, np.random.default_rng(0))
    assert m.smap.keep_s == 4.0
    d = run.make_method('dev_baseline:stale=4')
    assert d.params['sonar_stale_timeout'] == 4.0
    assert run.make_method('dev_baseline').params['sonar_stale_timeout'] == 2.0


def test_default_sonar_cycle_leaves_only_half_a_second_before_dev_stops():
    # Longest revisit of any sensor in the sim's front_priority order, from
    # the sim's own timing, against dev's stale timeout (R17 finding).
    from nav_bench.baseline_dev import load_params
    p = sim.SimParams()
    slots = 18       # front pair fired between every other sensor: 8 + 10
    worst = slots * (p.settle_gap_s + p.echo_timeout_s)
    assert worst == pytest.approx(1.53, abs=0.01)
    assert load_params()['sonar_stale_timeout'] - worst < 0.5
