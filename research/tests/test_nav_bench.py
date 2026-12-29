"""Fast checks of the nav_bench simulator (each test is a few seconds at most)."""
import math

import numpy as np
import pytest

from dev_snapshot import camera_footprint as cf
from dev_snapshot import ground_projection as gp
from nav_bench import interface as itf
from nav_bench import metrics as mt
from nav_bench import run, sim
from nav_bench import world as wl
from nav_bench.baseline_dev import DevBaseline, load_params


class Stay(itf.Method):
    """Never moves."""

    name = 'stay'

    def step(self, obs):
        return itf.Action()


class Drive(itf.Method):
    """Constant velocity command."""

    name = 'drive'

    def __init__(self, v, w):
        self.v, self.w = v, w

    def step(self, obs):
        return itf.Action(self.v, self.w)


class PickOnce(itf.Method):
    """Ask for one pick at the first tick, then deposit and stow."""

    name = 'pick_once'

    def __init__(self):
        self.results = []
        self.asked = False

    def step(self, obs):
        if not self.asked and not obs.arm_busy:
            self.asked = True
            return itf.Action(arm_action='pick')
        return itf.Action()

    def arm_result(self, success, now, action):
        self.results.append((action, success, round(now, 2)))


def empty_world(items=(), walled=False, size=(8.0, 8.0), start=(4.0, 4.0, 0.0)):
    return wl.World('open_yard', 'sparse', 1, size[0], size[1],
                    items=np.array(items, dtype=float).reshape(-1, 2),
                    start=start, walled=walled)


def test_worlds_are_reproducible_and_valid():
    for layout in wl.LAYOUTS:
        for litter in wl.LITTER:
            a = wl.make_world(layout, litter, 2000)
            b = wl.make_world(layout, litter, 2000)
            assert np.array_equal(a.items, b.items)
            assert np.array_equal(a.boxes, b.boxes)
            assert wl.clearance(a, a.start) > 0.3
            assert len(a.items) >= 5
            assert np.all(a.signed_distance(a.items) >= 0.3)
    assert not np.array_equal(wl.make_world('open_yard', 'dense', 1).items,
                              wl.make_world('open_yard', 'dense', 2).items)


def test_tune_and_test_seeds_do_not_overlap():
    assert not set(wl.TUNE_SEEDS) & set(wl.TEST_SEEDS)


def test_raycast_matches_geometry():
    w = empty_world(walled=True)
    w.circles = np.array([[6.0, 4.0, 0.5]])
    w.boxes = np.array([[4.0, 6.0, 1.0, 0.25]])
    d, c = w.raycast(4.0, 4.0, [0.0, math.pi / 2, math.pi, -math.pi / 2], 10.0)
    assert d[0] == pytest.approx(1.5, abs=1e-6) and c[0] == pytest.approx(1.0)
    assert d[1] == pytest.approx(1.75, abs=1e-6)
    assert d[2] == pytest.approx(4.0, abs=1e-6)
    assert d[3] == pytest.approx(4.0, abs=1e-6)
    d, _ = empty_world(walled=False).raycast(4.0, 4.0, [0.0], 4.0)
    assert d[0] == 4.0


def test_image_projection_matches_dev_code():
    cam = gp.CameraModel()
    pts = np.array([[0.7, 0.0], [1.5, 0.3], [2.5, -0.5], [0.5, 0.0]])
    uv = sim.floor_to_image(pts, cam)
    for p, q in zip(pts, uv):
        ref = cf.floor_point_to_image(p[0], p[1], cam)
        assert q[0] == pytest.approx(ref[0]) and q[1] == pytest.approx(ref[1])


def test_camera_cannot_see_the_pick_zone():
    near, far = cf.visible_floor_range(gp.CameraModel())
    assert 0.6 < near < 0.8 and 2.5 < far < 3.0
    for x in (0.35, 0.45, 0.56):
        assert not sim.visible_mask(
            sim.floor_to_image(np.array([[x, -0.1575]]), gp.CameraModel()))[0]


def test_wilson_interval():
    lo, hi = mt.wilson(5, 10)
    assert lo == pytest.approx(0.2366, abs=1e-3)
    assert hi == pytest.approx(0.7634, abs=1e-3)
    lo, hi = mt.wilson(0, 10)
    assert lo == 0.0 and hi == pytest.approx(0.2775, abs=1e-3)
    assert math.isnan(mt.wilson(0, 0)[0])


def test_stationary_robot_stays_put():
    ep = sim.Episode(empty_world(), Stay(), sim.SimParams(duration_s=20.0))
    m = ep.run()
    assert m['distance_m'] == 0.0 and m['collected'] == 0
    assert m['final_pos_error_m'] < 1e-6


def test_turning_loss_makes_odometry_drift():
    params = sim.SimParams(duration_s=20.0, turn_ratio_mean=0.8,
                           turn_ratio_std=0.0, turn_ratio_tick_std=0.0,
                           yaw_noise_std=0.0, odom_scale_std=0.0,
                           odom_noise_std=0.0, wheel_gain_std=0.0)
    ep = sim.Episode(empty_world(), Drive(0.0, 0.5), params)
    ep.run()
    true_turn = ep.turning
    odom_turn = abs(ep.odom[2])
    assert true_turn / odom_turn == pytest.approx(0.8, abs=0.02)


def test_wall_stops_robot_and_counts_a_collision():
    w = empty_world(walled=True, start=(4.0, 4.0, 0.0))
    ep = sim.Episode(w, Drive(0.3, 0.0), sim.SimParams(duration_s=30.0))
    m = ep.run()
    assert m['collisions'] >= 1
    assert wl.clearance(w, ep.pose) >= -1e-6
    assert ep.pose[0] < 8.0 - wl.HALF_LENGTH + 1e-3
    # Wheels kept spinning against the wall, so odometry kept going.
    assert m['final_pos_error_m'] > 0.5


def test_sonar_fires_one_at_a_time_and_covers_every_sensor():
    ep = sim.Episode(empty_world(walled=True), Stay(), sim.SimParams(duration_s=4.0))
    ep.run()
    assert set(ep.sonar) == set(itf.SONAR_NAMES)
    stamps = sorted(ep.sonar_stamp.values())
    gaps = np.diff(stamps)
    assert np.all(gaps >= ep.p.settle_gap_s - 1e-9)
    # Front sensors are fired more often than the others.
    assert ep.order.count('front_1') > ep.order.count('left_1')
    # Wall 4 m away on all sides: ranges are at the 4 m limit (+ noise).
    assert ep.sonar['front_1'] >= 3.0


def test_sonar_sees_a_close_wall():
    w = empty_world(walled=True, start=(0.8, 4.0, math.pi))
    ep = sim.Episode(w, Stay(), sim.SimParams(duration_s=5.0, sonar_dropout_p=0.0,
                                              sonar_spike_p=0.0))
    ep.run()
    assert 0.3 < ep.sonar['front_1'] < 0.75
    assert ep.sonar['rear_1'] > 3.0


def test_pick_inside_the_zone_succeeds_and_outside_fails():
    m = PickOnce()
    ep = sim.Episode(empty_world(items=[[4.45, 4.0]]), m,
                     sim.SimParams(duration_s=12.0))
    r = ep.run()
    assert r['collected'] == 1
    assert m.results[0][:2] == ('pick', True)
    assert m.results[0][2] == pytest.approx(8.0, abs=0.2)
    m = PickOnce()
    ep = sim.Episode(empty_world(items=[[5.5, 4.0]]), m,
                     sim.SimParams(duration_s=12.0))
    r = ep.run()
    assert r['collected'] == 0 and r['false_picks'] == 1
    assert m.results[0][:2] == ('pick', False)


class Watch(itf.Method):
    """Records the targets it is given."""

    name = 'watch'

    def __init__(self):
        self.targets = []

    def step(self, obs):
        if obs.target:
            self.targets.append(obs.target)
        return itf.Action()


def test_item_in_pick_zone_is_never_seen_but_one_farther_is():
    near = Watch()
    sim.Episode(empty_world(items=[[4.45, 4.0]]), near,
                sim.SimParams(duration_s=10.0, false_pos_per_s=0.0)).run()
    assert near.targets == []
    far = Watch()
    sim.Episode(empty_world(items=[[5.5, 4.0]]), far,
                sim.SimParams(duration_s=10.0, false_pos_per_s=0.0)).run()
    assert len(far.targets) > 5
    assert far.targets[0]['base_x'] == pytest.approx(1.5, abs=0.3)


def test_episode_is_deterministic():
    def once():
        w = wl.make_world('yard_obstacles', 'dense', 1000)
        return sim.Episode(w, DevBaseline(), sim.SimParams(duration_s=40.0),
                           seed=3).run()
    a, b = once(), once()
    assert repr(a) == repr(b)        # repr: NaN columns compare equal


def test_dev_baseline_loads_pinned_config_and_runs():
    params = load_params()
    assert params['blind_approach_enabled'] is True
    assert params['stop_distance'] == 0.25
    m = run.run_one(('dev_baseline', 'open_yard', 'sparse', 1000, 60.0))
    assert m['items'] == 6 and m['distance_m'] > 1.0
    assert 0.0 <= m['coverage'] <= 1.0


def test_job_list_covers_every_cell():
    jobs = run.jobs_for('dev_baseline', wl.TEST_SEEDS)
    assert len(jobs) == len(wl.LAYOUTS) * len(wl.LITTER) * len(wl.TEST_SEEDS)
