"""R20: pose estimator, sensor models and the tracking method (SIM ONLY, fast)."""
import math

import numpy as np
import pytest

from nav_bench import run as nrun
from nav_bench import sensors as sn
from nav_bench import tracking as tr
from nav_bench import world as wl


def drive_wheels(est, steps, v, w, turn_ratio=0.85, dt=0.1, gyro=True,
                 bias=0.0):
    """Feed the estimator a robot that turns less than its wheels say.

    Returns (true yaw, estimated yaw, wheel-odometry yaw).
    """
    true_yaw = odo_yaw = 0.0
    ox = oy = 0.0
    t = 0.0
    for _ in range(steps):
        t += dt
        true_yaw += w * turn_ratio * dt
        odo_yaw += w * dt
        ox += v * math.cos(odo_yaw) * dt
        oy += v * math.sin(odo_yaw) * dt
        extras = {'gyro_dtheta': (w * turn_ratio + bias) * dt,
                  'gyro_dt': dt} if gyro else {}
        est.update(t, (ox, oy, odo_yaw), extras)
    return true_yaw, est.s[2], odo_yaw


def test_parse_mode():
    assert tr.parse_mode('odom') == set()
    assert tr.parse_mode('gyro+gps') == {'gyro', 'gps'}
    with pytest.raises(ValueError):
        tr.parse_mode('gyro+lidar')
    with pytest.raises(ValueError):
        tr.parse_mode('tags+tags8')


def test_straight_line_without_extras_follows_odometry():
    est = tr.PoseEstimator(set())
    for k in range(1, 51):
        est.update(0.1 * k, (0.02 * k, 0.0, 0.0), {})
    assert est.s[0] == pytest.approx(1.0, abs=1e-9)
    assert est.s[1] == pytest.approx(0.0, abs=1e-9)


def test_gyro_removes_the_turning_loss():
    est = tr.PoseEstimator({'gyro'})
    true_yaw, est_yaw, odo_yaw = drive_wheels(est, 50, 0.0, 0.5)
    assert abs(odo_yaw - true_yaw) > 0.3          # wheels are 15 percent off
    assert abs(est_yaw - true_yaw) < 0.02         # gyro is not


def test_gyro_bias_is_learned_while_standing_still():
    est = tr.PoseEstimator({'gyro'})
    t = 0.0
    for _ in range(40):                            # stands still, bias 0.01
        t += 0.1
        est.update(t, (0.0, 0.0, 0.0),
                   {'gyro_dtheta': 0.001, 'gyro_dt': 0.1})
    assert est.bias == pytest.approx(0.01, abs=1e-3)
    assert abs(est.s[2]) < 0.05


def test_gps_pulls_position_and_gate_rejects_a_wild_fix():
    est = tr.PoseEstimator({'gps'}, gps_sigma=2.0,
                           p0=(1.0, 1.0, 0.1))
    est.update(0.1, (0.0, 0.0, 0.0), {'gps': (1.0, 0.0, 0.1)})
    assert 0.0 < est.s[0] <= 1.0
    before = est.s.copy()
    est.update(0.2, (0.0, 0.0, 0.0), {'gps': (80.0, 80.0, 0.2)})
    assert est.rejected == 1
    assert np.allclose(est.s, before, atol=1e-9)


def test_tag_measurement_corrects_a_position_error():
    # Estimate thinks it is 0.5 m behind the truth; the tag is at (3, 0).
    est = tr.PoseEstimator({'tags'}, tags=[(0, 3.0, 0.0)],
                           p0=(0.5, 0.5, 0.05))
    est.update(0.1, (-0.5, 0.0, 0.0), {})
    est.update(0.2, (-0.5, 0.0, 0.0),
               {'tags': [(0, 3.0, 0.0, 0.2)]})   # truly 3.0 m ahead
    assert abs(est.s[0]) < 0.25
    assert est.used['tags'] == 1


def test_delayed_tag_uses_the_estimate_from_when_it_was_taken():
    est = tr.PoseEstimator({'tags'}, tags=[(0, 3.0, 0.0)],
                           p0=(0.3, 0.3, 0.05))
    x = 0.0
    for k in range(1, 6):                         # drives 0.2 m / 0.1 s
        x += 0.02
        est.update(0.1 * k, (x, 0.0, 0.0), {})
    # Picture taken at t=0.1 when the truth was x=0.02 (3 - 0.02 = 2.98 ahead).
    est.update(0.6, (x + 0.02, 0.0, 0.0),
               {'tags': [(0, 2.98, 0.0, 0.1)]})
    assert est.used['tags'] == 1
    assert abs(est.s[0] - 0.12) < 0.1


def test_unknown_tag_id_is_ignored():
    est = tr.PoseEstimator({'tags'}, tags=[(0, 3.0, 0.0)])
    est.update(0.1, (0.0, 0.0, 0.0), {})
    est.update(0.2, (0.0, 0.0, 0.0), {'tags': [(7, 1.0, 1.0, 0.2)]})
    assert est.used['tags'] == 0


def make_suite(seed=1, tags=4):
    world = wl.make_world('open_yard', 'sparse', 1000)
    return world, sn.SensorSuite(world, sn.SensorParams(), seed, tags)


def test_gyro_measures_true_rotation_plus_bias():
    world, suite = make_suite()
    suite.gyro_bias = 0.01
    p = sn.SensorParams()
    p.gyro_noise = 0.0
    suite.p = p
    suite.p.gyro_bias_walk = 0.0
    before = np.array([1.0, 1.0, 0.0])
    for _ in range(20):                           # 1 s at 0.4 rad/s
        after = before + np.array([0.0, 0.0, 0.4 * 0.05])
        suite.drive_tick(0.05, before, after)
        before = after
    out = suite.sample(1.0, before)
    assert out['gyro_dtheta'] == pytest.approx(0.4 + 0.01, abs=1e-6)
    assert out['gyro_dt'] == pytest.approx(1.0)


def test_tags_are_the_corners_and_surveyed_with_small_error():
    world, suite = make_suite(tags=4)
    assert len(suite.tags_true) == 4
    assert len(sn.tag_world_positions(world, 8, 0.5)) == 8
    for (i, sx, sy), (tx, ty) in zip(suite.tags_survey, suite.tags_true):
        assert math.hypot(sx - tx, sy - ty) < 0.2


def test_tag_seen_only_inside_the_footprint_and_range():
    world, suite = make_suite(tags=4)
    suite.p.tag_detect_p = 1.0
    calls = {}

    def to_base(pts):
        calls['n'] = len(pts)
        # Tag 0 straight ahead at 1.5 m, the others far away.
        base = np.array([[50.0, 50.0]] * len(pts))
        base[0] = [1.5, 0.0]
        return base

    suite.detect_tick(1.0, (0, 0, 0), to_base,
                      lambda b: np.array([True] * len(b)))
    out = suite.sample(1.3, (4.0, 4.0, 0.0))
    ids = [m[0] for m in out['tags']]
    assert ids == [0]                              # others beyond 3 m
    suite.detect_tick(2.0, (0, 0, 0), to_base,
                      lambda b: np.array([False] * len(b)))
    assert suite.sample(2.5, (4.0, 4.0, 0.0))['tags'] == []


def test_gps_fix_comes_at_one_hertz():
    world, suite = make_suite()
    fixes = [suite.sample(0.1 * k, (4.0, 4.0, 0.0))['gps']
             for k in range(1, 31)]
    n = sum(f is not None for f in fixes)
    assert 2 <= n <= 4


def test_tracking_odom_row_is_the_same_as_dev_baseline():
    a = nrun.run_one(('dev_baseline', 'open_yard', 'sparse', 1000, 60.0))
    b = nrun.run_one(('trk:odom', 'open_yard', 'sparse', 1000, 60.0))
    for key in ('collected', 'coverage', 'distance_m', 'collisions',
                'final_pos_error_m', 'turning_rad'):
        assert a[key] == b[key]


def test_tracking_rows_log_a_pose_error():
    row = nrun.run_one(('trk:gyro+gps', 'open_yard', 'sparse', 1000, 60.0))
    assert math.isfinite(row['pose_err_mean_m'])
    assert row['pose_err_mean_m'] >= 0.0
    assert math.isfinite(row['return_err_30s_m'])
