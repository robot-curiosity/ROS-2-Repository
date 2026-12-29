"""R23 sensitivity helpers: designs on analytic functions, factor mapping."""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from sensitivity import designs as ds  # noqa: E402
from sensitivity import factors as fc  # noqa: E402


def test_morris_design_shape_and_steps():
    pts, order = ds.morris_design(5, 6, seed=1)
    assert pts.shape == (36, 5)
    assert pts.min() >= -1e-9 and pts.max() <= 1 + 1e-9
    t = pts.reshape(6, 6, 5)
    for tr in range(6):
        for j, i in enumerate(order[tr]):
            diff = t[tr, j + 1] - t[tr, j]
            assert abs(abs(diff[i]) - 2.0 / 3.0) < 1e-9
            assert np.count_nonzero(np.abs(diff) > 1e-9) == 1


def test_morris_linear_function_recovers_slopes():
    k, r = 4, 8
    pts, order = ds.morris_design(k, r, seed=3)
    slope = np.array([3.0, -1.0, 0.0, 0.5])
    y = pts @ slope
    ee = ds.signed_effects(pts, y, k, r, order)
    mu, mu_star, sigma = ds.morris_summary(ee)
    assert np.allclose(mu, slope)
    assert np.allclose(mu_star, np.abs(slope))
    assert np.allclose(sigma, 0.0, atol=1e-9)


def test_morris_flags_interaction_with_sigma():
    k, r = 2, 20
    pts, order = ds.morris_design(k, r, seed=5)
    y = pts[:, 0] * pts[:, 1]
    ee = ds.signed_effects(pts, y, k, r, order)
    _mu, _ms, sigma = ds.morris_summary(ee)
    assert sigma.min() > 0.05


def test_sobol_on_additive_function():
    # y = a x0 + b x1, x uniform: S1 = ST = a^2/(a^2+b^2), 0 for x2.
    k, n = 3, 2048
    pts = ds.saltelli_design(k, n, seed=7)
    assert pts.shape == (n * (k + 2), k)
    y = 2.0 * pts[:, 0] + 1.0 * pts[:, 1]
    out = ds.sobol_indices(y, k, n, n_boot=50)
    assert abs(out['s1'][0] - 0.8) < 0.05
    assert abs(out['st'][1] - 0.2) < 0.05
    assert abs(out['st'][2]) < 0.02


def test_sobol_ishigami_total_order():
    # Ishigami: S1 = (0.314, 0.442, 0), ST = (0.557, 0.442, 0.244).
    k, n = 3, 4096
    pts = ds.saltelli_design(k, n, seed=11)
    x = (pts * 2 - 1) * math.pi
    y = np.sin(x[:, 0]) + 7 * np.sin(x[:, 1]) ** 2 \
        + 0.1 * x[:, 2] ** 4 * np.sin(x[:, 0])
    out = ds.sobol_indices(y, k, n, n_boot=20)
    assert np.allclose(out['s1'], [0.314, 0.442, 0.0], atol=0.07)
    assert np.allclose(out['st'], [0.557, 0.442, 0.244], atol=0.07)


def test_nominal_point_maps_to_current_settings():
    s = fc.setting_for(fc.to_values(fc.nominal_unit()))
    assert s.disabled_sonars == ()
    assert abs(s.sim['pick_zone'][0] - 0.35) < 1e-9
    assert abs(s.sim['pick_zone'][1] - 0.56) < 1e-9
    assert abs(s.sim['turn_ratio_mean'] - 0.85) < 1e-9
    assert abs(s.sim['long_slip_mean'] - 0.02) < 1e-9
    assert abs(s.sim['detect_p_far'] - 0.35) < 1e-9
    assert abs(s.behavior['approach_speed'] - 0.2) < 1e-9
    assert abs(math.degrees(s.camera['pitch_rad']) - 35.0) < 1e-9


def test_sonar_count_drops_in_fixed_order():
    v = fc.to_values(fc.nominal_unit())
    v['sonars'] = 2.0
    assert len(fc.setting_for(v).disabled_sonars) == 6
    v['sonars'] = 6.0
    assert fc.setting_for(v).disabled_sonars == ('rear_2', 'left_2')
    assert 'front_1' not in fc.DROP_ORDER and 'front_2' not in fc.DROP_ORDER
