"""Five-frame averaging: helps with random error only, and must say so."""
import numpy as np
import pytest

from so101_pickup import temporal as tp
from so101_pickup.error_structure import Sample, analyse

R, S = [[0.09, 0], [0, 0.09]], [[0.04, 0], [0, 0.04]]


def m(t, x=200.0, y=0.0, yaw=10.0):
    return tp.Measurement(t, (x, y), R, S, yaw, 1.0)


def five(**kw):
    return [m(10 - 0.01 * i, **kw) for i in range(5)]


def test_average_of_five():
    ms = [m(10 - 0.01 * i, x=200 + d) for i, d in enumerate((-0.4, 0.4, 0.2, -0.2, 0.0))]
    a = tp.aggregate(ms)
    assert a.xy_mm == pytest.approx((200, 0)) and a.n == 5


def test_age_is_that_of_the_oldest_frame_used():
    assert tp.aggregate(five()).captured_mono == pytest.approx(9.96)


def test_only_random_error_shrinks_shared_error_stays():
    a = tp.aggregate(five(), correlation=0.0)
    assert np.array(a.cov_mm2)[0, 0] == pytest.approx(0.09 / 5 + 0.04)
    b = tp.aggregate(five(), correlation=1.0)
    assert np.array(b.cov_mm2)[0, 0] == pytest.approx(0.09 + 0.04)


def test_yaw_average_wraps_at_90_degrees():
    ms = [m(10 - 0.01 * i, yaw=v) for i, v in enumerate((89.0, 1.0, 89.5, 0.5, 0.0))]
    assert min(tp.aggregate(ms).yaw_deg, 90 - tp.aggregate(ms).yaw_deg) < 0.1


def test_unknown_yaw_in_any_frame_leaves_yaw_unknown():
    ms = five()
    ms[2] = tp.Measurement(ms[2].captured_mono, (200.0, 0.0), R, S, None, 0.0)
    assert tp.aggregate(ms).yaw_deg is None


@pytest.mark.parametrize("ms,why", [
    ([], "frames"), ([m(10 - 0.001 * i) for i in range(6)], "frames"), ([m(10), m(10)], "same exposure"),
    ([m(10), m(9.5)], "span"), ([m(10), m(9.99, x=203.0)], "moved"), ([m(10), m(9.99, yaw=40.0)], "moved"),
])
def test_bursts_that_must_not_be_averaged(ms, why):
    with pytest.raises(tp.BurstRejected, match=why):
        tp.aggregate(ms)


def test_buffer_keeps_newest_five_and_resets_on_a_new_track():
    b = tp.Burst(size=5)
    for i in range(8):
        b.add("a", m(10 + 0.01 * i))
    assert [round(x.captured_mono, 2) for x in b.items] == [10.07, 10.06, 10.05, 10.04, 10.03]
    b.add("b", m(11))
    assert len(b.items) == 1
    b.add("b", m(10.5))                 # late frame from the past is ignored
    assert len(b.items) == 1


# ------------------------------------------------------------ bias / random / correlation
def simulate(bias=(0.0, 0.0), sigma=0.5, rho=0.0, scale=0.0, spot=0.0, placements=12, frames=40, seed=0):
    rng, out = np.random.default_rng(seed), []
    for p in range(placements):
        truth = rng.uniform([145, -90], [325, 90])
        fixed = np.array(bias) + scale * (truth - [235, 0]) + rng.normal(0, spot, 2)
        e = rng.normal(0, sigma, 2)
        for i in range(frames):
            out.append(Sample(f"p{p}", i * 0.01, tuple(truth), tuple(truth + fixed + e)))
            e = rho * e + np.sqrt(1 - rho**2) * rng.normal(0, sigma, 2)
    return out


def test_pure_random_error_is_recognised():
    r = analyse(simulate())
    assert not r["bias"]["significant"] and r["random_sigma_mm"] == pytest.approx(0.5, rel=0.1)
    assert abs(r["frame_correlation"]) < 0.1 and r["five_frame_random_reduction"] == pytest.approx(1 / np.sqrt(5), abs=0.07)


def test_pure_bias_is_recognised_and_averaging_is_not_credited():
    r = analyse(simulate(bias=(3.0, -4.0), sigma=0.2))
    assert r["bias"]["mm"] == pytest.approx([3, -4], abs=0.1) and r["bias"]["significant"]
    assert r["predicted_rms_mm"]["five_frames"] == pytest.approx(r["predicted_rms_mm"]["one_frame"], rel=0.02)
    assert "systematic" in r["dominant"]


def test_correlated_noise_is_recognised_and_limits_averaging():
    r = analyse(simulate(rho=0.9, frames=150))
    assert r["frame_correlation"] == pytest.approx(0.9, abs=0.06) and r["five_frame_random_reduction"] > 0.8


def test_scale_error_shows_up_as_a_pattern_not_an_offset():
    r = analyse(simulate(scale=0.02, sigma=0.1))
    assert r["pattern"]["scale_pct"] == pytest.approx(2.0, abs=0.2)
    assert r["pattern"]["residual_rms_mm"] < 0.1


def test_position_dependent_error_is_separated_from_frame_noise():
    r = analyse(simulate(spot=1.0, sigma=0.2, placements=30))
    assert r["placement_sigma_mm"] == pytest.approx(1.0, rel=0.25) and r["random_sigma_mm"] == pytest.approx(0.2, rel=0.1)


@pytest.mark.parametrize("kw", [{"placements": 3}, {"frames": 8}])
def test_too_little_data_is_refused(kw):
    with pytest.raises(ValueError, match="need"):
        analyse(simulate(**kw))
