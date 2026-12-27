"""R5: optimizers on a synthetic function, parameter mapping, scoring."""
import numpy as np
import pytest

from grasp_bench import objects as ob
from grasp_bench import optimize as op
from grasp_bench import r5
from grasp_bench import scene

needs_model = pytest.mark.skipif(
    not scene.available(), reason='run research/fetch_models.sh first')

TARGET = np.array([0.7, 0.2, 0.4, 0.9])


def bowl(x):
    return -float(((np.asarray(x) - TARGET) ** 2).sum())


@pytest.mark.parametrize('name', sorted(op.METHODS))
def test_every_optimizer_uses_exactly_the_budget_and_stays_in_the_box(name):
    x0 = np.full(4, 0.5)
    hist = op.METHODS[name](bowl, 4, 25, 3, x0=x0)
    assert len(hist) == 25
    assert np.allclose(hist[0][0], x0)           # first evaluation is x0
    for x, v in hist:
        assert x.min() >= 0.0 and x.max() <= 1.0
        assert v == pytest.approx(bowl(x))


@pytest.mark.parametrize('name', sorted(op.METHODS))
def test_optimizers_are_deterministic_for_a_seed(name):
    a = op.METHODS[name](bowl, 4, 20, 5, x0=np.full(4, 0.5))
    b = op.METHODS[name](bowl, 4, 20, 5, x0=np.full(4, 0.5))
    assert [v for _, v in a] == [v for _, v in b]


def test_cma_and_bayes_beat_random_on_a_smooth_function():
    def mean_best(name):
        return np.mean([op.best_of(op.METHODS[name](
            bowl, 4, 30, s, x0=np.full(4, 0.5)))[1] for s in range(6)])
    assert mean_best('cma') > mean_best('random')
    assert mean_best('bayes') > mean_best('random')


def test_best_of_returns_first_of_equal_values():
    hist = [(np.zeros(1), 1.0), (np.ones(1), 3.0), (np.full(1, .5), 3.0)]
    assert op.best_of(hist)[0][0] == 1.0


def test_parameter_mapping_round_trips_and_covers_the_ranges():
    for family in ('yaw_aligned', 'top_down'):
        p = r5.r4_params(family)
        back = r5.to_params(r5.to_unit(p))
        for k, v in p.items():
            assert back[k] == pytest.approx(v, abs=1e-3)
    lo = r5.to_params(np.zeros(len(r5.SPACE)))
    hi = r5.to_params(np.ones(len(r5.SPACE)))
    for k, (a, b) in r5.SPACE.items():
        assert lo[k] == pytest.approx(a) and hi[k] == pytest.approx(b)


def test_episode_score_gives_a_bonus_only_for_lifted_but_not_held():
    assert r5.episode_score(1, 1) == 1.0
    assert r5.episode_score(0, 1) == r5.LIFT_BONUS
    assert r5.episode_score(0, 0) == 0.0


def test_tuning_sets_are_tune_seeds_only_and_sized_as_documented():
    per = r5.tune_jobs('yaw_aligned', 'per_object', 'can_lying', {})
    shared = r5.tune_jobs('top_down', 'shared', 'all', {})
    assert len(per) == 12 and len(shared) == 42
    for job in per + shared:
        assert job[4] in ob.TUNE_SEEDS
        assert job[4] not in ob.TEST_SEEDS


def test_wilson_interval():
    lo, hi = r5.wilson(361, 1680)
    assert 0.19 < lo < 0.215 < hi < 0.24
    assert r5.wilson(0, 0) == (0.0, 0.0)


@needs_model
def test_one_episode_runs_and_is_repeatable():
    params = dict(r5.r4_params('yaw_aligned'))
    job = ('yaw_aligned', params, 'can_lying', 0, ob.TUNE_SEEDS[0], 0.8)
    a, b = r5._episode(job), r5._episode(job)
    assert a == b
    assert a[2] in (0, 1)
