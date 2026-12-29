"""R22: the stacked method (SIM ONLY, fast)."""
import pytest

from nav_bench import method_stack as ms
from nav_bench import run as nrun
from nav_bench import world as wl


def test_parse_defaults_and_options():
    assert ms.parse('stack:') == ms.DEFAULTS
    got = ms.parse('stack:search=belief,order=none')
    assert got['search'] == 'belief' and got['order'] == 'none'
    assert got['pose'] == 'gyro'


def test_parse_rejects_unknown():
    with pytest.raises(ValueError):
        ms.parse('stack:search=spiral')
    with pytest.raises(ValueError):
        ms.parse('stack:colour=red')


def test_goal_search_delegates_and_goes_to_goal():
    class Base:
        p = {'search_speed': 0.2}

        def step(self, pose, now):
            return (0.1, 0.0)

        def note_find(self):
            return 'found'

    gs = ms.GoalSearch(Base())
    assert gs.step((0, 0, 0), 0.0) == (0.1, 0.0)
    assert gs.note_find() == 'found'
    gs.goal = (3.0, 0.0)
    lin, ang = gs.step((0, 0, 0), 0.0)
    assert lin > 0.0 and abs(ang) < 0.3


def run(method, duration=60.0):
    return nrun.run_one((method, 'yard_obstacles', 'sparse',
                         wl.TUNE_SEEDS[0], duration))


def test_all_layers_off_equals_dev_baseline():
    off = 'stack:pose=odom,search=lawn,order=none,avoid=dev,appr=dev'
    a, b = run('dev_baseline'), run(off)
    for col in ('collected', 'distance_m', 'collisions', 'coverage',
                'turning_rad', 'picks_started'):
        assert a[col] == b[col]


def test_full_stack_runs_and_moves():
    row = run('stack:', 40.0)
    assert row['distance_m'] > 0.5
    assert row['collisions'] >= 0


@pytest.mark.parametrize('name', ['stack:search=belief', 'stack:order=none',
                                  'stack:avoid=dev', 'stack:appr=dev'])
def test_variants_run(name):
    assert run(name, 20.0)['distance_m'] >= 0.0
