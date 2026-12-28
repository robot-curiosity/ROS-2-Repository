"""Fast checks of the R16 pickup-order logic (no full episodes)."""
import itertools
import math

import pytest

from nav_bench import order as od
from nav_bench.method_order import parse
from nav_bench.run import make_method
from nav_bench import sim, world as wl


def test_memory_merges_close_sightings_and_confirms_after_enough():
    m = od.ItemMemory(merge=0.3, min_sightings=3)
    m.see(1.0, 1.0, 0.0)
    m.see(1.1, 1.0, 0.2)
    assert len(m.items) == 1 and not m.confirmed()
    m.see(1.0, 1.1, 0.4)
    m.see(3.0, 0.0, 0.5)
    assert len(m.items) == 2 and len(m.confirmed()) == 1


def test_newest_sighting_pulls_the_item_toward_it():
    m = od.ItemMemory(alpha=0.5)
    for _ in range(5):
        m.see(1.0, 0.0, 0.0)
    it = m.see(1.2, 0.0, 1.0)
    assert 1.05 < it.x < 1.15


def test_misses_drop_an_item_and_a_sighting_resets_them():
    m = od.ItemMemory(miss_limit=3)
    it = m.see(1.0, 1.0, 0.0)
    assert not m.miss(it) and not m.miss(it)
    m.see(1.0, 1.0, 1.0)
    assert it.misses == 0
    assert not m.miss(it) and not m.miss(it)
    assert m.miss(it) and it not in m.items


def test_remove_nearest_takes_only_the_closest_within_radius():
    m = od.ItemMemory()
    a, b = m.see(0.0, 0.0, 0.0), m.see(0.5, 0.0, 0.0)
    assert m.remove_nearest(0.4, 0.0, 0.6) is b
    assert a in m.items and b not in m.items
    assert m.remove_nearest(5.0, 5.0, 0.6) is None


def test_two_opt_is_never_longer_than_nearest_and_matches_brute_force():
    pts = [(2.0, 0.1), (0.5, 1.5), (-1.0, 1.0), (1.5, -1.5), (-1.5, -0.5),
           (0.2, -2.0)]
    start = (0.0, 0.0)
    nn = od.nearest_order(start, pts)
    opt = od.two_opt(start, pts)
    assert sorted(opt) == list(range(len(pts)))
    assert od.path_length(start, pts, opt) <= od.path_length(start, pts, nn)
    best = min(od.path_length(start, pts, p)
               for p in itertools.permutations(range(len(pts))))
    # 2-opt is a local search: within 10 percent of the best here.
    assert od.path_length(start, pts, opt) <= 1.10 * best


def test_two_opt_untangles_a_crossing():
    pts = [(1.0, 1.0), (2.0, 0.0), (1.0, -1.0), (3.0, 0.0)]
    order = od.two_opt((0.0, 0.0), pts, order=[1, 0, 3, 2])
    assert od.path_length((0.0, 0.0), pts, order) < od.path_length(
        (0.0, 0.0), pts, [1, 0, 3, 2])


def test_orienteer_keeps_everything_when_time_is_plenty():
    pts = [(1.0, 0.0), (2.0, 0.0), (3.0, 0.0)]
    assert sorted(od.orienteer((0.0, 0.0), pts, 1000.0)) == [0, 1, 2]


def test_orienteer_drops_the_far_item_when_time_is_short():
    pts = [(1.0, 0.0), (1.5, 0.0), (6.0, 0.0)]
    need_two = od.tour_time((0.0, 0.0), pts, [0, 1])
    order = od.orienteer((0.0, 0.0), pts, need_two + 1.0)
    assert sorted(order) == [0, 1]
    assert od.orienteer((0.0, 0.0), pts, 5.0) == []


def test_choose_policies():
    m = od.ItemMemory(min_sightings=1)
    near = m.see(1.0, 0.0, 0.0)
    m.see(-4.0, 0.0, 0.0)
    pose = (0.0, 0.0, 0.0)
    assert od.choose('nearest', pose, m.items, 600.0) is near
    assert od.choose('tour', pose, m.items, 600.0) is near
    assert od.choose('orient', pose, m.items, 5.0) is None
    assert od.choose('nearest', pose, [], 600.0) is None
    with pytest.raises(ValueError):
        od.choose('best', pose, m.items, 600.0)


def test_goto_turns_first_then_drives():
    lin, ang = od.goto_command((0.0, 0.0, 0.0), (0.0, 4.0), 0.2)
    assert lin == 0.0 and ang > 0.0              # item on the left: turn left
    lin, ang = od.goto_command((0.0, 0.0, 0.0), (4.0, 0.0), 0.2)
    assert lin == pytest.approx(0.2) and ang == pytest.approx(0.0)


def test_goto_backs_away_from_an_item_in_the_blind_zone():
    # The item is 0.5 m ahead (inside the camera's blind zone): head for a
    # viewing point behind the robot, which means turning around first.
    lin, ang = od.goto_command((0.0, 0.0, 0.0), (0.5, 0.0), 0.2)
    assert lin == 0.0 and abs(ang) > 0.5
    # Standing on the viewing point it turns to face the item.
    lin, ang = od.goto_command((-0.8, 0.0, math.pi), (0.5, 0.0), 0.2)
    assert lin == 0.0 and abs(ang) >= 0.3


def test_search_follows_the_goal_and_counts_waypoints():
    s = od.OrderSearch({'search_area_length': 8.0, 'search_area_width': 8.0})
    s.step((0.0, 0.0, 0.0), 0.0)
    s.goal = (0.0, 3.0)
    lin, ang = s.step((0.0, 0.0, 0.0), 0.1)
    assert lin == 0.0 and ang > 0.0
    s.goal = None
    n = s.arrivals
    s._next()
    assert s.arrivals == n + 1


def test_parse():
    assert parse('order:tour,ms=2') == (
        'tour', {'min_sightings': 2, 'merge': 0.3, 'miss_limit': 4})
    assert parse('order:row')[0] == 'row'
    with pytest.raises(ValueError):
        parse('order:best')
    with pytest.raises(ValueError):
        parse('order:tour,zz=1')


@pytest.mark.parametrize('policy', od.POLICIES)
def test_short_episode_runs_for_every_policy(policy):
    world = wl.make_world('yard_obstacles', 'dense', 1000)
    method = make_method('order:%s' % policy)
    out = sim.Episode(world, method, sim.SimParams(duration_s=90.0),
                      seed=1000).run()
    assert out['items'] == 20
    assert math.isfinite(out['distance_m']) and out['distance_m'] > 0.0
    assert out['collected'] >= 0


def test_row_policy_lets_detections_in_when_the_search_is_stuck():
    world = wl.make_world('yard_obstacles', 'dense', 1000)
    method = make_method('order:row')
    out = sim.Episode(world, method, sim.SimParams(duration_s=200.0),
                      seed=1000).run()
    assert method.stuck_releases >= 1
    assert out['distance_m'] > 8.0           # the wedge gave 4 m in 300 s
