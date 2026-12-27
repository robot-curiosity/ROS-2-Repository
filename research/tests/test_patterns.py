"""Fast checks of the R14 coverage patterns (no full episodes)."""
import math

import numpy as np
import pytest

from nav_bench import patterns as pt
from nav_bench.method_patterns import PatternMethod

AREA = dict(length=8.0, width=8.0, margin=0.3)


def inside(points, hl=3.7, hw=3.7, tol=1e-6):
    return all(abs(x) <= hl + tol and abs(y) <= hw + tol for x, y in points)


@pytest.mark.parametrize('name', pt.STATIC)
def test_static_patterns_stay_inside_the_area(name):
    wp = pt.static_waypoints(name, (0.5, -0.5), 8.0, 8.0, 1.56, 0.3)
    assert len(wp) >= 4
    assert inside(wp)


def test_spiral_in_ends_at_the_centre_and_shrinks():
    hl = hw = 3.7
    wp = pt.spiral_in((0.0, 0.0), hl, hw, 1.5)
    assert wp[-1] == (0.0, 0.0)
    assert max(abs(p[0]) for p in wp[:4]) == pytest.approx(hl)
    assert max(abs(p[0]) for p in wp[4:8]) == pytest.approx(hl - 1.5)


def test_expanding_square_starts_at_start_and_grows():
    wp = pt.expanding_square((0.2, 0.1), 3.7, 3.7, 1.0)
    assert wp[0] == (0.2, 0.1)
    reach = [max(abs(x - 0.2), abs(y - 0.1)) for x, y in wp]
    assert reach[-1] >= reach[2]
    assert inside(wp)


def test_perimeter_rows_visit_edge_first():
    wp = pt.static_waypoints('perimeter_rows', (0, 0), 8.0, 8.0, 1.56, 0.3)
    assert all(max(abs(x), abs(y)) == pytest.approx(3.7) for x, y in wp[:5])
    assert any(max(abs(x), abs(y)) < 3.6 for x, y in wp[5:])


def test_random_bounce_ends_on_the_edge():
    rng = np.random.default_rng(1)
    for _ in range(50):
        x, y = pt.random_bounce_target((0.3, -0.2, 0.0), 3.7, 3.7, rng)
        assert inside([(x, y)])
        assert max(abs(x), abs(y)) == pytest.approx(3.7, abs=1e-6)


def test_seen_grid_marks_a_wedge_ahead_only():
    g = pt.SeenGrid(3.7, 3.7)
    g.mark((0.0, 0.0, 0.0))
    ahead = np.hypot(g.cx - 1.0, g.cy - 0.0).argmin()
    i, j = np.unravel_index(ahead, g.cx.shape)
    assert g.seen[i, j]
    behind = np.hypot(g.cx + 1.0, g.cy).argmin()
    i, j = np.unravel_index(behind, g.cx.shape)
    assert not g.seen[i, j]
    assert 0.0 < g.fraction() < 0.2


def test_nearest_unseen_is_none_when_all_seen():
    g = pt.SeenGrid(1.0, 1.0)
    g.seen[:] = True
    assert g.nearest_unseen((0, 0, 0)) is None
    g.seen[0, 0] = False
    assert g.nearest_unseen((0, 0, 0)) == (g.cx[0, 0], g.cy[0, 0])


def test_cell_rows_skip_occupied_cells():
    c = pt.CellRows(8.0, 8.0, 1.56, 0.3)
    c.start((-3.7, -3.7, 0.0))
    first = c.next()
    c.note_hit((first[0], first[1], 0.0), 0.8)
    c.start((-3.7, -3.7, 0.0))
    seen = [c.next() for _ in range(6)]
    assert c.key(first[0] + 0.8, first[1]) not in {c.key(*p) for p in seen}
    c.note_hit((0, 0, 0), 3.0)            # beyond max_hit: ignored
    assert len(c.occupied) == 1


@pytest.mark.parametrize('name', pt.ALL)
def test_pattern_search_commands_move_toward_a_waypoint(name):
    s = pt.PatternSearch(name, {'search_area_length': 8.0,
                                'search_area_width': 8.0},
                         rng=np.random.default_rng(0))
    pose = (0.0, 0.0, 0.0)
    lin, ang = 0.0, 0.0
    for k in range(40):
        s.observe(pose, None)
        lin, ang = s.step(pose, 0.1 * k)
        if lin > 0.0:
            break
    assert s.target is not None
    assert math.isfinite(lin) and math.isfinite(ang)


def test_lawnmower_pattern_matches_dev_waypoints():
    from dev_snapshot import search_pattern as sp
    params = {'search_area_length': 8.0, 'search_area_width': 8.0}
    mine = pt.PatternSearch('lawnmower', params)
    dev = sp.LawnmowerSearch(params)
    mine._ensure((0.0, 0.0, 0.0))
    dev._ensure((0.0, 0.0, 0.0))
    assert mine.waypoints == dev.waypoints


def test_frontier_moves_on_after_reaching_a_waypoint():
    s = pt.PatternSearch('frontier', {'search_area_length': 6.0,
                                      'search_area_width': 6.0})
    s._ensure((0.0, 0.0, 0.0))
    first = s.target
    s._pose = (first[0], first[1], 0.0)
    s.observe(s._pose, None)
    s._next()
    assert s.target != first


def test_pattern_method_swaps_the_search_object():
    from nav_bench import interface as itf
    m = PatternMethod('spiral_in', spacing=1.2)
    info = itf.EpisodeInfo(search_area=(-4, 4, -4, 4), duration_s=60.0,
                           rate_hz=10.0, pick_zone=(0.35, 0.56))
    m.reset(info, np.random.default_rng(3))
    assert isinstance(m.bm._search, pt.PatternSearch)
    assert m.bm._search.spacing() == 1.2
    obs = itf.Observation(t=0.0, odom=(0.0, 0.0, 0.0),
                          sonar={n: 4.0 for n in itf.SONAR_NAMES},
                          sonar_stamp={n: 0.0 for n in itf.SONAR_NAMES})
    act = m.step(obs)
    assert math.isfinite(act.linear) and math.isfinite(act.angular)
