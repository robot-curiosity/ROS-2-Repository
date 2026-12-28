"""Fast checks of the R18 grid and global planners (no full episodes)."""
import math

import numpy as np
import pytest

from nav_bench import gridplan as gp
from nav_bench import run, sim
from nav_bench import world as wl
from nav_bench.method_global import GlobalMethod, parse

AREA = (-3.0, 3.0, -3.0, 3.0)


def wall_grid():
    """A grid with a wall at x = 0 from y -2 to y 2 (opening at |y| > 2)."""
    g = gp.Grid(AREA)

    def occupied(pts):
        return (np.abs(pts[:, 0]) < 0.06) & (np.abs(pts[:, 1]) < 2.0)
    g.fill_from(occupied)
    return g


def path_is_free(g, blocked, path):
    """Every point of the dense path is on a free cell."""
    for x, y in gp.densify(path, 0.05):
        i, j = g.to_cell(x, y)
        if blocked[i, j]:
            return False
    return True


def test_echo_marks_the_hit_and_frees_the_ray():
    g = gp.Grid(AREA)
    g.add_echo(0.0, 0.0, 0.0, 1.0, True)
    assert g.ev[g.to_cell(1.0, 0.0)] > gp.OCC_AT
    assert g.ev[g.to_cell(0.5, 0.0)] < 0.0
    assert g.ev[g.to_cell(1.5, 0.0)] == 0.0       # beyond the echo: unknown


def test_a_miss_clears_little_and_never_marks():
    g = gp.Grid(AREA)
    g.add_echo(0.0, 0.0, 0.0, 4.0, False)
    assert g.ev.max() <= 0.0
    assert g.ev[g.to_cell(2.0, 0.0)] == 0.0        # farther than MISS_RANGE
    assert g.ev[g.to_cell(0.5, 0.0)] < 0.0


def test_one_free_ray_does_not_erase_a_wall_seen_once():
    g = gp.Grid(AREA)
    g.add_echo(0.0, 0.0, 0.0, 1.0, True)
    for _ in range(3):
        g.add_echo(0.0, 0.0, 0.0, 4.0, False)
    assert g.ev[g.to_cell(1.0, 0.0)] > gp.OCC_AT - 1e-9


def test_inflation_grows_obstacles_by_the_radius():
    g = wall_grid()
    blocked = g.inflated(0.33)
    assert blocked[g.to_cell(0.30, 0.0)]
    assert not blocked[g.to_cell(0.50, 0.0)]


@pytest.mark.parametrize('kind', ['astar', 'thetastar', 'rrtstar'])
def test_every_planner_goes_around_the_wall(kind):
    g = wall_grid()
    blocked = g.inflated(0.30)
    path = gp.plan(kind, g, blocked, (-1.5, 0.0), (1.5, 0.0),
                   rng=np.random.default_rng(1))
    assert path is not None
    assert path_is_free(g, blocked, path)
    assert max(abs(p[1]) for p in path) > 2.0      # it went round the end
    assert gp.path_length(path) < 12.0


def test_theta_star_is_not_longer_than_a_star():
    g = wall_grid()
    blocked = g.inflated(0.30)
    a = gp.plan('astar', g, blocked, (-1.5, 0.0), (1.5, 0.0))
    t = gp.plan('thetastar', g, blocked, (-1.5, 0.0), (1.5, 0.0))
    assert gp.path_length(t) <= gp.path_length(a) + 1e-6
    assert len(t) < len(a)


def test_free_space_path_is_the_straight_line():
    g = gp.Grid(AREA)
    blocked = g.inflated(0.30)
    path = gp.plan('thetastar', g, blocked, (-2.0, -2.0), (2.0, 1.0))
    assert gp.path_length(path) == pytest.approx(5.0, abs=0.15)


def test_enclosed_goal_has_no_path():
    g = gp.Grid(AREA)

    def ring(pts):
        r = np.hypot(pts[:, 0] - 2.0, pts[:, 1])
        return (r > 0.7) & (r < 0.9)
    g.fill_from(ring)
    blocked = g.inflated(0.0)
    assert gp.plan('astar', g, blocked, (-2.0, 0.0), (2.0, 0.0)) is None
    assert gp.plan('rrtstar', g, blocked, (-2.0, 0.0), (2.0, 0.0),
                   rng=np.random.default_rng(0)) is None


def test_no_path_cuts_a_corner_of_blocked_cells():
    blocked = np.zeros((6, 6), dtype=bool)
    blocked[2, 3] = blocked[3, 2] = True           # diagonal gap
    cells = gp._search(blocked, (2, 2), (3, 3), False)
    assert cells is None or len(cells) > 2


def test_line_free_sees_a_blocked_cell():
    blocked = np.zeros((10, 10), dtype=bool)
    blocked[5, 5] = True
    assert not gp.line_free(blocked, (0, 0), (9, 9))
    assert gp.line_free(blocked, (0, 0), (9, 0))


def test_goal_inside_an_obstacle_moves_to_free_space():
    g = wall_grid()
    blocked = g.inflated(0.30)
    path = gp.plan('astar', g, blocked, (-1.5, 0.0), (0.0, 0.0))
    assert path is not None
    assert not blocked[g.to_cell(*path[-1])]


def test_rrt_star_is_repeatable_for_a_seed():
    g = wall_grid()
    blocked = g.inflated(0.30)
    a = gp.plan('rrtstar', g, blocked, (-1.5, 0.0), (1.5, 0.0),
                rng=np.random.default_rng(7))
    b = gp.plan('rrtstar', g, blocked, (-1.5, 0.0), (1.5, 0.0),
                rng=np.random.default_rng(7))
    assert a == b


def test_parse_and_registry():
    assert parse('glob:thetastar,map=prior,inflate=0.4') == (
        'thetastar', {'map': 'prior', 'inflate': 0.4})
    assert parse('glob') == ('astar', {})
    with pytest.raises(ValueError):
        parse('glob:dstar')
    m = run.make_method('glob:rrtstar,inflate=0.3')
    assert isinstance(m, GlobalMethod) and m.kind == 'rrtstar'


def test_drawn_map_matches_the_world():
    w = wl.make_world('yard_obstacles', 'sparse', 1000)
    ep = sim.Episode(w, run.make_method('dev_baseline'),
                     sim.SimParams(duration_s=1.0), seed=1000)
    cx, cy, r = w.circles[0]
    sx, sy, sth = w.start
    ox, oy = wl.to_odom(w, cx, cy)
    inside = np.array([[ox, oy]])
    assert ep._drawn_map(inside)[0]
    assert not ep._drawn_map(np.array([[0.0, 0.0]]))[0]    # the start pose


@pytest.mark.parametrize('name', ['glob:astar', 'glob:astar,map=prior'])
def test_a_short_episode_runs_and_stays_safe(name):
    w = wl.make_world('walls_corners', 'sparse', 1000)
    ep = sim.Episode(w, run.make_method(name), sim.SimParams(duration_s=40.0),
                     seed=1000)
    row = ep.run()
    assert math.isfinite(row['distance_m'])
    assert row['collisions'] <= 2


# -- run 2: D* Lite, hybrid A*, a drawn map with a start-pose error ----------

def cell_cost(path):
    """Cost of an 8-connected cell path in cells (1 straight, sqrt 2 diag)."""
    return sum(math.hypot(b[0] - a[0], b[1] - a[1])
               for a, b in zip(path, path[1:]))


def random_blocked(seed, n=40, density=0.2):
    """A random blocked array with the corners kept free."""
    r = np.random.default_rng(seed)
    b = r.random((n, n)) < density
    b[:2, :2] = False
    b[-2:, -2:] = False
    return b


def test_dstarlite_matches_astar_cost_on_random_grids():
    for seed in range(12):
        b = random_blocked(seed)
        s, g = (0, 0), (39, 39)
        ref = gp._search(b, s, g, False)
        got = gp.DStarLite().plan(b, s, g)
        assert (ref is None) == (got is None)
        if ref:
            assert cell_cost(got) == pytest.approx(cell_cost(ref))


def test_dstarlite_repairs_after_cells_change_and_the_robot_moves():
    b = random_blocked(3, density=0.12)
    d = gp.DStarLite()
    g = (39, 39)
    first = d.plan(b, (0, 0), g)
    assert first is not None
    first_expanded = d.repair_expanded
    # block a cell on the path and move the robot three steps along it
    b2 = b.copy()
    b2[first[10]] = True
    start = first[3]
    ref = gp._search(b2, start, g, False)
    got = d.plan(b2, start, g)
    assert (ref is None) == (got is None)
    if ref:
        assert cell_cost(got) == pytest.approx(cell_cost(ref))
        assert not b2[tuple(zip(*got))].any()
    assert d.repair_expanded < first_expanded      # a repair, not a new search
    assert d.reinits == 1


def test_dstarlite_new_goal_starts_over_and_unreachable_is_none():
    b = np.zeros((20, 20), dtype=bool)
    d = gp.DStarLite()
    assert d.plan(b, (0, 0), (19, 19)) is not None
    assert d.plan(b, (0, 0), (10, 3)) is not None
    assert d.reinits == 2
    b[:, 10] = True                      # a full wall
    assert d.plan(b, (0, 0), (19, 19)) is None


def test_plan_dstarlite_and_hybrid_go_around_the_wall():
    g = wall_grid()
    blocked = g.inflated(0.3)
    for kind in ('dstarlite', 'hybrid'):
        path = gp.plan(kind, g, blocked, (-1.5, 0.0), (1.5, 0.0), yaw=0.0,
                       state=gp.DStarLite())
        assert path is not None, kind
        assert path_is_free(g, gp.free_start(blocked, g, -1.5, 0.0), path)
        assert max(abs(y) for _, y in path) > 2.0      # went around the end
        assert math.hypot(path[-1][0] - 1.5, path[-1][1]) < 0.4


def test_hybrid_respects_the_turning_radius():
    g = gp.Grid(AREA)
    blocked = g.inflated(0.3)
    # goal directly behind: forward-only arcs must loop around, not turn
    # on the spot, so the path is longer than the straight line
    path = gp.plan('hybrid', g, blocked, (0.0, 0.0), (-1.2, 0.0), yaw=0.0,
                   rmin=0.5)
    assert path is not None
    assert gp.path_length(path) > 1.2 * 1.5


def test_hybrid_straight_ahead_is_nearly_straight():
    g = gp.Grid(AREA)
    path = gp.plan('hybrid', g, g.inflated(0.3), (-2.0, 0.0), (2.0, 0.0),
                   yaw=0.0)
    assert path is not None
    assert gp.path_length(path) < 4.0 * 1.05


def test_hybrid_none_when_the_goal_is_walled_in():
    g = gp.Grid(AREA)
    g.fill_from(lambda p: (np.abs(np.hypot(p[:, 0], p[:, 1]) - 1.5) < 0.1))
    assert gp.plan('hybrid', g, g.inflated(0.3), (0.0, 0.0), (2.5, 0.0),
                   yaw=0.0) is None


def test_parse_accepts_the_new_planners_and_the_pose_error():
    assert parse('glob:dstarlite,inflate=0.3') == ('dstarlite',
                                                   {'inflate': 0.3})
    planner, opts = parse('glob:hybrid,rmin=0.6')
    assert planner == 'hybrid' and opts['rmin'] == 0.6
    planner, opts = parse('glob:astar,map=prior,perr=0.2,pyaw=10')
    assert opts == {'map': 'prior', 'perr': 0.2, 'pyaw': 10.0}


def test_pose_error_moves_the_drawn_wall_by_about_the_error():
    def wall(pts):                       # a thin wall at x = 1.0
        return np.abs(pts[:, 0] - 1.0) < 0.03
    rng = np.random.default_rng(0)
    exact = GlobalMethod('astar', map='prior')
    placed = GlobalMethod('astar', map='prior', perr=0.2)
    assert exact._placed_map(wall, rng) is wall
    moved = placed._placed_map(wall, np.random.default_rng(0))
    assert moved is not wall
    pts = np.array([[1.0, 0.0], [1.0 - 0.25, 0.0], [1.0 + 0.25, 0.0]])
    # the wall now lies within 0.2 m of x = 1 and is no longer at x = 1
    # exactly, unless the shift happened to be along y
    dx, dy, dth = placed.stats['map_error']
    assert math.hypot(dx, dy) == pytest.approx(0.2)
    assert dth == 0.0
    assert moved(pts).tolist() == wall(pts + np.array([dx, dy])).tolist()
