"""R18: time of one plan on the grid (this container, NOT the Pi 5; see R24).

    PYTHONPATH=research python3 research/r18_timing.py
A 14 x 14 m grid of 0.1 m cells (196 x 196) with the `walls_corners`-like
wall, from one side to the other. Median and worst of 20 plans per planner.
"""
import statistics
import time

import numpy as np

from nav_bench import gridplan as gp


def main():
    """Print one line per planner."""
    g = gp.Grid((-5.0, 5.0, -5.0, 5.0))
    g.fill_from(lambda p: (np.abs(p[:, 0]) < 0.06) & (np.abs(p[:, 1]) < 4.0))
    blocked = g.inflated(0.30)
    print('grid %d x %d cells, %d blocked' % (g.nx, g.ny, int(blocked.sum())))
    for kind in ('astar', 'thetastar', 'rrtstar', 'dstarlite', 'hybrid'):
        times, lengths = [], []
        for k in range(20):
            t = time.perf_counter()
            path = gp.plan(kind, g, blocked, (-4.0, 0.0), (4.0, 0.0),
                           rng=np.random.default_rng(k), yaw=0.0,
                           state=gp.DStarLite())
            times.append((time.perf_counter() - t) * 1000.0)
            lengths.append(gp.path_length(path) if path else float('nan'))
        print('%-10s median %6.1f ms  worst %6.1f ms  path %.2f m '
              '(median)' % (kind, statistics.median(times), max(times),
                            statistics.median(lengths)))


def repair_timing():
    """D* Lite kept between calls: first plan against a plan after the
    robot moved 0.5 m and a 1 m stretch of the wall appeared (20 repeats)."""
    g = gp.Grid((-5.0, 5.0, -5.0, 5.0))
    g.fill_from(lambda p: (np.abs(p[:, 0]) < 0.06) & (np.abs(p[:, 1]) < 4.0))
    base = g.inflated(0.30)
    more = base.copy()
    more[g.to_cell(0.0, 4.2)[0] - 3:g.to_cell(0.0, 4.2)[0] + 4,
         g.to_cell(0.0, 4.2)[1]:g.to_cell(0.0, 5.2)[1]] = True
    first, repair, fresh = [], [], []
    for _ in range(20):
        d = gp.DStarLite()
        t = time.perf_counter()
        gp.plan('dstarlite', g, base, (-4.0, 0.0), (4.0, 0.0), state=d)
        first.append((time.perf_counter() - t) * 1000.0)
        t = time.perf_counter()
        gp.plan('dstarlite', g, more, (-3.5, 0.0), (4.0, 0.0), state=d)
        repair.append((time.perf_counter() - t) * 1000.0)
        t = time.perf_counter()
        gp.plan('astar', g, more, (-3.5, 0.0), (4.0, 0.0))
        fresh.append((time.perf_counter() - t) * 1000.0)
    print('dstarlite first plan median %.1f ms, repair after a move and a '
          'change %.1f ms (%d expansions), A* from scratch %.1f ms' % (
              statistics.median(first), statistics.median(repair),
              d.repair_expanded, statistics.median(fresh)))


if __name__ == '__main__':
    main()
    repair_timing()
