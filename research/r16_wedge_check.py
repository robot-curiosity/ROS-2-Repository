"""R16 side finding: dev's search alone, with the detector switched off.

    PYTHONPATH=research python3 research/r16_wedge_check.py

Runs the unchanged dev behavior with every detection removed, 300 s per
episode, on a few worlds, and writes research/results/r16/wedge_check.csv.
It shows how far dev's SEARCH (lawnmower plus avoidance) gets on its own.
SIM ONLY. Needs PYTHONPATH=research.
"""
import csv
import dataclasses
import os

from nav_bench import sim
from nav_bench import world as wl
from nav_bench.baseline_dev import DevBaseline

CASES = [('yard_obstacles', 'dense', 1000), ('yard_obstacles', 'sparse', 1001),
         ('yard_obstacles', 'dense', 1002), ('walls_corners', 'dense', 1000),
         ('walls_corners', 'sparse', 1001), ('open_yard', 'dense', 1000)]
OUT = os.path.join(os.path.dirname(__file__), 'results', 'r16',
                   'wedge_check.csv')


class NoDetector(DevBaseline):
    """Dev's behavior that never gets a detection."""

    def step(self, obs):
        """Drop the target, then act like dev."""
        return super().step(dataclasses.replace(obs, target=None))


def main():
    """Run the cases and write the CSV."""
    rows = []
    for layout, litter, seed in CASES:
        r = sim.Episode(wl.make_world(layout, litter, seed),
                        NoDetector(name='no_detector'),
                        sim.SimParams(duration_s=300.0), seed=seed).run()
        rows.append({'layout': layout, 'litter': litter, 'seed': seed,
                     'distance_m': round(r['distance_m'], 1),
                     'coverage': round(r['coverage'], 2),
                     'collisions': r['collisions']})
        print(rows[-1])
    with open(OUT, 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)


if __name__ == '__main__':
    main()
