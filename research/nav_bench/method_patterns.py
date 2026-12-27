"""R14: dev's behavior with a different search pattern (SIM ONLY)."""
import math

import numpy as np

from nav_bench import patterns as pt
from nav_bench.baseline_dev import DevBaseline


class PatternMethod(DevBaseline):
    """``DevBaseline`` whose search path is one of ``patterns.ALL``."""

    def __init__(self, pattern, spacing=None, name=None):
        """``spacing`` in metres overrides dev's derived row spacing."""
        super().__init__(name=name or 'pat_%s' % pattern)
        self.pattern = pattern
        self.spacing = spacing

    def reset(self, info, rng):
        """Build the machine, then swap its search object."""
        super().reset(info, rng)
        self.bm._search = pt.PatternSearch(
            self.pattern, self.bm.p,
            rng=np.random.default_rng(int(rng.integers(1 << 31))),
            spacing=self.spacing)

    def step(self, obs):
        """Feed the search object the pose and the nearest front range."""
        x, y, yaw = obs.odom
        pose = (x - self.shift[0], y - self.shift[1], yaw)
        fronts = [obs.sonar.get(n, math.inf) for n in ('front_1', 'front_2')]
        ranges = [r for r in fronts if r == r]
        self.bm._search.observe(pose, min(ranges) if ranges else None)
        return super().step(obs)
