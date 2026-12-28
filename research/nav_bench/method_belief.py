"""R15: dev's behavior with a belief-map search (SIM ONLY)."""
import math

from nav_bench.baseline_dev import DevBaseline
from nav_bench.belief import BeliefSearch


def parse(name):
    """'belief:find=4,scan=1,edge=0' -> keyword arguments (all optional)."""
    body = name.split(':', 1)[1] if ':' in name else ''
    kw = {}
    for part in filter(None, body.split(',')):
        key, _, val = part.partition('=')
        if key not in ('find', 'scan', 'edge'):
            raise ValueError('unknown option %r in %r' % (key, name))
        kw[key] = float(val)
    return {'find_gain': kw.get('find', 0.0),
            'scan': bool(kw.get('scan', 0.0)),
            'edge_bias': kw.get('edge', 0.0)}


class BeliefMethod(DevBaseline):
    """``DevBaseline`` whose search path comes from ``BeliefSearch``."""

    def __init__(self, name='belief', **options):
        """``options``: find_gain, scan, edge_bias (see ``belief``)."""
        super().__init__(name=name)
        self.options = options

    def reset(self, info, rng):
        """Build the machine, then swap its search object."""
        super().reset(info, rng)
        self.bm._search = BeliefSearch(self.bm.p, camera=info.camera,
                                       **self.options)

    def step(self, obs):
        """Give the search the pose (to look), then act like dev."""
        x, y, yaw = obs.odom
        self.bm._search.observe((x - self.shift[0], y - self.shift[1], yaw))
        return super().step(obs)

    def arm_result(self, success, now, action):
        """A successful pick tells the belief where litter is."""
        super().arm_result(success, now, action)
        if success and action == 'pick':
            self.bm._search.note_find()
