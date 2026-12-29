"""R20: dev's behavior driven by an estimated pose (SIM ONLY).

Method name ``trk:<sources>`` with sources joined by ``+``, for example
``trk:odom`` (dev's behavior with wheel odometry; same result as
``dev_baseline``), ``trk:gyro``, ``trk:gyro+gps``, ``trk:gyro+tags``,
``trk:vo``. Dev's state machine, search, approach and safety stage are
unchanged; only the pose they are given comes from ``tracking.PoseEstimator``
instead of the raw wheel odometry.

With ``gyro`` the robot stands still for the first ``CAL_S`` seconds so the
gyro bias can be estimated; that costs 2 of the 600 s and is charged to the
row. The estimate is exposed as ``est_pose`` so the simulator can LOG its
error; the sim never feeds it back.
"""
import dataclasses

from nav_bench import interface as itf
from nav_bench import tracking as tr
from nav_bench.baseline_dev import DevBaseline

CAL_S = 2.0


def parse(name):
    """'trk:gyro+gps' -> 'gyro+gps'."""
    return name.split(':', 1)[1] if ':' in name else 'odom'


class TrackingMethod(DevBaseline):
    """``DevBaseline`` fed an estimated pose."""

    needs_sensors = True

    def __init__(self, mode='odom', name=None):
        super().__init__(name=name or 'trk:%s' % mode)
        self.mode = mode
        self.sources = tr.parse_mode(mode)
        self.tag_count = 8 if 'tags8' in self.sources else (
            4 if 'tags' in self.sources else 0)
        self.est = None
        self.est_pose = (0.0, 0.0, 0.0)

    def reset(self, info, rng):
        """New machine, new filter (tags as surveyed, odom frame)."""
        super().reset(info, rng)
        self.est = tr.PoseEstimator(self.sources, tags=info.tags)
        self.est_pose = (0.0, 0.0, 0.0)

    def step(self, obs):
        """Estimate the pose, then run dev's behavior on it."""
        if self.sources:
            self.est_pose = self.est.update(obs.t, obs.odom, obs.extras)
        else:
            self.est_pose = tuple(obs.odom)     # trk:odom = dev_baseline
        if 'gyro' in self.sources and obs.t < CAL_S:
            return itf.Action(0.0, 0.0)
        return super().step(dataclasses.replace(obs, odom=self.est_pose))
