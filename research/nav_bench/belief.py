"""R15: search by belief map (SIM ONLY).

``BeliefSearch`` replaces only ``BehaviorMachine._search`` (as the R14
patterns do), so approach, blind drive, avoidance and safety stay dev's.

Idea: keep a map of how much litter is still expected in every 0.25 m cell
(``prior`` times a "not yet looked at" factor ``look``). The next waypoint is
the one with the most expected finds per second of travel. Three switches:

* ``find_gain``: after every successful pick the cells around the pick spot
  get more prior (litter often lies in clusters) and are re-opened for a look;
* ``edge_bias``: extra prior near the edge of the search area (litter
  collects along walls). It is only a guess: the sim does NOT put more litter
  at the edge, so a value above 0 is a test of a wrong prior;
* ``scan``: stop-and-scan (turn 360 degrees in place at every waypoint) against
  drive-and-look (the camera only looks along the path).

Pure numpy, no ROS. Poses are (x, y, yaw) in the odom frame shifted so the
search area is centred on the origin, as for the patterns in ``patterns.py``.
"""
import math

import numpy as np

from dev_snapshot import search_pattern as sp
from nav_bench import patterns as pt
from nav_bench.sim import floor_to_image, visible_mask

# What the method assumes about its own detector. These are the sim's
# numbers (0.90 up to 1.5 m, 0.35 at 2.8 m); on the robot they would be
# measured. TODO: Bryan, only matters if this is ever built for the robot.
P_NEAR, P_FAR, R_FULL, R_FAR = 0.90, 0.35, 1.5, 2.8
TURN_RATE = 0.8      # rad/s assumed when turning toward a waypoint
SCAN_RATE = 0.6      # rad/s while scanning in place


def footprint_offsets(cam, step=0.1, reach=3.2):
    """Points of the camera's floor view in base_link, with detection chance.

    Returns an (N, 3) array of (x, y, p): p is the chance that the detector
    reports a litter item lying at that point (assumed curve, see above).
    """
    xs = np.arange(0.0, reach, step)
    ys = np.arange(-reach / 2.0, reach / 2.0 + 1e-9, step)
    gx, gy = np.meshgrid(xs, ys, indexing='ij')
    pts = np.stack([gx.ravel(), gy.ravel()], 1)
    vis = visible_mask(floor_to_image(pts, cam), 0.02)
    pts = pts[vis]
    r = np.hypot(pts[:, 0], pts[:, 1])
    frac = np.clip((r - R_FULL) / (R_FAR - R_FULL), 0.0, 1.0)
    p = P_NEAR + (P_FAR - P_NEAR) * frac
    return np.column_stack([pts, p])


class BeliefMap:
    """Expected litter per cell: ``prior * look`` (look 1 = never looked at)."""

    def __init__(self, hl, hw, cam, cell=0.25, edge_bias=0.0):
        """Grid over [-hl, hl] x [-hw, hw]; ``edge_bias`` >= 0."""
        self.cell = cell
        self.nx = max(1, int(math.ceil(2 * hl / cell)))
        self.ny = max(1, int(math.ceil(2 * hw / cell)))
        self.x0, self.y0 = -hl, -hw
        xs = self.x0 + (np.arange(self.nx) + 0.5) * cell
        ys = self.y0 + (np.arange(self.ny) + 0.5) * cell
        self.cx, self.cy = np.meshgrid(xs, ys, indexing='ij')
        d_edge = np.minimum.reduce([self.cx - self.x0, hl - self.cx,
                                    self.cy - self.y0, hw - self.cy])
        self.prior = 1.0 + edge_bias * np.exp(-np.maximum(d_edge, 0.0) / 0.7)
        self.look = np.ones((self.nx, self.ny))
        self.fp = footprint_offsets(cam)

    def belief(self):
        """Expected litter per cell."""
        return self.prior * self.look

    def remaining(self):
        """Share of the original belief mass that has not been looked at."""
        return float(self.belief().sum() / self.prior.sum())

    def _cells(self, pose):
        """Flat cell index and detection chance of the view from ``pose``."""
        c, s = math.cos(pose[2]), math.sin(pose[2])
        x = pose[0] + c * self.fp[:, 0] - s * self.fp[:, 1]
        y = pose[1] + s * self.fp[:, 0] + c * self.fp[:, 1]
        i = np.floor((x - self.x0) / self.cell).astype(int)
        j = np.floor((y - self.y0) / self.cell).astype(int)
        ok = (i >= 0) & (i < self.nx) & (j >= 0) & (j < self.ny)
        return (i[ok] * self.ny + j[ok]), self.fp[ok, 2]

    def see(self, pose):
        """Update ``look`` for what the camera sees from ``pose``."""
        idx, p = self._cells(pose)
        flat = self.look.reshape(-1)
        np.minimum.at(flat, idx, 1.0 - p)

    def gain(self, poses):
        """Expected finds when the camera looks from every pose in ``poses``."""
        best = np.zeros(self.nx * self.ny)
        for pose in poses:
            idx, p = self._cells(pose)
            np.maximum.at(best, idx, p)
        return float((best * self.belief().reshape(-1)).sum())

    def note_find(self, x, y, gain, sigma=0.8, relook=0.7):
        """More prior (peak ``gain``) and a re-opened look around (x, y)."""
        w = np.exp(-((self.cx - x) ** 2 + (self.cy - y) ** 2)
                   / (2.0 * sigma ** 2))
        self.prior = self.prior + gain * w
        self.look = self.look + (1.0 - self.look) * relook * w

    def new_lap(self):
        """Forget what was looked at (every cell becomes unseen again)."""
        self.look[:] = 1.0


class BeliefSearch(sp.LawnmowerSearch):
    """Drop-in for dev's ``LawnmowerSearch``: go where the belief is highest."""

    def __init__(self, params=None, camera=None, find_gain=0.0,
                 edge_bias=0.0, scan=False, speed=None, cand_step=0.75,
                 lap_reset=0.12):
        """See the module doc. ``camera`` is the method's own CameraModel."""
        super().__init__(params)
        from dev_snapshot.ground_projection import CameraModel
        self.camera = camera or CameraModel()
        self.find_gain, self.edge_bias = float(find_gain), float(edge_bias)
        self.scan, self.cand_step = bool(scan), float(cand_step)
        self.lap_reset = float(lap_reset)
        self.speed = float(speed or self.p['search_speed'])
        self.map = None
        self._pose = (0.0, 0.0, 0.0)
        self._scan_left = 0.0
        self._scan_yaw = 0.0
        self.scans = 0

    def _extent(self):
        p = self.p
        return pt.half_sizes(p['search_area_length'], p['search_area_width'],
                             p['search_edge_margin'])

    def observe(self, pose, front_range=None):
        """Called every tick: look (the camera sees the floor ahead)."""
        self._pose = pose
        if self.map is not None:
            self.map.see(pose)

    def note_find(self, ahead=0.45):
        """A pick succeeded: the item lay about ``ahead`` m in front."""
        if self.map is None or self.find_gain <= 0:
            return
        x, y, yaw = self._pose
        self.map.note_find(x + ahead * math.cos(yaw),
                           y + ahead * math.sin(yaw), self.find_gain)

    # -- choosing the next waypoint ---------------------------------------

    def _candidates(self):
        hl, hw = self._extent()
        n_x = max(2, int(round(2 * hl / self.cand_step)) + 1)
        n_y = max(2, int(round(2 * hw / self.cand_step)) + 1)
        return [(float(x), float(y)) for x in np.linspace(-hl, hl, n_x)
                for y in np.linspace(-hw, hw, n_y)]

    def _path_poses(self, pose, target, spacing=0.4):
        """Poses along the straight drive from ``pose`` to ``target``."""
        dx, dy = target[0] - pose[0], target[1] - pose[1]
        dist = math.hypot(dx, dy)
        th = math.atan2(dy, dx)
        n = max(1, int(dist / spacing))
        return [(pose[0] + dx * k / n, pose[1] + dy * k / n, th)
                for k in range(1, n + 1)]

    def choose(self, pose):
        """Waypoint with the most expected finds per second of travel."""
        if self.map.remaining() < self.lap_reset:
            self.map.new_lap()
            self.laps += 1
        best, best_score = None, -1.0
        for cand in self._candidates():
            dist = math.hypot(cand[0] - pose[0], cand[1] - pose[1])
            if dist < 0.5:
                continue
            turn = abs(sp.wrap(math.atan2(cand[1] - pose[1],
                                          cand[0] - pose[0]) - pose[2]))
            seconds = dist / self.speed + turn / TURN_RATE
            poses = self._path_poses(pose, cand)
            if self.scan:
                th0 = poses[-1][2]
                poses = poses + [(cand[0], cand[1], th0 + k * math.pi / 3)
                                 for k in range(6)]
                seconds += 2 * math.pi / SCAN_RATE
            score = self.map.gain(poses) / max(seconds, 1.0)
            if score > best_score:
                best, best_score = cand, score
        return best or (0.0, 0.0)

    # -- LawnmowerSearch hooks --------------------------------------------

    def _ensure(self, pose):
        if self.waypoints:
            return
        hl, hw = self._extent()
        self.map = BeliefMap(hl, hw, self.camera, edge_bias=self.edge_bias)
        self.map.see(pose)
        self.waypoints = [self.choose(pose)]
        self.index = 0
        self._best_dist = math.inf
        self._progress_time = None
        if self.scan:
            self._start_scan(pose)

    def _start_scan(self, pose):
        self._scan_left = 2 * math.pi
        self._scan_yaw = pose[2]
        self.scans += 1

    def _next(self):
        self.waypoints = [self.choose(self._pose)]
        self.index = 0
        self._best_dist = math.inf
        self._progress_time = None
        if self.scan:
            self._start_scan(self._pose)

    def step(self, pose, now):
        """Spin in place while scanning, else drive like the dev search."""
        self._pose = pose
        if self._scan_left > 0.0:
            if now - self._last_step > 1.0 and self.waypoints:
                self._scan_left = 0.0          # interrupted: drop the scan
            else:
                self._last_step = now
                self._best_dist = math.inf     # the stuck timer waits
                self._progress_time = now
                self._scan_left -= abs(sp.wrap(pose[2] - self._scan_yaw))
                self._scan_yaw = pose[2]
                if self._scan_left > 0.0:
                    return 0.0, SCAN_RATE
        return super().step(pose, now)
