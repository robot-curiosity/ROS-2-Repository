"""Pose estimator for R20: wheel odometry plus optional gyro, GPS, tags, VO.

Plain numpy, no ROS. One extended Kalman filter on (x, y, yaw) in the odom
frame (origin at the start pose, as everywhere in nav_bench). It sees only
what the real robot would have: the wheel odometry pose, and the ``extras``
of an Observation (gyro increment, GPS fix, tag measurements, VO increment).

Sources, switched by the mode string ``'gyro+gps+tags'`` etc.:

* base: wheel odometry increments (distance along the heading, yaw change);
* ``gyro``: the yaw change comes from the gyro, with a bias estimated while
  the wheels stand still (the robot stands still for the arm's pick time and
  during the 2 s hold that ``method_tracking`` adds at the start);
* ``vo``: the distance (and the yaw, unless ``gyro`` is there) come from the
  visual odometry when it has a value for the interval, else from the wheels;
* ``gps``: position fixes in the odom frame, a large fixed noise;
* ``tags`` / ``tags8``: base_link position of surveyed floor tags (4 or 8).

Noise levels below are set from the sensor models' stated levels, NOT tuned
on results (research/README.md rule 3).
"""
import math
from collections import deque

import numpy as np

CHI2_2DOF_99 = 9.21


def wrap(a):
    """Wrap an angle to [-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def parse_mode(mode):
    """'gyro+gps' -> {'gyro', 'gps'}; 'odom' -> empty set."""
    parts = {p for p in mode.split('+') if p}
    parts.discard('odom')
    bad = parts - {'gyro', 'gps', 'tags', 'tags8', 'vo'}
    if bad:
        raise ValueError('unknown tracking source(s): %s' % sorted(bad))
    if 'tags' in parts and 'tags8' in parts:
        raise ValueError('use tags or tags8, not both')
    return parts


class PoseEstimator:
    """EKF over the odom-frame pose (x, y, yaw)."""

    def __init__(self, sources, tags=None, gps_sigma=2.0,
                 p0=(0.02, 0.02, math.radians(1.0)), bias_rate=0.2,
                 history_s=1.5):
        self.src = set(sources)
        self.tags = {int(i): (float(x), float(y)) for i, x, y in (tags or [])}
        self.gps_sigma = gps_sigma
        self.p0 = p0
        self.bias_rate = bias_rate
        self.history_s = history_s
        self.reset()

    def reset(self):
        """Start state: the start pose, small uncertainty."""
        self.s = np.zeros(3)
        self.P = np.diag(np.square(self.p0))
        self.bias = 0.0
        self.last_odom = (0.0, 0.0, 0.0)   # odom starts at the origin
        self.hist = deque()           # (t, state, P)
        self.rejected = 0
        self.used = {'gps': 0, 'tags': 0, 'vo': 0}

    # -- prediction ---------------------------------------------------------

    def _predict(self, ds, dth, sig_ds, sig_dth):
        th = self.s[2] + dth / 2.0
        c, s = math.cos(th), math.sin(th)
        self.s += np.array([ds * c, ds * s, dth])
        self.s[2] = wrap(self.s[2])
        F = np.array([[1.0, 0.0, -ds * s], [0.0, 1.0, ds * c],
                      [0.0, 0.0, 1.0]])
        G = np.array([[c, -0.5 * ds * s], [s, 0.5 * ds * c], [0.0, 1.0]])
        Q = G @ np.diag([sig_ds ** 2, sig_dth ** 2]) @ G.T
        self.P = F @ self.P @ F.T + Q

    # -- updates ------------------------------------------------------------

    def _update(self, innov, H, R, state=None, P=None):
        """EKF update; returns False if the gate rejects the measurement.

        ``state``/``P`` are the filter's values when the measurement was
        taken (delayed measurement); the correction is applied to the
        current state.
        """
        Pm = self.P if P is None else P
        S = H @ Pm @ H.T + R
        d2 = float(innov @ np.linalg.solve(S, innov))
        if d2 > CHI2_2DOF_99:
            self.rejected += 1
            return False
        K = Pm @ H.T @ np.linalg.inv(S)
        self.s = self.s + K @ innov
        self.s[2] = wrap(self.s[2])
        I_KH = np.eye(3) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T
        return True

    def _gps(self, fix):
        z = np.array(fix[:2])
        H = np.array([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
        R = np.eye(2) * self.gps_sigma ** 2
        if self._update(z - self.s[:2], H, R):
            self.used['gps'] += 1

    def _tag(self, meas):
        tid, xb, yb, t_cap = meas
        if tid not in self.tags or not self.hist:
            return
        # Estimate when the picture was taken (nearest older sample).
        old = self.hist[0]
        for h in self.hist:
            if h[0] <= t_cap + 1e-9:
                old = h
        _, so, Po = old
        tx, ty = self.tags[tid]
        dx, dy = tx - so[0], ty - so[1]
        c, s = math.cos(so[2]), math.sin(so[2])
        h = np.array([c * dx + s * dy, -s * dx + c * dy])
        H = np.array([[-c, -s, h[1]], [s, -c, -h[0]]])
        r = math.hypot(xb, yb)
        sig = 0.02 + 0.03 * r
        R = np.eye(2) * sig ** 2
        if self._update(np.array([xb, yb]) - h, H, R, P=Po):
            self.used['tags'] += 1

    # -- the one call per tick ---------------------------------------------

    def update(self, t, odom, extras=None):
        """Feed the wheel odometry pose and the extras; return (x, y, yaw)."""
        extras = extras or {}
        x0, y0, th0 = self.last_odom
        dth_w = wrap(odom[2] - th0)
        mid = th0 + dth_w / 2.0
        ds_w = (odom[0] - x0) * math.cos(mid) + (odom[1] - y0) * math.sin(mid)
        self.last_odom = tuple(odom)
        moving = abs(ds_w) > 1e-6 or abs(dth_w) > 1e-6
        ds, sig_ds = ds_w, 0.03 * abs(ds_w) + 1e-3
        dth, sig_dth = dth_w, 0.20 * abs(dth_w) + 5e-4 + 0.01 * abs(ds_w)
        vo = extras.get('vo') if 'vo' in self.src else None
        if vo is not None:
            ds, sig_ds = vo[0], 0.02 * abs(vo[0]) + 1e-3
            dth = vo[1]
            sig_dth = 0.03 * abs(vo[1]) + 5e-4 + 0.002 * math.sqrt(abs(vo[0]))
            self.used['vo'] += 1
        gdt = extras.get('gyro_dt', 0.0)
        if 'gyro' in self.src and gdt > 0.0:
            rate = extras['gyro_dtheta'] / gdt
            if not moving:
                self.bias += self.bias_rate * (rate - self.bias)
            dth = (rate - self.bias) * gdt
            sig_dth = 1e-3 + 0.01 * abs(dth)
        self._predict(ds, dth, sig_ds, sig_dth)
        self.hist.append((t, self.s.copy(), self.P.copy()))
        while self.hist and self.hist[0][0] < t - self.history_s:
            self.hist.popleft()
        if 'gps' in self.src and extras.get('gps') is not None:
            self._gps(extras['gps'])
        if self.src & {'tags', 'tags8'}:
            for meas in extras.get('tags', ()):
                self._tag(meas)
        return float(self.s[0]), float(self.s[1]), float(self.s[2])
