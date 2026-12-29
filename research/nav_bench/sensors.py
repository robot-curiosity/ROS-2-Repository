"""Extra sensors for position tracking (R20, SIM ONLY).

Used only when the method asks for them (``needs_sensors = True``); a method
that does not, such as ``dev_baseline``, sees an identical simulation. The
sensors draw from their OWN random generator, so no random number of the
existing simulation moves.

Every error level below is an ASSUMPTION, not a measurement (the IMU model,
GPS module and camera of the real robot are TODO: Bryan). What each model
stands for:

* gyro: yaw rate of the TRUE motion (including the turning loss of the skid
  steer, which wheel odometry cannot see) plus a constant bias that walks
  slowly, plus white noise. A consumer MEMS gyro.
* gps: a plain (non-RTK) receiver, 1 Hz, error = slowly varying part
  (Gauss-Markov) + white part. Given in the odom frame, so the start pose in
  the arena is assumed known (the robot is placed on a mark).
* tags: flat AprilTags on the floor at the corners (and side middles) of the
  arena, positions surveyed with a tape (error ``tag_survey_std``). Seen
  only inside the camera's real floor footprint, within ``tag_range_max``,
  with the detector's delay. The measurement is the tag centre in base_link.
* vo: increments (distance along the heading, yaw change) from a visual
  odometry that is MODELLED, not implemented: scale error per episode, noise
  per interval, and a dropout when the robot turns fast (motion blur).
"""
import math
from collections import deque
from dataclasses import dataclass

import numpy as np

from nav_bench import world as wl


@dataclass
class SensorParams:
    """Sensor error levels. All assumptions. TODO: Bryan to fill in."""

    gyro_bias_std: float = 0.005     # rad/s (0.3 deg/s) at the start
    gyro_bias_walk: float = 1e-4     # rad/s per sqrt(s)
    gyro_noise: float = 0.005        # rad/s per physics tick (20 Hz)
    gps_rate_hz: float = 1.0
    gps_walk_std: float = 1.5        # m, slowly varying part (per axis)
    gps_tau: float = 60.0            # s, correlation time of that part
    gps_white_std: float = 0.3       # m, per fix and axis
    tag_inset: float = 0.5           # m from the arena edge
    tag_range_max: float = 3.0       # m
    tag_detect_p: float = 0.8        # per picture inside the footprint
    tag_noise_abs: float = 0.02      # m, per axis
    tag_noise_rel: float = 0.03      # m per m of range
    tag_survey_std: float = 0.03     # m, error of the surveyed positions
    tag_delay_s: float = 0.2         # same as the detector
    vo_scale_std: float = 0.015      # per episode
    vo_noise_rel: float = 0.01       # per interval, on the distance
    vo_yaw_rel: float = 0.02         # per interval, on the yaw change
    vo_yaw_abs: float = 0.002        # rad per interval and sqrt(m)
    vo_blur_rate: float = 0.8        # rad/s above which VO may drop out
    vo_blur_p: float = 0.5


def tag_world_positions(world, count, inset):
    """Tag centres in the world frame: 4 corners, or 8 with side middles."""
    w, h = world.width, world.height
    pts = [(inset, inset), (w - inset, inset), (w - inset, h - inset),
           (inset, h - inset)]
    if count > 4:
        pts += [(w / 2.0, inset), (w - inset, h / 2.0),
                (w / 2.0, h - inset), (inset, h / 2.0)]
    return pts[:count]


class SensorSuite:
    """Generates gyro, GPS, tag and VO readings from the true motion."""

    def __init__(self, world, params, seed, tag_count=4):
        self.w = world
        self.p = params
        self.rng = np.random.default_rng([int(seed), int(world.seed), 91])
        r = self.rng
        self.gyro_bias = params.gyro_bias_std * r.standard_normal()
        self.gyro_dtheta = 0.0
        self.gyro_dt = 0.0
        self.vo_scale = params.vo_scale_std * r.standard_normal()
        self.vo_ds = 0.0
        self.vo_dth = 0.0
        self.vo_blur = 0.0
        self.gps_slow = params.gps_walk_std * r.standard_normal(2)
        self.gps_last = -1e9
        truth = tag_world_positions(world, tag_count, params.tag_inset)
        self.tags_true = [wl.to_odom(world, x, y) for x, y in truth]
        self.tags_survey = [
            (i, x + params.tag_survey_std * r.standard_normal(),
             y + params.tag_survey_std * r.standard_normal())
            for i, (x, y) in enumerate(self.tags_true)]
        self._tag_queue = deque()

    # -- called every physics tick ---------------------------------------

    def drive_tick(self, dt, before, after):
        """Accumulate gyro and VO from the true motion of one tick."""
        p = self.p
        dth = wl.wrap(after[2] - before[2])
        self.gyro_bias += p.gyro_bias_walk * math.sqrt(dt) \
            * self.rng.standard_normal()
        rate = dth / dt + self.gyro_bias \
            + p.gyro_noise * self.rng.standard_normal()
        self.gyro_dtheta += rate * dt
        self.gyro_dt += dt
        mid = before[2] + dth / 2.0
        dx, dy = after[0] - before[0], after[1] - before[1]
        self.vo_ds += dx * math.cos(mid) + dy * math.sin(mid)
        self.vo_dth += dth
        self.vo_blur = max(self.vo_blur, abs(dth) / dt)

    # -- called at the detector rate -------------------------------------

    def detect_tick(self, t, pose, to_base, visible):
        """Queue the tags seen in this picture (delivered after the delay).

        ``to_base(points)`` -> base_link points, ``visible(base)`` -> bool
        mask of points inside the camera footprint (both from the sim).
        """
        p = self.p
        # Tag positions are in the odom frame; the sim's helpers use the
        # world frame, so convert back with the true start pose.
        sx, sy, sth = self.w.start
        c, s = math.cos(sth), math.sin(sth)
        world_pts = np.array([[sx + c * x - s * y, sy + s * x + c * y]
                              for x, y in self.tags_true])
        base = to_base(world_pts)
        seen = visible(base)
        out = []
        for i, (b, ok) in enumerate(zip(base, seen)):
            r = math.hypot(b[0], b[1])
            if not ok or r > p.tag_range_max:
                continue
            if self.rng.random() > p.tag_detect_p:
                continue
            sig = p.tag_noise_abs + p.tag_noise_rel * r
            out.append((i, float(b[0] + sig * self.rng.standard_normal()),
                        float(b[1] + sig * self.rng.standard_normal()), t))
        if out:
            self._tag_queue.append((t + p.tag_delay_s, out))

    # -- called at the method rate ---------------------------------------

    def sample(self, t, pose):
        """The extras dict for one Observation; clears the accumulators."""
        p = self.p
        out = {'gyro_dtheta': self.gyro_dtheta, 'gyro_dt': self.gyro_dt}
        self.gyro_dtheta = self.gyro_dt = 0.0
        # VO: error applied to the interval's true increment.
        ds, dth, blur = self.vo_ds, self.vo_dth, self.vo_blur
        self.vo_ds = self.vo_dth = self.vo_blur = 0.0
        r = self.rng
        if blur > p.vo_blur_rate and r.random() < p.vo_blur_p:
            out['vo'] = None
        else:
            out['vo'] = (
                ds * (1.0 + self.vo_scale + p.vo_noise_rel
                      * r.standard_normal()),
                dth * (1.0 + p.vo_yaw_rel * r.standard_normal())
                + p.vo_yaw_abs * math.sqrt(abs(ds)) * r.standard_normal())
        # GPS.
        gps = None
        if t - self.gps_last >= 1.0 / p.gps_rate_hz - 1e-9:
            a = math.exp(-1.0 / p.gps_rate_hz / p.gps_tau)
            self.gps_slow = a * self.gps_slow + math.sqrt(1 - a * a) \
                * p.gps_walk_std * r.standard_normal(2)
            self.gps_last = t
            ox, oy = wl.to_odom(self.w, pose[0], pose[1])
            noise = self.gps_slow + p.gps_white_std * r.standard_normal(2)
            gps = (ox + float(noise[0]), oy + float(noise[1]), t)
        out['gps'] = gps
        # Tags delivered by now.
        tags = []
        while self._tag_queue and self._tag_queue[0][0] <= t:
            tags.extend(self._tag_queue.popleft()[1])
        out['tags'] = tags
        return out

    def true_odom_pose(self, pose):
        """True pose in the odom frame: x, y, yaw."""
        x, y = wl.to_odom(self.w, pose[0], pose[1])
        return x, y, wl.wrap(pose[2] - self.w.start[2])
