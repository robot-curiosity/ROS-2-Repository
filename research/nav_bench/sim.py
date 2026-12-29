"""The nav_bench simulator (v1, SIM ONLY). Pure Python and numpy.

Models, with every constant in ``SimParams`` (all are assumptions, none is
measured on the robot; the field that needs a real value says so):

* skid-steer drive with first-order wheel lag, per-episode wheel gain error,
  turning loss (the robot turns less than the wheels say) and slip noise;
* wheel odometry that integrates the *commanded-geometry* wheel speeds, so it
  does not see the turning loss (this is the drift);
* eight HC-SR04 sonars fired one at a time in the dev firing order, with
  ``settle_gap + echo time`` per ping, cone, noise, dropouts, cross-talk
  spikes, oblique-surface misses and the dev 3-sample median filter;
* the real camera ground footprint (``dev_snapshot.ground_projection``), with
  its near limit, detection probability falling with range, pixel noise,
  latency, and false positives;
* an arm that takes ``pick_time_s`` etc. and picks only what is inside the
  pick zone.
"""
import math
from dataclasses import dataclass, field

import numpy as np

from nav_bench import interface as itf
from nav_bench import sensors as sn
from nav_bench import world as wl
from dev_snapshot import detection_logic as dl
from dev_snapshot import ground_projection as gp
from dev_snapshot import sonar_scheduler as ss
from dev_snapshot import ultrasonic_logic as ul

# Sonar positions in base_link (x, y) and headings. Layout and headings from
# docs/TODO.md "Sensor layout"; positions are a working assumption (TODO:
# Bryan to give the real CAD positions).
SONAR_POSE = {
    'front_1': (0.23, 0.10, 0.20),
    'front_2': (0.23, -0.10, -0.20),
    'rear_1': (-0.23, -0.10, math.pi - 0.20),
    'rear_2': (-0.23, 0.10, math.pi + 0.20),
    'left_1': (0.10, 0.26, math.pi / 2),
    'left_2': (-0.10, 0.26, math.pi / 2),
    'right_1': (0.10, -0.26, -math.pi / 2),
    'right_2': (-0.10, -0.26, -math.pi / 2),
}


# R20: lags (s) at which the return-to-item error is reported.
RETURN_LAGS = (30, 60, 120, 300)


@dataclass
class SimParams:
    """All simulator constants. Defaults are assumptions, not measurements."""

    duration_s: float = 600.0
    dt: float = 0.05                 # physics step
    rate_hz: float = 10.0            # method call rate (behavior rate_hz)
    # Drive.
    track: float = 0.481             # CAD per STATE.md, not measured
    max_linear: float = 0.4          # m/s hard limit of the drive
    max_angular: float = 1.0         # rad/s
    wheel_tau: float = 0.25          # s, wheel speed lag. assumption
    wheel_gain_std: float = 0.02     # per-wheel speed error, per episode
    turn_ratio_mean: float = 0.85    # true yaw rate / wheel-implied yaw rate
    turn_ratio_std: float = 0.04     # per episode. assumption (skid steer)
    turn_ratio_tick_std: float = 0.03
    long_slip_mean: float = 0.02     # fraction of forward speed lost
    long_slip_std: float = 0.01
    yaw_noise_std: float = 0.01      # rad/s white noise on true yaw rate
    odom_scale_std: float = 0.01     # wheel radius calibration error
    odom_noise_std: float = 0.01     # encoder speed noise (fraction)
    # Sonar (settle gap and echo timeout are the robot.yaml values).
    settle_gap_s: float = 0.06
    echo_timeout_s: float = 0.025
    firing_order: str = 'front_priority'
    median_window: int = 3
    sonar_cone_deg: float = 12.0     # half angle of the cone. assumption
    sonar_noise_m: float = 0.005
    sonar_noise_rel: float = 0.01
    sonar_dropout_p: float = 0.03    # no echo although something is there
    sonar_spike_p: float = 0.01      # cross-talk: random short range
    sonar_oblique_deg: float = 50.0  # beyond this incidence echoes often miss
    sonar_oblique_miss_p: float = 0.6
    # Camera and detector. assumptions: TODO Bryan from eval_detector.
    camera: gp.CameraModel = field(default_factory=gp.CameraModel)
    detector_rate_hz: float = 5.0
    detector_latency_s: float = 0.2
    detect_p_near: float = 0.90      # up to detect_full_range
    detect_p_far: float = 0.35       # at detect_far_range
    detect_full_range: float = 1.5
    detect_far_range: float = 2.8
    pixel_noise: float = 0.01        # normalized image units
    false_pos_per_s: float = 0.05
    false_pos_hold_s: float = 1.5
    # Arm. pick_time_s etc. are guesses, not measured (TODO: Bryan).
    pick_zone: tuple = (0.35, 0.56)  # STATE.md
    pick_lateral: float = 0.10       # m either side. assumption
    pick_time_s: float = 8.0
    deposit_time_s: float = 4.0
    stow_time_s: float = 3.0
    grasp_success_p: float = 1.0     # grasping is grasp_bench's job
    # Metrics.
    near_miss_m: float = 0.10
    coverage_cell: float = 0.2


def visible_mask(u_v, margin=0.0):
    """True where normalized image points (N, 2) are inside the image."""
    u, v = u_v[:, 0], u_v[:, 1]
    return (u >= margin) & (u <= 1 - margin) & (v >= margin) & (v <= 1 - margin)


def floor_to_image(pts, cam):
    """Vectorized ``camera_footprint.floor_point_to_image`` for (N, 2) points.

    Points behind the camera give NaN. Checked against the scalar version
    in the tests.
    """
    forward = pts[:, 0] - cam.x
    right = cam.y - pts[:, 1]
    down = cam.height
    c, s = math.cos(cam.pitch_rad), math.sin(cam.pitch_rad)
    along = forward * c + down * s
    perp = -forward * s + down * c
    with np.errstate(divide='ignore', invalid='ignore'):
        u = 0.5 + (right / along) / (2.0 * math.tan(cam.hfov_rad / 2.0))
        v = 0.5 + (perp / along) / (2.0 * math.tan(cam.vfov_rad / 2.0))
    bad = along <= 1e-9
    u[bad] = np.nan
    v[bad] = np.nan
    return np.stack([u, v], 1)


class Episode:
    """One run of one method in one world."""

    def __init__(self, world, method, params=None, seed=0):
        """Create the episode; ``seed`` drives every random draw in the sim."""
        self.w = world
        self.m = method
        self.p = params or SimParams()
        self.rng = np.random.default_rng([int(seed), int(world.seed), 77])
        p = self.p
        # True state.
        self.pose = np.array(world.start, dtype=float)
        self.wheel = np.zeros(2)          # actual left, right wheel speed
        self.cmd = (0.0, 0.0)
        # Per-episode errors.
        self.gain = 1.0 + p.wheel_gain_std * self.rng.standard_normal(2)
        self.turn_ratio = float(np.clip(
            p.turn_ratio_mean + p.turn_ratio_std * self.rng.standard_normal(),
            0.6, 1.0))
        self.long_slip = float(np.clip(
            p.long_slip_mean + p.long_slip_std * self.rng.standard_normal(),
            0.0, 0.2))
        self.odom_scale = 1.0 + p.odom_scale_std * self.rng.standard_normal()
        self.odom = np.zeros(3)           # x, y, yaw in the odom frame
        # Sonar.
        self.order = ss.firing_order(itf.SONAR_NAMES, p.firing_order)
        self.order_i = 0
        self.sonar_clock = 0.0
        self.sonar = {}
        self.sonar_stamp = {}
        self.filters = {n: ul.MedianFilter(p.median_window)
                        for n in itf.SONAR_NAMES}
        # Detector.
        self.target_queue = []            # (deliver_time, target dict)
        self.target = None
        self.target_stamp = None
        self.phantoms = []                # (x, y, expire) in world frame
        self.frame = 0
        # Arm.
        self.arm = None                   # (action, end_time, success)
        self.remaining = np.ones(len(world.items), dtype=bool)
        # Metrics.
        self.t = 0.0
        self.collected = 0
        self.collect_times = []
        self.false_picks = 0
        self.picks_started = 0
        self.pick_log = []          # R19: true item (x, y) in base_link
        self.arm_time = 0.0
        self.distance = 0.0
        self.turning = 0.0
        self.collisions = 0
        self.near_misses = 0
        self._in_collision = False
        self._in_near = False
        self._free_since = 0.0
        self.min_clear = math.inf
        self.time_outside = 0.0
        cell = p.coverage_cell
        self.cov_nx = int(math.ceil(world.width / cell))
        self.cov_ny = int(math.ceil(world.height / cell))
        gx, gy = np.meshgrid((np.arange(self.cov_nx) + 0.5) * cell,
                             (np.arange(self.cov_ny) + 0.5) * cell,
                             indexing='ij')
        self.cov_pts = np.stack([gx.ravel(), gy.ravel()], 1)
        self.cov_free = world.signed_distance(self.cov_pts) > 0.1
        self.cov_seen = np.zeros(len(self.cov_pts), dtype=bool)
        # R20: extra sensors only for methods that ask (own random stream),
        # and a log of the pose error the method was given.
        self.sens = None
        if getattr(method, 'needs_sensors', False):
            self.sens = sn.SensorSuite(
                world, sn.SensorParams(), seed,
                tag_count=getattr(method, 'tag_count', 0))
        self.err_log = []                 # (t, ex, ey, eyaw) every 5 s

    # -- geometry helpers -------------------------------------------------

    def _to_base(self, pts):
        c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
        d = np.asarray(pts, dtype=float).reshape(-1, 2) - self.pose[:2]
        return np.stack([c * d[:, 0] + s * d[:, 1],
                         -s * d[:, 0] + c * d[:, 1]], 1)

    def _from_base(self, x, y):
        c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
        return (self.pose[0] + c * x - s * y, self.pose[1] + s * x + c * y)

    # -- drive and odometry ----------------------------------------------

    def _drive(self, dt):
        p = self.p
        before = self.pose.copy()
        v_cmd = float(np.clip(self.cmd[0], -p.max_linear, p.max_linear))
        w_cmd = float(np.clip(self.cmd[1], -p.max_angular, p.max_angular))
        if self.arm is not None:
            v_cmd = w_cmd = 0.0
        want = np.array([v_cmd - w_cmd * p.track / 2.0,
                         v_cmd + w_cmd * p.track / 2.0])
        self.wheel += (want * self.gain - self.wheel) * min(1.0, dt / p.wheel_tau)
        vl, vr = self.wheel
        v = (vl + vr) / 2.0 * (1.0 - self.long_slip)
        ratio = self.turn_ratio * (1.0 + p.turn_ratio_tick_std
                                   * self.rng.standard_normal())
        w_wheels = (vr - vl) / p.track
        w = w_wheels * ratio + p.yaw_noise_std * self.rng.standard_normal() \
            * (1.0 if (abs(v) > 0.01 or abs(w_wheels) > 0.01) else 0.0)
        # Odometry integrates what the encoders report: the wheel speeds as
        # if there were no turning loss or forward slip.
        enc = self.wheel * self.odom_scale * (
            1.0 + p.odom_noise_std * self.rng.standard_normal(2))
        v_o = (enc[0] + enc[1]) / 2.0
        w_o = (enc[1] - enc[0]) / p.track
        mid = self.odom[2] + w_o * dt / 2.0
        self.odom += np.array([v_o * dt * math.cos(mid),
                               v_o * dt * math.sin(mid), w_o * dt])
        # True motion, blocked by obstacles.
        mid = self.pose[2] + w * dt / 2.0
        new = self.pose + np.array([v * dt * math.cos(mid),
                                    v * dt * math.sin(mid), w * dt])
        if wl.clearance(self.w, new) >= 0.0:
            moved = new
        else:
            # Skid-steer slides along what it touches: push out of contact.
            moved, ok = wl.resolve_contact(self.w, new)
            if not ok:
                moved = self.pose
        step = moved - self.pose
        self.distance += math.hypot(step[0], step[1])
        self.turning += abs(step[2])
        self.pose = moved
        self.pose[2] = wl.wrap(self.pose[2])
        if self.sens is not None:
            self.sens.drive_tick(dt, before, self.pose)

    def _tag_visible(self, base):
        """Tag centres (base_link) inside the floor footprint, 0.05 margin."""
        return visible_mask(floor_to_image(base, self.p.camera), 0.05)

    def _log_pose_error(self, k):
        """R20, LOGGING ONLY: error of the pose the method was given.

        Every 5 s: (t, ex, ey, eyaw) of the estimate (``est_pose`` of the
        method, else the raw wheel odometry) against the true pose in the
        odom frame. Nothing here is visible to the method.
        """
        every = int(round(5.0 / self.p.dt))
        if k % every != 0 or k == 0:
            return
        est = getattr(self.m, 'est_pose', None)
        if est is None:
            est = tuple(self.odom)
        tx, ty = wl.to_odom(self.w, self.pose[0], self.pose[1])
        tyaw = wl.wrap(self.pose[2] - self.w.start[2])
        self.err_log.append((self.t, est[0] - tx, est[1] - ty,
                             wl.wrap(est[2] - tyaw)))

    def _tracking_metrics(self):
        """Pose error columns and the return-to-item error at lags."""
        out = {}
        log = np.array(self.err_log) if self.err_log else np.zeros((0, 4))
        if len(log) == 0:
            nan = float('nan')
            out.update(pose_err_mean_m=nan, pose_err_max_m=nan,
                       pose_err_final_m=nan, yaw_err_mean_deg=nan)
            for lag in RETURN_LAGS:
                out['return_err_%ds_m' % lag] = nan
            return out
        e = np.hypot(log[:, 1], log[:, 2])
        out.update(pose_err_mean_m=float(e.mean()),
                   pose_err_max_m=float(e.max()),
                   pose_err_final_m=float(e[-1]),
                   yaw_err_mean_deg=float(np.degrees(np.abs(log[:, 3])).mean()))
        step = 5.0
        for lag in RETURN_LAGS:
            n = int(round(lag / step))
            if len(log) > n:
                d = np.hypot(log[n:, 1] - log[:-n, 1], log[n:, 2] - log[:-n, 2])
                out['return_err_%ds_m' % lag] = float(d.mean())
            else:
                out['return_err_%ds_m' % lag] = float('nan')
        return out

    def _contact_metrics(self):
        clear = wl.clearance(self.w, self.pose)
        if not (0.0 <= self.pose[0] <= self.w.width
                and 0.0 <= self.pose[1] <= self.w.height):
            self.time_outside += self.p.dt
        self.min_clear = min(self.min_clear, clear)
        touching = clear <= 0.005 and (abs(self.wheel[0]) + abs(self.wheel[1])
                                       > 0.02)
        if touching and not self._in_collision \
                and self.t - self._free_since > 1.0:
            self.collisions += 1
        if touching:
            self._free_since = self.t
        self._in_collision = touching
        near = clear < self.p.near_miss_m
        if near and not self._in_near and not touching:
            self.near_misses += 1
        if clear > self.p.near_miss_m + 0.05:
            self._in_near = False
        elif near:
            self._in_near = True

    # -- sonar -------------------------------------------------------------

    def _fire_sonars(self):
        p = self.p
        while self.sonar_clock <= self.t:
            name = self.order[self.order_i]
            self.order_i = (self.order_i + 1) % len(self.order)
            sx, sy, sh = SONAR_POSE[name]
            ox, oy = self._from_base(sx, sy)
            head = self.pose[2] + sh
            cone = math.radians(p.sonar_cone_deg)
            angles = head + np.array([-cone, -cone / 2, 0.0, cone / 2, cone])
            dist, cosi = self.w.raycast(ox, oy, angles, ul.HC_SR04_MAX_RANGE_M)
            k = int(np.argmin(dist))
            d, cosi_k = float(dist[k]), float(cosi[k])
            if d >= ul.HC_SR04_MAX_RANGE_M:
                reading, echo = ul.HC_SR04_MAX_RANGE_M, p.echo_timeout_s
            else:
                oblique = cosi_k < math.cos(math.radians(p.sonar_oblique_deg))
                miss = self.rng.random() < (p.sonar_oblique_miss_p if oblique
                                            else p.sonar_dropout_p)
                if miss:
                    reading, echo = ul.HC_SR04_MAX_RANGE_M, p.echo_timeout_s
                else:
                    reading = d + p.sonar_noise_m * self.rng.standard_normal() \
                        + p.sonar_noise_rel * d * self.rng.standard_normal()
                    reading = float(np.clip(reading, ul.HC_SR04_MIN_RANGE_M,
                                            ul.HC_SR04_MAX_RANGE_M))
                    echo = min(p.echo_timeout_s,
                               2.0 * reading / ul.SPEED_OF_SOUND_M_S)
            if self.rng.random() < p.sonar_spike_p:
                reading = float(self.rng.uniform(0.2, 3.0))
            self.sonar[name] = self.filters[name].update(reading)
            self.sonar_stamp[name] = self.sonar_clock + echo
            self.sonar_clock += p.settle_gap_s + echo

    # -- camera, detector, coverage ----------------------------------------

    def _detect(self):
        p = self.p
        cam = p.camera
        self.frame += 1
        # Mark coverage.
        near = np.hypot(self.cov_pts[:, 0] - self.pose[0],
                        self.cov_pts[:, 1] - self.pose[1]) < 3.6
        idx = np.nonzero(near & self.cov_free & ~self.cov_seen)[0]
        if len(idx):
            uv = floor_to_image(self._to_base(self.cov_pts[idx]), cam)
            self.cov_seen[idx[visible_mask(uv)]] = True
        # Candidates: remaining items and live phantoms (world frame).
        self.phantoms = [q for q in self.phantoms if q[2] > self.t]
        if self.rng.random() < p.false_pos_per_s / p.detector_rate_hz:
            u, v = self.rng.uniform(0.15, 0.85), self.rng.uniform(0.3, 0.95)
            xy = gp.floor_point_to_base(u, v, cam)
            if xy is not None:
                self.phantoms.append(
                    self._from_base(*xy) + (self.t + p.false_pos_hold_s,))
        cands = [(self.w.items[i, 0], self.w.items[i, 1], True)
                 for i in np.nonzero(self.remaining)[0]]
        cands += [(q[0], q[1], False) for q in self.phantoms]
        best = None
        if cands:
            base = self._to_base(np.array([[c[0], c[1]] for c in cands]))
            uv = floor_to_image(base, cam)
            for k, (c, b, q) in enumerate(zip(cands, base, uv)):
                if not visible_mask(q.reshape(1, 2), 0.02)[0]:
                    continue
                r = math.hypot(b[0], b[1])
                frac = (r - p.detect_full_range) / (
                    p.detect_far_range - p.detect_full_range)
                prob = p.detect_p_near + (p.detect_p_far - p.detect_p_near) \
                    * min(max(frac, 0.0), 1.0)
                if not c[2]:
                    prob = 0.5
                if self.rng.random() > prob:
                    continue
                conf = self.rng.uniform(0.5, 0.95) if c[2] \
                    else self.rng.uniform(0.3, 0.6)
                un = float(np.clip(q[0] + p.pixel_noise
                                   * self.rng.standard_normal(), 0.0, 1.0))
                vn = float(np.clip(q[1] + p.pixel_noise
                                   * self.rng.standard_normal(), 0.0, 1.0))
                if best is None or conf > best[0]:
                    best = (conf, un, vn)
        if best is None:
            target = dl.build_no_target(self.frame)
        else:
            conf, un, vn = best
            wpx, hpx = 640.0, 480.0
            size = 40.0
            target = dl.build_target(
                un * wpx - size / 2, vn * hpx - size, un * wpx + size / 2,
                vn * hpx, wpx, hpx, conf, self.frame, 0.1, camera=cam)
        self.target_queue.append((self.t + p.detector_latency_s, target))

    def _deliver_targets(self):
        while self.target_queue and self.target_queue[0][0] <= self.t:
            _, tgt = self.target_queue.pop(0)
            self.target = tgt if tgt.get('detected') else None
            self.target_stamp = self.t

    # -- arm -----------------------------------------------------------------

    def _start_arm(self, action):
        p = self.p
        if self.arm is not None or action not in ('pick', 'deposit', 'stow'):
            return
        ok = True
        if action == 'pick':
            self.picks_started += 1
            ok = False
            base = self._to_base(self.w.items)
            lo, hi = p.pick_zone
            hit = self.remaining & (base[:, 0] >= lo) & (base[:, 0] <= hi) \
                & (np.abs(base[:, 1]) <= p.pick_lateral)
            if np.any(hit) and self.rng.random() <= p.grasp_success_p:
                ok = True
                self._pick_index = int(np.nonzero(hit)[0][
                    np.argmin(np.hypot(base[hit, 0] - 0.45, base[hit, 1]))])
            if not ok:
                self.false_picks += 1
        dur = {'pick': p.pick_time_s, 'deposit': p.deposit_time_s,
               'stow': p.stow_time_s}[action]
        self.arm = (action, self.t + dur, ok)

    def _log_pick(self, base):
        """R19: true base_link position of the remaining item nearest to
        the pick point (0.48, 0) when a pick finishes (the robot has stood
        still for the whole pick, so wheel coast is over); (nan, nan) if none
        is within 1 m (a pick on a false detection). Logging only: no random
        numbers, nothing the methods see."""
        rem = np.nonzero(self.remaining)[0]
        if len(rem):
            d = np.hypot(base[rem, 0] - 0.48, base[rem, 1])
            k = int(np.argmin(d))
            if d[k] < 1.0:
                self.pick_log.append((float(base[rem[k], 0]),
                                      float(base[rem[k], 1])))
                return
        self.pick_log.append((float('nan'), float('nan')))

    def _finish_arm(self):
        action, end, ok = self.arm
        if self.t < end:
            return
        self.arm = None
        if action == 'pick':
            self._log_pick(self._to_base(self.w.items))
        if action == 'pick' and ok:
            self.remaining[self._pick_index] = False
            self.collected += 1
            self.collect_times.append(self.t)
        self.m.arm_result(ok, self.t, action)

    # -- main loop -----------------------------------------------------------

    def _drawn_map(self, pts):
        """R18 drawn map: True where odom-frame points are inside an
        obstacle or outside a walled arena (exact geometry, no litter)."""
        sx, sy, sth = self.w.start
        c, s = math.cos(sth), math.sin(sth)
        wx = sx + c * pts[:, 0] - s * pts[:, 1]
        wy = sy + s * pts[:, 0] + c * pts[:, 1]
        return self.w.signed_distance(np.stack([wx, wy], 1)) <= 0.02

    def run(self):
        """Run the episode and return the metrics dict."""
        p = self.p
        info = itf.EpisodeInfo(
            search_area=wl.search_area_odom(self.w), duration_s=p.duration_s,
            rate_hz=p.rate_hz, pick_zone=p.pick_zone, camera=p.camera,
            layout=self.w.layout, prior_map=self._drawn_map,
            tags=self.sens.tags_survey if self.sens else None)
        self.m.reset(info, np.random.default_rng(
            [int(self.w.seed), 5, wl.LAYOUTS.index(self.w.layout)]))
        ticks = int(round(p.duration_s / p.dt))
        every_method = max(1, int(round(1.0 / (p.rate_hz * p.dt))))
        every_detect = max(1, int(round(1.0 / (p.detector_rate_hz * p.dt))))
        for k in range(ticks):
            self.t = k * p.dt
            self._fire_sonars()
            if k % every_detect == 0:
                self._detect()
                if self.sens is not None:
                    self.sens.detect_tick(
                        self.t, self.pose, self._to_base, self._tag_visible)
            self._deliver_targets()
            if self.arm is not None:
                self.arm_time += p.dt
                self._finish_arm()
            if k % every_method == 0:
                extras = self.sens.sample(self.t, self.pose) \
                    if self.sens is not None else None
                obs = itf.Observation(
                    t=self.t, odom=tuple(self.odom), sonar=dict(self.sonar),
                    sonar_stamp=dict(self.sonar_stamp), target=self.target,
                    target_stamp=self.target_stamp,
                    arm_busy=self.arm is not None, extras=extras)
                act = self.m.step(obs)
                self._log_pose_error(k)
                self.cmd = (float(act.linear), float(act.angular))
                if not all(math.isfinite(c) for c in self.cmd):
                    self.cmd = (0.0, 0.0)
                if act.arm_action:
                    self._start_arm(act.arm_action)
            self._drive(p.dt)
            self._contact_metrics()
        return self.metrics()

    def metrics(self):
        """Episode metrics (a flat dict of numbers and names)."""
        p = self.p
        # True pose expressed in the odom frame, versus what odometry says.
        tx, ty = wl.to_odom(self.w, self.pose[0], self.pose[1])
        err = math.hypot(tx - self.odom[0], ty - self.odom[1])
        free = int(np.sum(self.cov_free))
        total = len(self.w.items)
        return {
            'layout': self.w.layout, 'litter': self.w.litter,
            'seed': self.w.seed, 'items': total,
            'collected': self.collected,
            'items_per_min': self.collected / (p.duration_s / 60.0),
            'frac_collected': self.collected / total if total else 0.0,
            'first_item_s': self.collect_times[0] if self.collect_times
            else float('nan'),
            'coverage': float(np.sum(self.cov_seen & self.cov_free)) / max(1, free),
            'distance_m': self.distance, 'turning_rad': float(self.turning),
            'collisions': self.collisions, 'near_misses': self.near_misses,
            'min_clearance_m': min(self.min_clear, 9.99),
            'final_pos_error_m': err,
            'time_outside_s': self.time_outside,
            'picks_started': self.picks_started,
            'false_picks': self.false_picks,
            # R19: 'x:y;x:y' true item position in base_link at each pick
            'pick_errors': ';'.join('%.4f:%.4f' % q for q in self.pick_log),
            'arm_busy_frac': self.arm_time / p.duration_s,
            **self._tracking_metrics(),
        }
