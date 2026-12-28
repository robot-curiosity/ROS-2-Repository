"""R19: final-approach steering laws (pure Python, no sim, SIM ONLY use).

Every law answers one question: given the robot pose and where the item is
believed to be (odometry frame), which (linear, angular) twist drives the item
to ``pick_x`` metres ahead of base_link, centred? The laws share the stop rule
and the final sideways correction of dev's blind stretch, so only the way of
getting there differs.

Frames: pose = (x, y, yaw) in the odometry frame, item = (x, y) in the same
frame; base_link is x forward, y left. Metres, radians, seconds.
"""
import math

from dev_snapshot import behavior_logic as bl

LAWS = ('dev', 'turn', 'polar', 'pursuit', 'pid')


def wrap(a):
    """Angle in (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def settle(tx, ty, p):
    """Shared end rule: item within ``tol_x`` of ``pick_x`` ahead, so stop and
    turn in place to remove a sideways error (dev's rule). None if not yet
    there."""
    if tx - p['pick_x'] <= p['tol_x']:
        heading = math.atan2(ty, max(tx, 0.05))
        return 0.0, bl.clamp(heading * p['gain'], p['max_turn'])
    return None


class TurnDrive:
    """Stop, turn until the item is straight ahead, then drive straight."""

    def __init__(self, tol=0.05, resume=0.25):
        self.tol, self.resume = tol, resume
        self.turning = True

    def reset(self):
        """New approach: begin by turning."""
        self.turning = True

    def step(self, pose, item, v_max, p):
        """Return (v, w)."""
        tx, ty = bl.to_base(pose, *item)
        done = settle(tx, ty, p)
        if done:
            return done
        heading = math.atan2(ty, max(tx, 0.05))
        if self.turning and abs(heading) < self.tol:
            self.turning = False
        elif not self.turning and abs(heading) > self.resume:
            self.turning = True
        w = bl.clamp(heading * p['gain'], p['max_turn'])
        if self.turning:
            return 0.0, w
        return min(v_max, tx - p['pick_x']), w


class _Line:
    """Stand-off point and approach direction fixed at the first call."""

    def __init__(self):
        self.theta = None

    def reset(self):
        """New approach."""
        self.theta = None

    def goal(self, pose, item, p):
        """(stand-off x, y, direction): ``pick_x`` short of the item along
        the direction the item had at the first call."""
        if self.theta is None:
            self.theta = math.atan2(item[1] - pose[1], item[0] - pose[0])
        sx = item[0] - p['pick_x'] * math.cos(self.theta)
        sy = item[1] - p['pick_x'] * math.sin(self.theta)
        return sx, sy, self.theta


class Polar(_Line):
    """Polar-coordinate controller (Aicardi) to the stand-off pose.

    rho = distance to the stand-off point, alpha = bearing of that point in
    the robot frame, beta = remaining heading error to the approach
    direction. v = k_rho rho cos(alpha) (no reversing), w = k_alpha alpha +
    k_beta beta.
    """

    def __init__(self, k_alpha=1.5, k_rho=0.8, k_beta=-0.4):
        super().__init__()
        self.ka, self.kr, self.kb = k_alpha, k_rho, k_beta

    def step(self, pose, item, v_max, p):
        """Return (v, w)."""
        tx, ty = bl.to_base(pose, *item)
        done = settle(tx, ty, p)
        if done:
            return done
        sx, sy, theta = self.goal(pose, item, p)
        rho = math.hypot(sx - pose[0], sy - pose[1])
        alpha = wrap(math.atan2(sy - pose[1], sx - pose[0]) - pose[2])
        beta = wrap(theta - pose[2] - alpha)
        if rho < 0.02:
            alpha = 0.0         # at the point: only the heading is left
        v = min(v_max, self.kr * rho) * max(0.0, math.cos(alpha))
        v = min(v, max(0.0, tx - p['pick_x']))
        w = bl.clamp(self.ka * alpha + self.kb * beta, p['max_turn'])
        return v, w


class Pursuit(_Line):
    """Pure pursuit along the line that ends at the stand-off point.

    The look-ahead point is ``ld`` ahead of the robot's projection on the
    line (never past the stand-off point); curvature 2 y / L^2. Turns in
    place when the look-ahead point is behind or far to the side, because
    pure pursuit has no answer for that.
    """

    def __init__(self, ld=0.3, k_rho=0.8):
        super().__init__()
        self.ld, self.kr = ld, k_rho

    def step(self, pose, item, v_max, p):
        """Return (v, w)."""
        tx, ty = bl.to_base(pose, *item)
        done = settle(tx, ty, p)
        if done:
            return done
        sx, sy, theta = self.goal(pose, item, p)
        ux, uy = math.cos(theta), math.sin(theta)
        # robot relative to the stand-off point; du < 0 while still behind it
        dx, dy = pose[0] - sx, pose[1] - sy
        du = dx * ux + dy * uy
        foot = (sx + du * ux, sy + du * uy)          # nearest point on line
        step = min(self.ld, max(-du, 0.0))           # never past the point
        lx, ly = foot[0] + step * ux, foot[1] + step * uy
        bx, by = bl.to_base(pose, lx, ly)
        alpha = math.atan2(by, bx)
        if bx < 0.02 or abs(alpha) > 1.0:
            return 0.0, bl.clamp(alpha * p['gain'], p['max_turn'])
        dist2 = bx * bx + by * by
        v = min(v_max, self.kr * math.hypot(sx - pose[0], sy - pose[1]))
        v = min(v, max(0.0, tx - p['pick_x']))
        w = bl.clamp(v * 2.0 * by / dist2, p['max_turn'])
        return v, w


class VisualPid:
    """Steer from the detector's normalized horizontal error with a PID.

    The error updates only when a new detector message arrives (5 Hz); the
    derivative is taken between messages and held. Used in APPROACH only.
    """

    def __init__(self, kp=2.0, ki=0.2, kd=0.3, i_max=0.3):
        self.kp, self.ki, self.kd, self.i_max = kp, ki, kd, i_max
        self.reset()

    def reset(self):
        """New approach."""
        self.stamp = None
        self.err = 0.0
        self.integral = 0.0
        self.deriv = 0.0

    def update(self, err, stamp):
        """A new detector message with horizontal error ``err``."""
        if self.stamp is not None and stamp > self.stamp:
            dt = stamp - self.stamp
            self.integral = bl.clamp(self.integral + err * dt, self.i_max)
            self.deriv = (err - self.err) / dt
        self.err, self.stamp = err, stamp

    def step(self, v_max, p):
        """Return (v, w) from the last error."""
        e = self.err
        w = -(self.kp * e + self.ki * self.integral + self.kd * self.deriv)
        w = bl.clamp(w, p['max_turn'])
        align = max(0.0, 1.0 - abs(e) / 0.5)
        return v_max * align, w


def make_law(name, **o):
    """Law object for ``name`` ('dev' = dev's own steering, returns None)."""
    if name == 'dev':
        return None
    if name == 'turn':
        return TurnDrive(tol=o.get('tol', 0.05))
    if name == 'polar':
        return Polar(k_alpha=o.get('ka', 1.5))
    if name == 'pursuit':
        return Pursuit(ld=o.get('ld', 0.3))
    if name == 'pid':
        return VisualPid(kd=o.get('kd', 0.3))
    raise ValueError('unknown approach law %r' % name)
