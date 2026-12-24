"""Floor visibility and blind-drive error for a fixed camera (no ROS, numpy only).

Frame: base_link, x forward, y left, metres. The camera model is the one in
``dev_snapshot.ground_projection`` (pinhole, pitched down, no roll or yaw).
``visible`` is the vectorized twin of ``dev_snapshot.camera_footprint``; the
tests check them against each other.
"""
from dataclasses import dataclass, replace
from math import radians, tan

import numpy as np

PICK_ZONE_X = (0.35, 0.56)       # STATE.md, not measured
# The item counts as seen only if its image point is this far inside the
# image. Bottom: dev's blind_trigger_floor_y 0.90 (the blind stretch starts
# there). Sides and top: assumption, the detector box must fit in the image.
MARGIN_BOTTOM = 0.10
MARGIN_OTHER = 0.05


@dataclass(frozen=True)
class Mount:
    """A fixed camera. Angles in degrees; hfov/vfov are for the image as mounted."""

    name: str
    x: float = 0.248            # from CAD V16-18 per STATE.md, not measured
    y: float = -0.1575
    height: float = 0.627         # docs/ROBOT_GEOMETRY.md (v1 used 0.642)
    pitch_deg: float = 35.0
    hfov_deg: float = 66.0      # Camera Module 3 standard, landscape
    vfov_deg: float = 41.0

    def portrait(self):
        """Same camera turned 90 degrees: the 66 degree side becomes vertical."""
        return replace(self, name=self.name + ' portrait',
                       hfov_deg=self.vfov_deg, vfov_deg=self.hfov_deg)


CURRENT = Mount('current')


def to_image(pts, m):
    """Normalized image (u, v) of floor points (N, 2); NaN behind the camera."""
    pts = np.asarray(pts, dtype=float).reshape(-1, 2)
    p = radians(m.pitch_deg)
    forward = pts[:, 0] - m.x
    right = m.y - pts[:, 1]
    down = m.height
    along = forward * np.cos(p) + down * np.sin(p)
    perp = -forward * np.sin(p) + down * np.cos(p)
    ok = along > 1e-9
    safe = np.where(ok, along, 1.0)
    u = 0.5 + (right / safe) / (2.0 * tan(radians(m.hfov_deg) / 2.0))
    v = 0.5 + (perp / safe) / (2.0 * tan(radians(m.vfov_deg) / 2.0))
    return np.stack([np.where(ok, u, np.nan), np.where(ok, v, np.nan)], 1)


def visible(pts, m, margin_bottom=MARGIN_BOTTOM, margin_other=MARGIN_OTHER):
    """Boolean mask: the floor point is inside the image by the given margins."""
    uv = to_image(pts, m)
    u, v = uv[:, 0], uv[:, 1]
    with np.errstate(invalid='ignore'):
        return ((u >= margin_other) & (u <= 1 - margin_other)
                & (v >= margin_other) & (v <= 1 - margin_bottom))


def visible_x_range(m, y=0.0, margin_bottom=MARGIN_BOTTOM,
                    margin_other=MARGIN_OTHER, x_max=8.0, step=0.005):
    """(near_x, far_x) of the visible floor along the line at lateral offset y.

    far_x is ``inf`` when the floor is visible out to ``x_max``. Returns
    (None, None) if no point on the line is visible.
    """
    xs = np.arange(0.0, x_max + step, step)
    ok = visible(np.stack([xs, np.full_like(xs, y)], 1), m,
                 margin_bottom, margin_other)
    if not ok.any():
        return None, None
    idx = np.flatnonzero(ok)
    far = float(xs[idx[-1]])
    return float(xs[idx[0]]), (float('inf') if far >= x_max - step else far)


def zone_grid(half_width=0.10, zone=PICK_ZONE_X, step=0.01):
    """Grid of floor points over the pick zone, |y| <= half_width."""
    xs = np.arange(zone[0], zone[1] + 1e-9, step)
    ys = np.arange(-half_width, half_width + 1e-9, step)
    gx, gy = np.meshgrid(xs, ys)
    return np.stack([gx.ravel(), gy.ravel()], 1)


def zone_fraction(m, half_width=0.10, **kw):
    """Fraction of the pick zone (|y| <= half_width) that is visible."""
    return float(visible(zone_grid(half_width), m, **kw).mean())


def with_pitch(m, pitch_deg):
    return replace(m, pitch_deg=float(pitch_deg))


def full_zone_pitches(m, half_width=0.10, lo=10.0, hi=85.0, step=0.5, **kw):
    """(min_pitch, max_pitch) in degrees at which the whole zone is visible.

    None when no pitch in lo..hi shows the whole zone. The smallest pitch gives
    the farthest far edge, so it is the one to prefer.
    """
    good = [p for p in np.arange(lo, hi + 1e-9, step)
            if zone_fraction(with_pitch(m, p), half_width, **kw) >= 1.0]
    return (float(good[0]), float(good[-1])) if good else None


def ground_width(m, x, margin_other=MARGIN_OTHER):
    """Width (m) of the visible floor band at distance x ahead of base_link."""
    ys = np.arange(-3.0, 3.0, 0.005)
    ok = visible(np.stack([np.full_like(ys, x), ys], 1), m, 0.0, margin_other)
    return float(ok.sum() * 0.005)


def pixel_noise_to_floor(m, x, y, sigma_u=0.005, sigma_v=0.005):
    """(sigma_x, sigma_y) in metres of the floor position of a detection at
    (x, y) for a detector centre error of sigma_u, sigma_v (normalized image
    units, 0.005 = 2.4 px of 480; assumption). Finite differences."""
    def floor(u, v):
        # invert to_image by search along x then y (monotonic near the point)
        from dev_snapshot import ground_projection as gp
        cam = gp.CameraModel(m.x, m.y, m.height, radians(m.pitch_deg),
                             radians(m.hfov_deg), radians(m.vfov_deg))
        r = gp.floor_point_to_base(u, v, cam)
        return np.array(r)
    u0, v0 = to_image(np.array([[x, y]]), m)[0]
    base = floor(u0, v0)
    dx = floor(u0, v0 + sigma_v) - base
    dy = floor(u0 + sigma_u, v0) - base
    return float(np.hypot(*dx)), float(np.hypot(*dy))


@dataclass(frozen=True)
class OdomError:
    """Error of the blind stretch. Scale error is a fraction of distance,
    drift is the standard deviation of the curvature in deg per metre."""

    name: str
    scale_bias: float
    scale_std: float
    drift_deg_per_m: float


ODOM_LEVELS = (
    OdomError('perfect', 0.0, 0.0, 0.0),
    OdomError('good', 0.0, 0.01, 1.0),
    OdomError('nav_bench', 0.025, 0.014, 2.7),   # measured in nav_bench v1, see README
    OdomError('poor', 0.05, 0.03, 5.0),
    OdomError('bad', 0.10, 0.05, 8.0),
)


def blind_error(m, odom, y_item=0.0, x_target=0.40, n=20000, seed=12345,
                bearing_std_deg=1.0, sigma_pix=0.005, **vis_kw):
    """Monte Carlo of where the item ends up relative to the gripper target.

    The robot sees the item until it passes the near edge of the visible
    floor, then drives straight ``d`` metres blind so that the item (believed
    at x_loss) reaches ``x_target``. If the item is visible at ``x_target``
    already, d = 0 and only the detection error remains.

    Returns a dict with ``blind_m``, ``x_loss`` and radial error statistics (m).
    ``x_loss`` is None when the item is never visible at lateral offset y_item.
    """
    near, _far = visible_x_range(m, y_item, **vis_kw)
    if near is None:
        return {'x_loss': None, 'blind_m': None}
    x_loss = max(near, x_target)
    d = x_loss - x_target
    sx, sy = pixel_noise_to_floor(m, x_loss, y_item, sigma_pix, sigma_pix)
    rng = np.random.default_rng(seed)
    along = sx * rng.standard_normal(n)          # range error of the detection
    lat = sy * rng.standard_normal(n)            # sideways error of the detection
    if d > 0:
        scale = odom.scale_bias + odom.scale_std * rng.standard_normal(n)
        theta0 = np.radians(bearing_std_deg) * rng.standard_normal(n)
        kappa = np.radians(odom.drift_deg_per_m) * rng.standard_normal(n)
        along = along + d * scale
        lat = lat + d * theta0 + kappa * d * d / 2.0
    err = np.hypot(along, lat)
    return {'x_loss': float(x_loss), 'blind_m': float(d),
            'median_cm': float(np.median(err) * 100),
            'p90_cm': float(np.percentile(err, 90) * 100),
            'p_le_1cm': float((err <= 0.01).mean()),
            'p_le_2cm': float((err <= 0.02).mean()),
            'p_le_3cm': float((err <= 0.03).mean())}
