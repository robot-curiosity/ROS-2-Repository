"""The factors of the R23 study and how a unit-cube point sets the sim.

Every range is a design question ("what if the robot had ..."), not a
measurement. The nominal column is what nav_bench v2 and dev use today.
SIM ONLY.
"""
import math
from dataclasses import dataclass

# name, low, high, nominal, unit, what it changes
FACTORS = (
    ('cam_pitch', 25.0, 60.0, 35.0, 'deg', 'camera pitch down from horizontal (true and assumed)'),
    ('cam_height', 0.40, 0.90, 0.627, 'm', 'camera height above the ground'),
    ('cam_vfov', 30.0, 60.0, 41.0, 'deg', 'vertical field of view (hfov keeps the 66:41 ratio)'),
    ('detect_p', 0.60, 0.99, 0.90, '-', 'detection probability up to 1.5 m (far value scales with it)'),
    ('detect_hz', 1.0, 15.0, 5.0, 'Hz', 'detector rate'),
    ('speed', 0.5, 1.5, 1.0, 'x', 'scale on approach, blind and reverse speeds'),
    ('slip', 0.0, 1.0, 0.5, '-', 'skid-steer slip: 0 none, 1 heavy (turn ratio 1.0 to 0.7, forward loss 0 to 4 percent)'),
    ('odom_err', 0.0, 3.0, 1.0, 'x', 'odometry scale and noise error, times nominal'),
    ('sonars', 2.0, 8.0, 8.0, 'count', 'sonars fitted (dropped in order rear_2, left_2, right_2, rear_1, left_1, right_1)'),
    ('sonar_gap', 0.03, 0.30, 0.06, 's', 'sonar settle gap between pings (delay)'),
    ('zone_scale', 0.4, 1.6, 1.0, 'x', 'size of the arm pick zone, depth and width together'),
    ('grasp_p', 0.40, 1.00, 1.00, '-', 'grasp success probability (STAND-IN for grasp position error and gripper torque)'),
    ('pick_time', 4.0, 16.0, 8.0, 's', 'time one pick takes'),
)
NAMES = tuple(f[0] for f in FACTORS)
K = len(FACTORS)
DROP_ORDER = ('rear_2', 'left_2', 'right_2', 'rear_1', 'left_1', 'right_1')

# (layout, litter): six of the twelve nav_bench scenarios, fixed.
CONDITIONS = (
    ('open_yard', 'sparse'), ('open_yard', 'clustered'),
    ('yard_obstacles', 'dense'), ('walls_corners', 'sparse'),
    ('walls_corners', 'dense'), ('corridor', 'clustered'),
)
SEED = 1000      # TUNE seed; the same world for every design point


@dataclass
class Setting:
    """Everything one design point changes."""

    values: dict
    sim: dict            # SimParams field overrides (camera handled apart)
    behavior: dict       # DevBaseline parameter overrides
    camera: dict         # CameraModel field overrides
    disabled_sonars: tuple


def to_values(u):
    """Unit-cube vector -> {name: real value} (sonars rounded)."""
    out = {}
    for x, (name, lo, hi, *_rest) in zip(u, FACTORS):
        v = lo + min(max(float(x), 0.0), 1.0) * (hi - lo)
        out[name] = float(round(v)) if name == 'sonars' else v
    return out


def nominal_unit():
    """The unit-cube point of the nominal design."""
    return [(f[3] - f[1]) / (f[2] - f[1]) for f in FACTORS]


def setting_for(values):
    """Map real factor values to simulator and behavior overrides."""
    v = values
    n_off = 8 - int(v['sonars'])
    sim = {
        'detect_p_near': v['detect_p'],
        'detect_p_far': v['detect_p'] * 0.35 / 0.90,
        'detector_rate_hz': v['detect_hz'],
        'turn_ratio_mean': 1.0 - 0.30 * v['slip'],
        'long_slip_mean': 0.04 * v['slip'],
        'odom_scale_std': 0.01 * v['odom_err'],
        'odom_noise_std': 0.01 * v['odom_err'],
        'settle_gap_s': v['sonar_gap'],
        'pick_zone': (0.455 - 0.105 * v['zone_scale'],
                      0.455 + 0.105 * v['zone_scale']),
        'pick_lateral': 0.10 * v['zone_scale'],
        'grasp_success_p': v['grasp_p'],
        'pick_time_s': v['pick_time'],
    }
    behavior = {
        'approach_speed': 0.2 * v['speed'],
        'blind_speed': 0.12 * v['speed'],
        'recover_backup_speed': 0.1 * v['speed'],
    }
    camera = {
        'pitch_rad': math.radians(v['cam_pitch']),
        'height': v['cam_height'],
        'vfov_rad': math.radians(v['cam_vfov']),
        'hfov_rad': math.radians(v['cam_vfov'] * 66.0 / 41.0),
    }
    return Setting(dict(v), sim, behavior, camera,
                   DROP_ORDER[:n_off] if n_off > 0 else ())
