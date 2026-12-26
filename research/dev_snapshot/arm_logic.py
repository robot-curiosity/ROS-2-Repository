"""Pure-Python helpers for the SO101 arm node (no ROS or LeRobot needed)."""
from dataclasses import dataclass
import json
import math

from dev_snapshot import arm_kinematics as ak

JOINT_NAMES = [
    'shoulder_pan', 'shoulder_lift', 'elbow_flex',
    'wrist_flex', 'wrist_roll', 'gripper',
]

# Placeholder poses in the units of the backend (degrees if use_degrees).
# TODO: Bryan to calibrate these on the real arm.
DEFAULT_POSES = {
    'stow': [0.0, -90.0, 90.0, 60.0, 0.0, 0.0],
    'pre_grasp': [0.0, -30.0, 60.0, 30.0, 0.0, 50.0],
    'grasp': [0.0, 0.0, 45.0, 20.0, 0.0, 50.0],
    'lift': [0.0, -40.0, 60.0, 30.0, 0.0, 0.0],
# Taught by hand by Bryan on the real arm (Aug 4, 2026, repo arm-sim, poses
    # "mid" and "drop"): in front and up, then over its head to about 25 cm
    # behind the base. The arm was calibrated again since, so expect a few
    # degrees of difference until they are taught again.
    'carry': [-6.3, -40.3, 45.6, 5.1, 7.3, 0.0],
    'deposit': [-16.0, -78.5, -78.4, -75.0, 7.4, 98.3],
    # Raised waypoint used when leaving or returning to stow (see
    # arm_safety.route_via_hover); its pan and gripper values are ignored.
    # TODO: Bryan to set it clear of the bag hoop and camera mast.
    'hover': [0.0, -90.0, 45.0, 60.0, 0.0, 0.0],
}

# Sequences of (pose name, gripper override or None).
SEQUENCES = {
    # Open the jaws while still high up, not on the way down to the item.
    'pick': [('hover', 'open'), ('pre_grasp', 'open'), ('grasp', 'open'),
             ('grasp', 'close'),
             ('lift', 'close'), ('carry', 'close')],
    # Never fold to stow while holding something: that knocks it loose.
    'deposit': [('deposit', 'close'), ('deposit', 'open'),
                ('carry', 'close'), ('stow', 'close')],
    'stow': [('stow', None)],
    # arm_touch_test (item 47): hover at pre_grasp above the current target
    # (IK, like pick) and stay there; call stow afterwards.
    'touch': [('pre_grasp', None)],
}

# Sequences whose poses are planned from the current /vision/target.
TARGET_SEQUENCES = ('pick', 'touch')


def clamp(value, low, high):
    """Clamp value to [low, high]."""
    return max(low, min(high, value))


def clamp_pose(pose, limits):
    """Clamp each joint to its (low, high) limit.

    Raises ValueError for a non-finite value (``min``/``max`` would turn
    NaN into the upper limit and drive that joint there).
    """
    if not all(math.isfinite(p) for p in pose):
        raise ValueError('pose has a non-finite value: %r' % (list(pose),))
    return [clamp(p, lo, hi) for p, (lo, hi) in zip(pose, limits)]


def parse_target_xy(text):
    """Return (base_x, base_y) from /vision/target JSON text, or None.

    None for bad JSON, a non-object, a missing or null coordinate, or a
    non-finite or non-numeric value (a bad message must not crash the node).
    """
    try:
        data = json.loads(text)
    except (TypeError, ValueError):
        return None
    if not isinstance(data, dict):
        return None
    try:
        x, y = data['base_x'], data['base_y']
        if isinstance(x, bool) or isinstance(y, bool):
            return None
        x, y = float(x), float(y)
    except (KeyError, TypeError, ValueError):
        return None
    if not (math.isfinite(x) and math.isfinite(y)):
        return None
    return x, y


def choose_pick_target(vision_xy, vision_age, stored_xy, stored_age,
                       max_age):
    """Pick the (base_x, base_y) the arm plans from: (xy, age, source).

    A stored position from the behavior node's blind approach (topic
    ``arm/pick_target``, item 54) wins while it is at most max_age seconds
    old, because the detector cannot see the pick zone. Otherwise the latest
    /vision/target is used. xy is None when there is neither.
    """
    if stored_xy is not None and stored_age <= max_age:
        return stored_xy, stored_age, 'stored'
    if vision_xy is not None:
        return vision_xy, vision_age, 'vision'
    return None, 0.0, 'none'


def validate_pose(pose, n=len(JOINT_NAMES)):
    """Return an error string for a bad pose, or None if it is fine."""
    if len(pose) != n:
        return 'pose needs %d values, got %d' % (n, len(pose))
    return None


def build_poses(overrides):
    """Merge flat parameter overrides ({name: list}) over the defaults.

    Returns (poses, problems). Invalid overrides are ignored and reported.
    """
    poses = {k: list(v) for k, v in DEFAULT_POSES.items()}
    problems = []
    for name, value in overrides.items():
        if name not in poses:
            problems.append("unknown pose '%s'" % name)
            continue
        value = list(value)
        err = validate_pose(value)
        if err:
            problems.append("pose '%s': %s" % (name, err))
            continue
        poses[name] = value
    return poses, problems


def interpolate(start, end, max_step):
    """Yield intermediate poses so no joint moves more than max_step per step.

    The last yielded pose is always `end`.
    """
    if max_step <= 0:
        yield list(end)
        return
    biggest = max(abs(e - s) for s, e in zip(start, end))
    steps = max(1, int(-(-biggest // max_step)))
    for i in range(1, steps + 1):
        f = i / steps
        yield [s + (e - s) * f for s, e in zip(start, end)]


def plan_sequence(name, poses, gripper_open, gripper_closed):
    """Return the list of target poses for a named sequence.

    Raises KeyError for an unknown sequence.
    """
    targets = []
    for pose_name, grip in SEQUENCES[name]:
        pose = list(poses[pose_name])
        if grip == 'open':
            pose[-1] = gripper_open
        elif grip == 'close':
            pose[-1] = gripper_closed
        targets.append(pose)
    return targets


def grasp_held(gripper_pos, gripper_closed, min_gap):
    """Return True if the gripper stopped open by at least min_gap (holding item)."""
    return gripper_pos - gripper_closed >= min_gap


@dataclass(frozen=True)
class PickConfig:
    """Geometry and joint mapping for IK pick waypoints.

    Defaults are placeholders: TODO: Bryan to fill in / measure. Values are
    from docs/ROBOT_GEOMETRY.md (from CAD, not measured): arm base 0.267 m
    ahead of base_link (base_link is at axle height), shelf top 0.2005 m
    above the floor (90 mm wheels). The far zone limit is the STATE.md pick
    zone; the near limit is raised to 0.36 m (shelf front edge 0.3245 m, if
    the shelf is centred on the arm base, plus a 33 mm can radius).
    """

    mount_x: float = 0.267     # arm base ahead of base_link (m), CAD, not measured
    mount_y: float = 0.0       # arm base left of base_link (m) TODO: Bryan
    mount_height: float = 0.2005   # arm base above floor (m), CAD, not measured
    grasp_height: float = 0.012    # gripper tip height at grasp (m)
    # The tip is on the FIXED jaw. It goes down this far on the arm's side of
    # the object, so the object ends up between the jaws, not under the tip.
    jaw_offset: float = 0.05
    clearance: float = 0.10    # lift above the grasp point for pre-grasp (m)
    zone_min_x: float = 0.36   # pick zone ahead of base_link (m), see docstring
    zone_max_x: float = 0.56
    zone_max_abs_y: float = 0.30   # sideways limit (m) TODO: Bryan
    approach_deg: tuple = (-90.0, -75.0, -60.0)  # steepest first
    use_degrees: bool = True
    # Model radians -> backend units: value = sign * model + offset.
    # TODO: Bryan to calibrate against the real arm (LeRobot calibration).
    joint_sign: tuple = (1.0, 1.0, 1.0, 1.0)
    joint_offset: tuple = (0.0, 0.0, 0.0, 0.0)
    gripper_open: float = 100.0


def _to_backend(rad, sign, offset, use_degrees):
    value = math.degrees(rad) if use_degrees else rad
    return sign * value + offset


def _pose(sol, cfg, gripper):
    joints = (sol.shoulder_pan, sol.shoulder_lift, sol.elbow_flex,
              sol.wrist_flex)
    out = [_to_backend(j, cfg.joint_sign[i], cfg.joint_offset[i],
                       cfg.use_degrees) for i, j in enumerate(joints)]
    return out + [0.0, gripper]


def plan_pick_poses(base_x, base_y, cfg=None):
    """IK pick waypoints for a floor target at (base_x, base_y) in base_link.

    Returns (poses, reason). poses is {"pre_grasp", "grasp", "lift"} (6-value
    poses in backend units) or None, with reason saying why (outside the
    pick zone, or unreachable by the arm). Never clamps or guesses.
    """
    cfg = PickConfig() if cfg is None else cfg
    if not (cfg.zone_min_x <= base_x <= cfg.zone_max_x):
        return None, 'outside pick zone (x %.2f m)' % base_x
    if abs(base_y) > cfg.zone_max_abs_y:
        return None, 'outside pick zone (y %.2f m)' % base_y
    dx = base_x - cfg.mount_x
    dy = base_y - cfg.mount_y
    pan_x = ak.SO101.axis_xy[0]
    far = math.hypot(dx - pan_x, dy)
    if far <= cfg.jaw_offset:
        return None, 'target too close to the arm'
    scale = (far - cfg.jaw_offset) / far
    dx, dy = pan_x + (dx - pan_x) * scale, dy * scale
    z_grasp = cfg.grasp_height - cfg.mount_height
    grasp = (dx, dy, z_grasp)
    above = (dx, dy, z_grasp + cfg.clearance)
    for deg in cfg.approach_deg:
        angle = math.radians(deg)
        s_grasp = ak.solve(ak.SO101, grasp, angle)
        s_above = ak.solve(ak.SO101, above, angle)
        if s_grasp is None or s_above is None:
            continue
        return {
            'pre_grasp': _pose(s_above, cfg, cfg.gripper_open),
            'grasp': _pose(s_grasp, cfg, cfg.gripper_open),
            'lift': _pose(s_above, cfg, 0.0),
        }, 'ok'
    return None, 'target not reachable by the arm'
