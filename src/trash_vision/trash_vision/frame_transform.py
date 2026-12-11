"""Camera-frame floor points to the ARM BASE frame (pure Python, no ROS).

Used by the standalone arm and camera rig (``rig.launch.py``, ``rig_pick``),
where the camera pose is measured relative to the arm base instead of
base_link. The image-to-floor maths is ``ground_projection.py`` (ported from
REPO-REVIEW.md on docs/consolidated-state); this module only adds the
camera-to-arm-base step.

Frames (all metres, right-handed, z up, angles CCW positive):
- camera ground frame: origin on the floor directly below the camera, x along
  the camera's viewing direction projected onto the floor, y to its left.
- arm base frame (``arm_base_link`` in arm_kinematics.py): origin at the arm
  base, x forward, y left. The litter lies on a surface ``arm_base_height``
  below the arm base origin (0 when the arm stands on the same table).

The camera has a pitch (down from horizontal) and an optional yaw (CCW from
the arm's x axis); roll is assumed 0. The shipped rig launch uses yaw 0
because the detector's ground projection has no yaw.
"""
from dataclasses import dataclass
from math import cos, isfinite, radians, sin

from trash_vision import ground_projection as gp


@dataclass(frozen=True)
class RigCamera:
    """Camera pose relative to the arm base. TODO: Bryan to measure."""

    x: float = 0.0          # m ahead of the arm base
    y: float = 0.0          # m left of the arm base
    height: float = 0.0     # m above the surface the litter lies on
    pitch_deg: float = 0.0  # down from horizontal
    yaw_deg: float = 0.0    # CCW from the arm base x axis
    hfov_deg: float = 66.0  # same camera as the robot (STATE.md, not measured)
    vfov_deg: float = 41.0  # Camera Module 3 guess (see ground_projection.py)


def image_to_camera_ground(u, v, cam):
    """Normalized image floor point -> (x, y) in the camera ground frame.

    Returns None at or above the horizon or for an invalid camera.
    """
    model = gp.camera_from_degrees(0.0, 0.0, cam.height, cam.pitch_deg,
                                   cam.hfov_deg, cam.vfov_deg)
    return gp.floor_point_to_base(u, v, model)


def camera_ground_to_arm_base(point, cam):
    """(x, y) in the camera ground frame -> (x, y) in the arm base frame."""
    if point is None:
        return None
    px, py = float(point[0]), float(point[1])
    yaw = radians(cam.yaw_deg)
    c, s = cos(yaw), sin(yaw)
    x = cam.x + c * px - s * py
    y = cam.y + s * px + c * py
    if not (isfinite(x) and isfinite(y)):
        return None
    return x, y


def arm_base_to_camera_ground(point, cam):
    """Inverse of camera_ground_to_arm_base."""
    if point is None:
        return None
    dx, dy = float(point[0]) - cam.x, float(point[1]) - cam.y
    yaw = radians(cam.yaw_deg)
    c, s = cos(yaw), sin(yaw)
    return c * dx + s * dy, -s * dx + c * dy


def image_to_arm_base(u, v, cam):
    """Normalized image floor point -> (x, y) in the arm base frame."""
    return camera_ground_to_arm_base(image_to_camera_ground(u, v, cam), cam)


def floor_z(arm_base_height):
    """z of the litter surface in the arm base frame (negative if below)."""
    return -float(arm_base_height)
