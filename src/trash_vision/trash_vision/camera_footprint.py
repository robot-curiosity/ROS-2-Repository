"""Where the camera can see the floor (pure Python, no ROS).

The camera is mounted high and pitched down, so the nearest floor point it
can see is some way ahead of the robot. If that point is farther than the
arm's pick zone, a can in the pick zone is invisible (the "blind gap",
TODO item 54). These helpers compute the visible floor range from the camera
parameters so the sim, hardware_check and preflight can show it.

Frame: base_link, x forward, y left, metres. Same camera model and axes as
``ground_projection``.
"""
from math import cos, isfinite, sin, tan

from trash_vision import ground_projection as gp


def floor_point_to_image(x, y, cam=None):
    """Inverse of ``ground_projection.floor_point_to_base``.

    Returns the normalized image point (u, v) of the floor point (x, y) in
    base_link, or None if it is behind the camera or not finite. The result
    may lie outside 0..1 (not in view); see ``floor_point_visible``.
    """
    cam = cam or gp.CameraModel()
    if not (isfinite(x) and isfinite(y)) or cam.height <= 0.0:
        return None
    forward = x - cam.x
    right = cam.y - y            # camera frame: right = -left
    down = cam.height
    along = forward * cos(cam.pitch_rad) + down * sin(cam.pitch_rad)
    perp = -forward * sin(cam.pitch_rad) + down * cos(cam.pitch_rad)
    if along <= 1e-9:
        return None
    u = 0.5 + (right / along) / (2.0 * tan(cam.hfov_rad / 2.0))
    v = 0.5 + (perp / along) / (2.0 * tan(cam.vfov_rad / 2.0))
    return u, v


def floor_point_visible(x, y, cam=None):
    """True if the floor point (x, y) in base_link is inside the image."""
    uv = floor_point_to_image(x, y, cam)
    return uv is not None and 0.0 <= uv[0] <= 1.0 and 0.0 <= uv[1] <= 1.0


def visible_floor_range(cam=None):
    """(near_x, far_x) in metres ahead of base_link, on the image centre line.

    near_x is where the bottom image edge meets the floor (None if it never
    does). far_x is where the top edge meets the floor, or None when the top
    edge is at or above the horizon (the floor is visible out to infinity).
    """
    cam = cam or gp.CameraModel()
    near = gp.floor_point_to_base(0.5, 1.0, cam)
    far = gp.floor_point_to_base(0.5, 0.0, cam)
    return (None if near is None else near[0],
            None if far is None else far[0])


def blind_gap(cam, zone_min_x, zone_max_x):
    """How the visible floor relates to the pick zone.

    Returns (overlap, message). overlap is False when no part of the pick
    zone [zone_min_x, zone_max_x] is visible on the centre line.
    """
    near, far = visible_floor_range(cam)
    if near is None:
        return False, 'camera never sees the floor (check pitch and height)'
    far_text = 'infinity' if far is None else '%.2f m' % far
    seen = 'visible floor %.2f m to %s ahead of base_link' % (near, far_text)
    zone = 'pick zone %.2f-%.2f m' % (zone_min_x, zone_max_x)
    if near > zone_max_x:
        return False, ('%s, %s: the pick zone is %.2f m too close to be seen '
                       '(blind gap)' % (seen, zone, near - zone_max_x))
    if far is not None and far < zone_min_x:
        return False, '%s, %s: pick zone is past the far edge' % (seen, zone)
    return True, '%s, %s: overlap' % (seen, zone)
