"""Fast checks of the R3 camera geometry (well under a second each)."""
import math

import numpy as np

from camera_gap import geometry as g
from dev_snapshot import camera_footprint as cf
from dev_snapshot import ground_projection as gp


def cam_of(m):
    return gp.CameraModel(m.x, m.y, m.height, math.radians(m.pitch_deg),
                          math.radians(m.hfov_deg), math.radians(m.vfov_deg))


def test_to_image_matches_dev_footprint():
    pts = np.array([[0.4, 0.0], [0.7, -0.1], [1.5, 0.3], [2.5, -0.5]])
    uv = g.to_image(pts, g.CURRENT)
    for (x, y), (u, v) in zip(pts, uv):
        ref = cf.floor_point_to_image(x, y, cam_of(g.CURRENT))
        assert abs(ref[0] - u) < 1e-9 and abs(ref[1] - v) < 1e-9


def test_current_mount_cannot_see_pick_zone():
    near, far = g.visible_x_range(g.CURRENT, 0.0, 0.0, 0.0)
    ref_near, ref_far = cf.visible_floor_range(cam_of(g.CURRENT))
    assert abs(near - ref_near) < 0.15      # centre line is at y -0.1575, not 0
    assert near > g.PICK_ZONE_X[1]
    assert g.zone_fraction(g.CURRENT) == 0.0


def test_steeper_pitch_moves_near_edge_closer():
    n35 = g.visible_x_range(g.with_pitch(g.CURRENT, 35))[0]
    n55 = g.visible_x_range(g.with_pitch(g.CURRENT, 55))[0]
    assert n55 < n35


def test_portrait_swaps_fov():
    p = g.CURRENT.portrait()
    assert (p.hfov_deg, p.vfov_deg) == (41.0, 66.0)


def test_full_zone_pitch_interval_is_consistent():
    r = g.full_zone_pitches(g.CURRENT)
    assert r is not None and r[0] > 35.0
    for pitch in r:
        assert g.zone_fraction(g.with_pitch(g.CURRENT, pitch)) == 1.0
    assert g.zone_fraction(g.with_pitch(g.CURRENT, r[0] - 3.0)) < 1.0


def test_no_blind_drive_when_zone_visible():
    m = g.with_pitch(g.CURRENT, g.full_zone_pitches(g.CURRENT)[0])
    r = g.blind_error(m, g.ODOM_LEVELS[2], n=2000)
    assert r['blind_m'] == 0.0


def test_blind_error_grows_with_odometry_error():
    res = [g.blind_error(g.CURRENT, o, n=4000)['median_cm'] for o in g.ODOM_LEVELS]
    assert res == sorted(res) and res[-1] > res[0]
