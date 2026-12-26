"""Unit tests for frame_transform (camera frame -> arm base frame)."""
import math

import pytest

from trash_vision import frame_transform as ft
from trash_vision import ground_projection as gp


def cam(**kw):
    base = dict(x=-0.10, y=0.05, height=0.40, pitch_deg=45.0)
    base.update(kw)
    return ft.RigCamera(**base)


def test_image_centre_lands_height_over_tan_pitch_ahead():
    c = cam()
    gx, gy = ft.image_to_camera_ground(0.5, 0.5, c)
    assert gx == pytest.approx(0.40 / math.tan(math.radians(45.0)))
    assert gy == pytest.approx(0.0)
    ax, ay = ft.image_to_arm_base(0.5, 0.5, c)
    assert ax == pytest.approx(-0.10 + 0.40)
    assert ay == pytest.approx(0.05)


def test_zero_yaw_matches_the_detector_projection():
    c = cam()
    det = gp.camera_from_degrees(c.x, c.y, c.height, c.pitch_deg,
                                 c.hfov_deg, c.vfov_deg)
    for u, v in ((0.1, 0.9), (0.5, 0.7), (0.8, 0.6), (0.3, 0.55)):
        a = ft.image_to_arm_base(u, v, c)
        b = gp.floor_point_to_base(u, v, det)
        assert a == pytest.approx(b)


def test_right_of_image_is_negative_y():
    left = ft.image_to_arm_base(0.2, 0.7, cam())
    right = ft.image_to_arm_base(0.8, 0.7, cam())
    assert right[1] < 0.05 < left[1]


def test_yaw_rotates_the_camera_ground_point():
    c = cam(yaw_deg=90.0)
    x, y = ft.camera_ground_to_arm_base((1.0, 0.0), c)
    assert x == pytest.approx(-0.10)
    assert y == pytest.approx(1.05)


@pytest.mark.parametrize('yaw', [-30.0, 0.0, 12.5, 170.0])
def test_round_trip(yaw):
    c = cam(yaw_deg=yaw)
    p = (0.31, -0.07)
    back = ft.camera_ground_to_arm_base(
        ft.arm_base_to_camera_ground(p, c), c)
    assert back == pytest.approx(p)


def test_horizon_and_unset_camera_give_none():
    assert ft.image_to_arm_base(0.5, 0.0, cam(pitch_deg=10.0)) is None
    assert ft.image_to_arm_base(0.5, 0.7, cam(height=0.0)) is None
    assert ft.image_to_arm_base(float('nan'), 0.7, cam()) is None
    assert ft.camera_ground_to_arm_base(None, cam()) is None


def test_floor_z_is_below_the_arm_base():
    assert ft.floor_z(0.0) == 0.0
    assert ft.floor_z(0.2155) == pytest.approx(-0.2155)
