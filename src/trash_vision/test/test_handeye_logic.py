"""Unit tests for handeye_logic (camera-to-arm calibration, item 47)."""
import json
import math
import random

import pytest

from trash_vision import arm_logic as al
from trash_vision import frame_transform as ft
from trash_vision import handeye_logic as hl

TRUE_CAM = ft.RigCamera(x=-0.12, y=0.04, height=0.42, pitch_deg=48.0,
                        yaw_deg=1.5)
GRID = [(x, y) for x in (0.22, 0.32, 0.42) for y in (-0.12, 0.0, 0.12)]


def synth(cam=TRUE_CAM, points=GRID, uv_noise=0.0, xy_noise=0.0, seed=0):
    rng = random.Random(seed)
    out = []
    for x, y in points:
        u, v = hl.arm_base_to_image(x, y, cam)
        out.append({
            'xy': (x + rng.gauss(0, xy_noise), y + rng.gauss(0, xy_noise)),
            'uv': (u + rng.gauss(0, uv_noise), v + rng.gauss(0, uv_noise)),
            'n': 10})
    return out


def test_forward_projection_inverts_image_to_arm_base():
    for x, y in GRID:
        uv = hl.arm_base_to_image(x, y, TRUE_CAM)
        assert hl.in_image(uv)
        back = ft.image_to_arm_base(uv[0], uv[1], TRUE_CAM)
        assert back == pytest.approx((x, y), abs=1e-9)


def test_forward_projection_rejects_points_behind_or_bad_camera():
    assert hl.arm_base_to_image(-2.0, 0.0, TRUE_CAM) is None
    bad = ft.RigCamera(height=0.0, pitch_deg=45.0)
    assert hl.arm_base_to_image(0.3, 0.0, bad) is None
    assert not hl.in_image(None)
    assert not hl.in_image((1.2, 0.5))


def test_exact_points_recover_the_pose():
    cam = hl.fit_camera_pose(synth())
    assert cam.x == pytest.approx(TRUE_CAM.x, abs=1e-4)
    assert cam.y == pytest.approx(TRUE_CAM.y, abs=1e-4)
    assert cam.height == pytest.approx(TRUE_CAM.height, abs=1e-4)
    assert cam.pitch_deg == pytest.approx(TRUE_CAM.pitch_deg, abs=1e-3)
    assert cam.yaw_deg == pytest.approx(TRUE_CAM.yaw_deg, abs=1e-3)


@pytest.mark.parametrize('seed', [1, 2, 3])
def test_noisy_points_recover_the_pose_closely(seed):
    samples = synth(uv_noise=0.002, xy_noise=0.003, seed=seed)
    cam = hl.fit_camera_pose(samples)
    assert cam.x == pytest.approx(TRUE_CAM.x, abs=0.015)
    assert cam.y == pytest.approx(TRUE_CAM.y, abs=0.015)
    assert cam.height == pytest.approx(TRUE_CAM.height, abs=0.015)
    assert cam.pitch_deg == pytest.approx(TRUE_CAM.pitch_deg, abs=1.5)
    assert cam.yaw_deg == pytest.approx(TRUE_CAM.yaw_deg, abs=1.5)
    rep = hl.residual_report(samples, cam)
    assert len(rep['rows']) == len(samples)
    assert rep['rms_m'] < 0.01


def test_other_poses_and_fov_are_recovered():
    cam = ft.RigCamera(x=0.05, y=-0.20, height=0.25, pitch_deg=30.0,
                       yaw_deg=-4.0, hfov_deg=62.2, vfov_deg=48.8)
    pts = [(x, y) for x in (0.25, 0.35, 0.45) for y in (-0.1, 0.05)]
    fit = hl.fit_camera_pose(synth(cam, pts), 62.2, 48.8)
    assert fit.height == pytest.approx(0.25, abs=1e-4)
    assert fit.pitch_deg == pytest.approx(30.0, abs=1e-3)
    assert fit.yaw_deg == pytest.approx(-4.0, abs=1e-3)
    assert fit.hfov_deg == 62.2


def test_too_few_points_raise():
    with pytest.raises(ValueError):
        hl.fit_camera_pose(synth()[:2])
    with pytest.raises(ValueError):
        hl.fit_camera_pose([])


def test_outlier_point_is_flagged():
    samples = synth()
    samples[4] = dict(samples[4], xy=(samples[4]['xy'][0] + 0.08,
                                      samples[4]['xy'][1]))
    out = hl.calibrate(samples)
    flagged = [r['i'] for r in out['report']['rows'] if r['outlier']]
    assert 5 in flagged
    assert any('check point' in p for p in out['problems'])


def test_good_fit_has_no_warnings():
    out = hl.calibrate(synth(cam=ft.RigCamera(
        x=-0.12, y=0.04, height=0.42, pitch_deg=48.0, yaw_deg=0.5)))
    assert out['problems'] == []
    text = hl.format_result(synth(), out['camera'], out['report'],
                            out['report_no_yaw'], out['problems'])
    assert 'fit looks good' in text


def test_large_yaw_warns_and_reports_yaw_zero_error():
    cam = ft.RigCamera(x=-0.12, y=0.04, height=0.42, pitch_deg=48.0,
                       yaw_deg=6.0)
    out = hl.calibrate(synth(cam))
    assert out['camera'].yaw_deg == pytest.approx(6.0, abs=1e-3)
    assert out['report_no_yaw']['rms_m'] > 0.01
    assert any('yaw' in p for p in out['problems'])


def test_few_or_bunched_points_warn():
    pts = [(0.30, 0.0), (0.31, 0.01), (0.32, 0.02), (0.33, 0.0)]
    out = hl.calibrate(synth(points=pts))
    text = ' '.join(out['problems'])
    assert 'only 4 positions' in text
    assert 'span only' in text


def test_yaml_lines_for_rig_and_detector():
    lines = hl.yaml_lines(TRUE_CAM, mount_x=0.115, mount_y=0.0)
    assert lines['rig'][0] == 'camera_x_m: -0.12'
    assert 'camera_pose_measured: true' in lines['rig']
    assert lines['detector'][0] == 'camera_x_m: -0.005'
    assert lines['detector'][2] == 'camera_height_m: 0.42'
    assert 'detector' not in hl.yaml_lines(TRUE_CAM)


def test_parse_position():
    assert hl.parse_position('0.3 -0.1') == (0.3, -0.1)
    assert hl.parse_position('0.3, 0.1') == (0.3, 0.1)
    assert hl.parse_position('  ') is None
    for bad in ('0.3', 'a b', '1 2 3', 'nan 0'):
        with pytest.raises(ValueError):
            hl.parse_position(bad)


def test_median_uv_ignores_missing_detections():
    targets = [
        {'detected': True, 'floor_point_normalized': {'x': 0.5, 'y': 0.6}},
        {'detected': True, 'floor_point_normalized': {'x': 0.52, 'y': 0.62}},
        {'detected': True, 'floor_point_normalized': {'x': 0.9, 'y': 0.9}},
        {'detected': False},
        {'detected': True},
        'junk',
    ]
    uv, n = hl.median_uv(targets)
    assert n == 3
    assert uv == (0.52, 0.62)
    assert hl.median_uv([]) == (None, 0)


def test_samples_round_trip_through_json():
    samples = synth()
    data = json.loads(json.dumps(hl.samples_to_dict(samples, 66.0, 41.0)))
    back, hfov, vfov = hl.samples_from_dict(data)
    assert (hfov, vfov) == (66.0, 41.0)
    assert back[0]['xy'] == pytest.approx(samples[0]['xy'])
    assert back[0]['uv'] == pytest.approx(samples[0]['uv'])


def test_parse_miss_and_touch_summary():
    assert hl.parse_miss('12') == pytest.approx(0.012)
    assert hl.parse_miss('8 mm') == pytest.approx(0.008)
    assert hl.parse_miss('') is None
    for bad in ('-3', 'x', 'inf'):
        with pytest.raises(ValueError):
            hl.parse_miss(bad)
    s = hl.touch_summary([0.01, 0.02, None, 0.0])
    assert s['n'] == 3
    assert s['mean_m'] == pytest.approx(0.01)
    assert s['max_m'] == pytest.approx(0.02)
    assert s['rms_m'] == pytest.approx(math.sqrt(0.0005 / 3))
    assert s['ok']
    assert not hl.touch_summary([0.03, 0.04])['ok']
    assert hl.touch_summary([])['n'] == 0


def test_touch_sequence_hovers_at_pre_grasp_only():
    assert 'touch' in al.TARGET_SEQUENCES and 'pick' in al.TARGET_SEQUENCES
    seq = al.plan_sequence('touch', al.DEFAULT_POSES, 50.0, 0.0)
    assert seq == [list(al.DEFAULT_POSES['pre_grasp'])]
