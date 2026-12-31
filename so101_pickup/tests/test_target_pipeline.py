"""The whole perception chain against the mock contract receiver, with no hardware access."""
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np
import pytest

from so101_pickup import cube_v1 as cv, mock_planner, target_interface as ti
from so101_pickup.cube_geometry import NotACube, cube_from_corners
from so101_pickup.perception_pipeline import PerceptionPipeline, to_message
from so101_pickup.selection import Detection
from tests.test_table_calib import CAM, SynthCam, calibrate, reference, seen_by

ROOT = Path(__file__).resolve().parents[1]


def target(**kw):
    d = dict(frame="arm_base", x_mm=200.0, y_mm=10.0, z_mm=12.0, cov_mm2=[[1.0, 0.0], [0.0, 1.0]], confidence=0.8,
             captured_mono=1.0, calibration_id="abc", source="synthetic")
    return ti.Target(**{**d, **kw})


@pytest.mark.parametrize("bad", [
    {"x_mm": float("nan")}, {"frame": ""}, {"cov_mm2": [[1.0, 0.0], [0.0, -1.0]]}, {"cov_mm2": [[1.0]]},
    {"confidence": 1.4}, {"source": "guess"}, {"x_mm": "200"}, {"x_mm": True}, {"yaw_deg": float("inf")},
])
def test_malformed_targets_are_refused(bad):
    with pytest.raises(ti.InterfaceError):
        target(**bad)


def test_synthetic_targets_cannot_become_messages_by_accident():
    with pytest.raises(cv.Abstain, match="synthetic"):
        to_message(target(), "r", cv.ClockMap(0, 0), 1.01)


# ------------------------------------------------------------ cube geometry
def corners(xy, yaw_deg, side=24.0, z=24.0):
    a = np.radians(yaw_deg)
    R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    sq = np.array([[1, 1], [-1, 1], [-1, -1], [1, -1]]) * side / 2
    return CAM.project(sq @ R.T + xy, z=z)


@pytest.mark.parametrize("yaw", [0.0, 0.01, 20.0, 45.0, 89.9])
def test_top_corners_give_centre_and_yaw(yaw):
    p = cube_from_corners(calibrate(noise=0.0), corners((260, -80), yaw), 0.5)
    assert np.hypot(p.xy_mm[0] - 260, p.xy_mm[1] + 80) < 0.1
    assert abs((p.yaw_deg - yaw + 45) % 90 - 45) < 0.1 and 0 <= p.yaw_deg < 90


@pytest.mark.parametrize("c", [corners((200, 0), 10, side=32), corners((200, 0), 10, z=0.0) * [1.2, 1.0],
                               np.array([[1, 1], [2, 2], [3, 3], [4, 4.0]]) + 300])
def test_wrong_size_or_shape_is_refused(c):
    with pytest.raises(NotACube):
        cube_from_corners(calibrate(noise=0.0), c, 0.5)


def test_reported_corner_uncertainty_matches_observed_scatter():
    cal, rng, xy, yaw, r = calibrate(noise=0.0), np.random.default_rng(2), [], [], None
    for _ in range(300):
        r = cube_from_corners(cal, corners((220, 40), 30) + rng.normal(0, 0.4, (4, 2)), 0.4)
        xy.append(r.xy_mm)
        yaw.append(r.yaw_deg)
    assert np.std(xy, axis=0).max() == pytest.approx(np.sqrt(np.max(np.diag(r.cov_mm2))), rel=0.25)
    assert np.std(yaw) == pytest.approx(r.yaw_sigma_deg, rel=0.25)


# ------------------------------------------------------------ whole chain
def box_at(xy, z=15.0, size=40, conf=0.8, noise=None):
    u, v = CAM.project(np.array(xy), z=z)[0] + (noise if noise is not None else 0)
    return Detection(u - size / 2, v - size / 2, u + size / 2, v + size / 2, conf)


def pipeline(**kw):
    cal = calibrate(frame="arm_base")
    return PerceptionPipeline(cal, reference(cal), object_height_mm=15.0, height_sigma_mm=3.0, box_sigma_px=1.5, **kw)


@pytest.fixture(scope="module")
def server():
    cal = pipeline().cal
    srv = mock_planner.make_server(0, cal.calibration_id)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    yield f"http://127.0.0.1:{srv.server_address[1]}", cal
    srv.shutdown()
    srv.server_close()


def feed(p, xy, frames=6, marks=None, noise=None, now=None):
    out = None
    for i in range(frames):
        t = time.monotonic() if now is None else now
        out = p.process([box_at(xy, noise=noise)], t, marks if marks is not None else seen_by(CAM), now=time.monotonic())
    return out


def through_mock(server, p, xy, **kw):
    url, cal = server
    p.cal = cal
    clock = mock_planner.measure_clock(url)
    res = feed(p, xy, **kw)
    assert res.target is not None, res.reason
    msg = to_message(res.target, f"{xy[0]}-{time.monotonic_ns()}", clock, time.monotonic(), allow_synthetic=True)
    return msg, mock_planner.send(url, msg)


def test_coarse_detection_reaches_the_mock_without_a_yaw_claim(server):
    rng = np.random.default_rng(1)
    for xy in rng.uniform([165, -70], [300, 70], (10, 2)):
        msg, reply = through_mock(server, pipeline(), xy, noise=rng.normal(0, 1, 2))
        assert reply["status"] == "unverified" and "yaw_deg" not in msg
        assert np.hypot(msg["center_m"][0] * 1000 - xy[0], msg["center_m"][1] * 1000 - xy[1]) < 5.0


def test_refined_detection_reaches_the_mock_with_yaw(server):
    p = pipeline(refine=lambda d: (corners((220, 30), 25), 0.3))
    msg, reply = through_mock(server, p, (220, 30))
    assert reply["status"] == "unverified" and msg["yaw_deg"] == pytest.approx(25, abs=0.5)
    assert msg["center_m"] == pytest.approx([0.220, 0.030, 0.012], abs=5e-4)


def test_failed_refinement_never_falls_back_to_the_coarse_box():
    res = feed(pipeline(refine=lambda d: None), (220, 30))
    assert res.target is None and "refinement failed" in res.reason


@pytest.mark.parametrize("case,why", [("moved", "CAMERA_MOVED"), ("nomarks", "UNKNOWN"), ("stale", "stale"),
                                      ("unstable", "settling"), ("outside", "calibrated area")])
def test_pipeline_emits_no_target_when_anything_is_wrong(case, why):
    kw = {"moved": dict(marks=seen_by(SynthCam(centre=(210.0, 10.0, 600.0)))), "nomarks": dict(marks={}),
          "stale": dict(now=time.monotonic() - 5), "unstable": dict(frames=2), "outside": {}}[case]
    res = feed(pipeline(), (200, 215) if case == "outside" else (200, 0), **kw)
    assert res.target is None and why in res.reason


def test_pipeline_modules_never_load_serial_or_servo_code():
    code = ("import sys; import so101_pickup.perception_pipeline, so101_pickup.mock_planner, "
            "so101_pickup.cube_v1, so101_pickup.gesture; "
            "print([m for m in sys.modules if m.split('.')[0]=='serial' or m.endswith(('feetech','arm_io','executor'))])")
    out = subprocess.run([sys.executable, "-c", code], cwd=ROOT, capture_output=True, text=True, check=True)
    assert out.stdout.strip() == "[]"


# ------------------------------------------------------------ five-frame burst
def shots(xy=(220, 30), yaw=25, n=5, t0=10.0, jitter=0.0, jump=0.0):
    rng = np.random.default_rng(3)
    return [(t0 - 0.01 * i, (corners((xy[0] + (jump if i == 0 else 0), xy[1]), yaw) + rng.normal(0, jitter, (4, 2)), 0.5))
            for i in range(n)]


def burst_target(s, **kw):
    p = pipeline(**kw)
    return p.measure_burst(box_at((220, 30)), s, seen_by(CAM))


def test_five_frames_give_a_tighter_target_dated_by_the_oldest_frame():
    five, one = burst_target(shots(jitter=0.5)), burst_target(shots(n=1))
    assert five.reason.startswith("ok") and five.target.captured_mono == pytest.approx(9.96)
    assert np.trace(five.target.cov_mm2) < np.trace(one.target.cov_mm2)
    assert five.target.yaw_deg == pytest.approx(25, abs=2)


def test_missing_older_frames_are_tolerated_but_not_a_missing_newest_one():
    s = shots()
    s[2] = (s[2][0], None)
    assert burst_target(s).target is not None and "4 of 5" in burst_target(s).reason
    s[0] = (s[0][0], None)
    assert burst_target(s).target is None and "newest" in burst_target(s).reason


def test_moving_object_or_too_few_frames_give_no_target():
    assert "moved" in burst_target(shots(jump=4.0)).reason
    s = [(t, None if i else f) for i, (t, f) in enumerate(shots())]
    assert burst_target(s).target is None and "1 of 5" in burst_target(s).reason


def test_burst_with_a_moved_camera_gives_no_target():
    r = pipeline().measure_burst(box_at((220, 30)), shots(), seen_by(SynthCam(centre=(210.0, 10.0, 600.0))))
    assert r.target is None and "CAMERA_MOVED" in r.reason
