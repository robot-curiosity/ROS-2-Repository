"""Compatibility with VISION_INTERFACE.md (curiosity.cube.v1). Section names refer to that file."""
import json
import re
import threading
import time
import urllib.request
from pathlib import Path

import numpy as np
import pytest

from so101_pickup import cube_v1 as cv, mock_planner

DOC = (Path(__file__).resolve().parents[2] / "VISION_INTERFACE.md").read_text(encoding="utf-8-sig")
EXAMPLE = json.loads(re.search(r"~~~json\n(.*?)~~~", DOC, re.S).group(1))
CAL = "example-mount-v1"


def reason(msg, now=120.080, cal=CAL):
    return cv.admission_problem(msg, now, cal)


def test_the_documents_own_example_is_accepted_at_its_own_time():
    assert reason(EXAMPLE) is None


def without(k):
    return {a: b for a, b in EXAMPLE.items() if a != k}


@pytest.mark.parametrize("msg,why", [
    *[(without(k), "missing") for k in ("schema", "request_id", "frame", "calibration_id", "captured_s", "center_m")],
    ({**EXAMPLE, "schema": "curiosity.cube.v2"}, "schema"), ({**EXAMPLE, "frame": "camera"}, "frame"),
    ({**EXAMPLE, "calibration_id": "old"}, "calibration"), ({**EXAMPLE, "request_id": ""}, "invalid"),
    ({**EXAMPLE, "center_m": [0.2, "0", 0.012]}, "invalid"), ({**EXAMPLE, "center_m": [0.2, 0.0]}, "invalid"),
    ({**EXAMPLE, "captured_s": True}, "invalid"), ({**EXAMPLE, "yaw_deg": float("nan")}, "invalid"),
    ({**EXAMPLE, "yaw_deg": 360.0}, "invalid"), ({**EXAMPLE, "yaw_deg": -1.0}, "invalid"),
    ({**EXAMPLE, "center_m": [0.1399, 0.0, 0.012]}, "workspace"), ({**EXAMPLE, "center_m": [0.3301, 0.0, 0.012]}, "workspace"),
    ({**EXAMPLE, "center_m": [0.2, 0.0951, 0.012]}, "workspace"), ({**EXAMPLE, "center_m": [0.2, 0.0, 0.0121]}, "workspace"),
])
def test_admission_rules(msg, why):
    assert reason(msg) == why


@pytest.mark.parametrize("age,ok", [(0.0, True), (0.0999, True), (0.101, False), (-0.001, False)])
def test_age_window_is_0_to_100_ms(age, ok):
    assert (reason(EXAMPLE, now=EXAMPLE["captured_s"] + age) is None) is ok


@pytest.mark.parametrize("m", [without("yaw_deg"), {**EXAMPLE, "yaw_deg": None}, {**EXAMPLE, "covariance": [1]}])
def test_unknown_yaw_and_extra_metadata_are_accepted(m):
    assert reason(m) is None


# ------------------------------------------------------------ sender
CLOCK = cv.ClockMap(offset_s=100.0, uncertainty_s=0.002)


def encode(**kw):
    a = dict(request_id="r1", frame="arm_base", calibration_id=CAL, captured_mono=20.0, now_mono=20.05, clock=CLOCK,
             center_xy_mm=(230.0, -40.0), cov_mm2=[[0.1, 0], [0, 0.1]], yaw_deg=None)
    return cv.encode(**{**a, **kw})


def test_encoder_converts_units_plane_and_clock():
    m = encode()
    assert m["center_m"] == [0.23, -0.04, 0.012] and m["captured_s"] == pytest.approx(120.0)
    assert m["schema"] == "curiosity.cube.v1" and m["frame"] == "arm_base" and "yaw_deg" not in m
    assert cv.admission_problem(m, 120.05, CAL) is None


@pytest.mark.parametrize("yaw,out", [(-13.0, 347.0), (360.0, 0.0), (725.0, 5.0), (-1e-15, 0.0)])
def test_yaw_is_wrapped_into_0_360(yaw, out):
    y = encode(yaw_deg=yaw)["yaw_deg"]
    assert 0 <= y < 360 and y == pytest.approx(out)


@pytest.mark.parametrize("kw,why", [
    ({"now_mono": 20.0985}, "stale"),                    # 98.5 ms + 2 ms clock uncertainty > 100 ms
    ({"now_mono": 20.09, "transit_s": 0.02}, "stale"),
    ({"now_mono": 19.9}, "future"), ({"frame": "synthetic_table"}, "frame"),
    ({"center_xy_mm": (329.0, 0.0), "cov_mm2": [[1.0, 0], [0, 1.0]]}, "workspace"),
    ({"center_xy_mm": (float("nan"), 0.0)}, "finite"), ({"clock": None}, "clock"),
    ({"cov_mm2": [[25.0, 0], [0, 25.0]]}, "uncertain"),
])
def test_encoder_abstains_with_a_reason(kw, why):
    with pytest.raises(cv.Abstain, match=why):
        encode(**kw)


def test_yaw_is_dropped_when_its_uncertainty_exceeds_the_limit():
    assert "yaw_deg" not in encode(yaw_deg=20.0, yaw_sigma_deg=9.0)
    assert encode(yaw_deg=20.0, yaw_sigma_deg=1.0)["yaw_deg"] == 20.0


def test_latch_allows_one_target_at_a_time_and_never_reuses_an_id():
    latch = cv.RequestLatch()
    a = latch.acquire()
    assert latch.acquire() is None
    latch.release(a)
    b = latch.acquire()
    assert b and b != a
    with pytest.raises(ValueError):
        latch.release(a)


# ------------------------------------------------------------ mock receiver
@pytest.fixture
def server():
    srv = mock_planner.make_server(0, CAL)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    yield f"http://127.0.0.1:{srv.server_address[1]}"
    srv.shutdown()
    srv.server_close()


def fresh(**kw):
    return {**EXAMPLE, "captured_s": time.monotonic() - 0.01, **kw}


def test_mock_never_claims_success(server):
    r = mock_planner.send(server, fresh())
    assert r == {"request_id": "example-0001", "status": "unverified", "source": "mock", "elapsed_s": None,
                 "reason": "accepted_no_motion"}


def test_mock_rejections_follow_the_response_format(server):
    r = mock_planner.send(server, fresh(captured_s=time.monotonic() - 1))
    assert r == {"request_id": "example-0001", "status": "rejected", "source": "validator", "elapsed_s": None, "reason": "stale"}


def test_mock_catches_duplicate_request_ids(server):
    m = fresh()
    mock_planner.send(server, m)
    assert mock_planner.send(server, m)["reason"] == "duplicate"


@pytest.mark.parametrize("body", [b"{nope", b"[]", b'{"center_m": NaN}'])
def test_mock_survives_malformed_bodies(server, body):
    r = json.loads(urllib.request.urlopen(urllib.request.Request(server + "/request", data=body), timeout=5).read())
    assert r["status"] == "rejected"


def test_clock_offset_is_measured_with_an_honest_bound(server):
    c = mock_planner.measure_clock(server)
    assert abs(c.offset_s) <= c.uncertainty_s < 0.05        # same machine: true offset is 0


def test_mock_is_loopback_only():
    srv = mock_planner.make_server(0, CAL)
    assert srv.server_address[0] == "127.0.0.1"
    srv.server_close()


# ------------------------------------------------------------ geometry (Base coordinates section)
def test_pixel_mapping_equals_the_documented_ray_plane_intersection():
    from tests.test_table_calib import CAM, K, calibrate
    from so101_pickup.table_calib import undistort_px
    cal = calibrate(noise=0.0)
    for xy in np.random.default_rng(0).uniform([90, -120], [310, 140], (20, 2)):
        px = CAM.project(xy, z=24.0)[0]                      # top-face feature
        u, v = undistort_px(px, K)[0]
        d = CAM.R.T @ np.array([(u - K.cx) / K.fx, (v - K.cy) / K.fy, 1.0])
        p = CAM.C + d * (24.0 - CAM.C[2]) / d[2]
        assert np.allclose(cal.pixel_to_mm(*px, height_mm=24.0).xy_mm, p[:2], atol=0.05)
        assert np.allclose(p[:2], xy, atol=0.05)
