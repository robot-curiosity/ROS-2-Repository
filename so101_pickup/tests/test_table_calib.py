"""Calibration subsystem against a synthetic overhead camera with known ground truth.

`SynthCam` is an independent forward model (3-D projection + lens distortion); the code
under test only ever sees its noisy pixels, never its parameters except the intrinsics.
"""
import json

import numpy as np
import pytest

from so101_pickup import table_calib as tc
from tests.synth_cam import K, SynthCam

CAM = SynthCam()
GRID = np.array([[x, y] for x in (60, 150, 250, 340) for y in (-160, -50, 60, 180)], float)
HOLD = np.array([[100, -100], [200, 0], [300, 120], [110, 130], [290, -110], [205, 100]], float)


def calibrate(cam=CAM, noise=0.3, seed=0, fit=GRID, hold=HOLD, intr=K, frame="synthetic_table"):
    rng = np.random.default_rng(seed)
    pf = cam.project(fit) + rng.normal(0, noise, (len(fit), 2))
    ph = cam.project(hold) + rng.normal(0, noise, (len(hold), 2))
    return tc.calibrate(pf, fit, ph, hold, intr, frame=frame, source="synthetic")


# ------------------------------------------------------------ lens distortion
def test_undistort_inverts_the_independent_forward_model():
    xy = np.array([[x, y] for x in range(20, 400, 40) for y in range(-200, 220, 40)], float)
    und = tc.undistort_px(CAM.project(xy), K)
    pinhole = SynthCam(intr=tc.Intrinsics(K.fx, K.fy, K.cx, K.cy, 0, 0, 0, 0, K.width, K.height)).project(xy)
    assert np.abs(und - pinhole).max() < 1e-3


def test_ignoring_real_distortion_makes_the_mapping_worse():
    flat = tc.Intrinsics(K.fx, K.fy, K.cx, K.cy, 0, 0, 0, 0, K.width, K.height)
    good, bad = calibrate(noise=0.0), calibrate(noise=0.0, intr=flat)
    assert good.holdout_rms_mm < 0.01
    assert bad.holdout_rms_mm > 20 * max(good.holdout_rms_mm, 0.01)


# ------------------------------------------------------------ pixel -> mm
def test_pixel_to_mm_recovers_unseen_points():
    cal = calibrate()
    assert cal.valid, cal.problems
    rng = np.random.default_rng(9)
    truth = rng.uniform([80, -140], [320, 160], (200, 2))
    got = np.array([cal.pixel_to_mm(*p).xy_mm for p in CAM.project(truth)])
    assert np.sqrt(np.mean(np.sum((got - truth) ** 2, axis=1))) < 0.6


def test_object_height_parallax_is_corrected_using_camera_position():
    cal = calibrate(noise=0.0)
    assert np.allclose(cal.camera_position_mm, CAM.C, atol=1.0)
    truth = np.array([330.0, 170.0])
    px = CAM.project(truth, z=30.0)[0]
    raw, fixed = cal.pixel_to_mm(*px), cal.pixel_to_mm(*px, height_mm=30.0)
    assert np.hypot(*(np.array(raw.xy_mm) - truth)) > 8.0        # real, visible error if ignored
    assert np.hypot(*(np.array(fixed.xy_mm) - truth)) < 0.1


# ------------------------------------------------------------ residuals and independent validation
def test_residuals_reported_per_point_and_near_the_injected_noise():
    cal = calibrate(noise=0.3)
    assert len(cal.fit_residuals_mm) == len(GRID) and len(cal.holdout_residuals_mm) == len(HOLD)
    assert 0.05 < cal.fit_rms_mm < 1.0 and 0.05 < cal.holdout_rms_mm < 1.0


def test_validation_points_must_be_independent_of_fit_points():
    cal = calibrate(hold=np.vstack([HOLD[:4], GRID[:1]]))
    assert not cal.valid and any("not independent" in p for p in cal.problems)


# ------------------------------------------------------------ rejection
@pytest.mark.parametrize("fit,hold,why", [
    (GRID[:5], HOLD, "fit points"),
    (GRID, HOLD[:2], "validation points"),
    (np.array([[x, 0.5 * x] for x in range(60, 340, 30)], float), HOLD, "spread"),
    (GRID, HOLD * [0.2, 0.2] + [150, 0], "validation points cover"),
])
def test_bad_point_layouts_are_rejected(fit, hold, why):
    cal = calibrate(fit=fit, hold=hold)
    assert not cal.valid and any(why in p for p in cal.problems), cal.problems


def test_one_mistyped_fit_measurement_is_rejected_and_named():
    px = CAM.project(GRID)
    wrong = GRID.copy()
    wrong[6, 0] += 20.0
    cal = tc.calibrate(px, wrong, CAM.project(HOLD), HOLD, K, frame="t", source="synthetic")
    assert not cal.valid and any("fit point 6" in p for p in cal.problems), cal.problems


def test_mirrored_axis_is_rejected_even_though_it_fits_perfectly():
    m = np.array([1, -1])
    cal = tc.calibrate(CAM.project(GRID), GRID * m, CAM.project(HOLD), HOLD * m, K, frame="t", source="synthetic")
    assert cal.holdout_rms_mm < 0.01
    assert not cal.valid and any("mirrored" in p for p in cal.problems)


def test_non_finite_input_is_rejected():
    px = CAM.project(GRID)
    px[0, 0] = np.nan
    with pytest.raises(tc.CalibrationError):
        tc.calibrate(px, GRID, CAM.project(HOLD), HOLD, K, frame="t", source="synthetic")


def test_invalid_calibration_cannot_convert_pixels():
    cal = calibrate(hold=HOLD[:2])
    with pytest.raises(tc.CalibrationError, match="invalid"):
        cal.pixel_to_mm(320, 240)


def test_pixels_outside_the_image_or_calibrated_area_are_refused():
    cal = calibrate()
    with pytest.raises(tc.CalibrationError, match="outside the image"):
        cal.pixel_to_mm(700, 100)
    with pytest.raises(tc.CalibrationError, match="calibrated area"):
        cal.pixel_to_mm(*CAM.project([[200.0, 215.0]])[0])


# ------------------------------------------------------------ uncertainty
def test_95_percent_region_contains_truth_about_95_percent_of_the_time():
    rng = np.random.default_rng(5)
    inside = n = 0
    for seed in range(60):
        cal = calibrate(noise=0.5, seed=seed)
        if not cal.valid:
            continue
        truth = rng.uniform([80, -140], [320, 160], (20, 2))
        for t, p in zip(truth, CAM.project(truth) + rng.normal(0, 1.5, (20, 2))):
            est = cal.pixel_to_mm(*p, sigma_px=1.5)
            d = np.array(est.xy_mm) - t
            inside += d @ np.linalg.solve(np.array(est.cov_mm2), d) <= 5.991
            n += 1
    assert n > 1000 and 0.92 <= inside / n <= 0.985


def test_uncertainty_grows_with_pixel_noise_and_height_uncertainty():
    cal = calibrate()
    px = CAM.project([[320.0, 160.0]])[0]
    base = cal.pixel_to_mm(*px, sigma_px=1.0).radius95_mm
    assert cal.pixel_to_mm(*px, sigma_px=4.0).radius95_mm > 2 * base
    assert cal.pixel_to_mm(*px, sigma_px=1.0, height_sigma_mm=15.0).radius95_mm > base + 1


# ------------------------------------------------------------ camera displacement
MARKS = np.array([[70, -150], [70, 170], [330, -150], [330, 170], [200, 175]], float)


def reference(cal):
    return {i: tuple(p) for i, p in enumerate(CAM.project(MARKS))}


def seen_by(cam, noise=0.2, seed=3):
    rng = np.random.default_rng(seed)
    return {i: tuple(p) for i, p in enumerate(cam.project(MARKS) + rng.normal(0, noise, (len(MARKS), 2)))}


def test_undisturbed_camera_is_ok():
    cal = calibrate()
    r = tc.check_displacement(cal, reference(cal), seen_by(CAM))
    assert r.status == "OK" and r.usable and r.max_shift_mm < 1.5


@pytest.mark.parametrize("cam", [
    SynthCam(centre=(206.0, 10.0, 600.0)), SynthCam(tilt_deg=(4.8, -3.0)),
    SynthCam(yaw_deg=92.0), SynthCam(centre=(200.0, 10.0, 585.0)),
], ids=["slid 6 mm", "tilted 0.8 deg", "rotated 2 deg", "dropped 15 mm"])
def test_moved_camera_is_detected(cam):
    cal = calibrate()
    r = tc.check_displacement(cal, reference(cal), seen_by(cam))
    assert r.status == "CAMERA_MOVED" and not r.usable


def test_single_moved_mark_is_not_blamed_on_the_camera_but_still_blocks():
    cal = calibrate()
    seen = seen_by(CAM)
    seen[2] = (seen[2][0] + 25, seen[2][1])
    r = tc.check_displacement(cal, reference(cal), seen)
    assert r.status == "MARK_DISAGREES" and r.bad_marks == [2] and not r.usable


def test_too_few_visible_marks_is_unknown_not_ok():
    cal = calibrate()
    seen = {k: v for k, v in seen_by(CAM).items() if k < 2}
    r = tc.check_displacement(cal, reference(cal), seen)
    assert r.status == "UNKNOWN" and not r.usable


# ------------------------------------------------------------ persistence
def test_save_load_roundtrip_and_tamper_rejection(tmp_path):
    cal, p = calibrate(), tmp_path / "c.json"
    cal.save(p)
    back = tc.load(p, allow_synthetic=True)
    assert back.pixel_to_mm(300, 200).xy_mm == cal.pixel_to_mm(300, 200).xy_mm
    d = json.loads(p.read_text())
    d["H"][0][2] += 1.0
    p.write_text(json.dumps(d))
    with pytest.raises(tc.CalibrationError, match="checksum"):
        tc.load(p, allow_synthetic=True)


def test_synthetic_calibration_is_refused_by_default(tmp_path):
    p = tmp_path / "c.json"
    calibrate().save(p)
    with pytest.raises(tc.CalibrationError, match="synthetic"):
        tc.load(p)


def test_save_never_overwrites_an_existing_calibration(tmp_path):
    p = tmp_path / "c.json"
    p.write_text("precious")
    with pytest.raises(FileExistsError):
        calibrate().save(p)
    assert p.read_text() == "precious"


def test_contract_workspace_seen_from_600_mm_can_be_calibrated():
    f = 640 / (2 * np.tan(np.radians(33)))
    k = tc.Intrinsics(f, f, 320, 240, 0, 0, 0, 0, 640, 480)
    cam = SynthCam(centre=(235.0, 0.0, 600.0), intr=k)
    fit = np.array([[x, y] for x in (145, 205, 265, 325) for y in (-90, 0, 90)], float)
    hold = np.array([[175, -45], [235, 45], [295, -45], [180, 60], [300, 60]], float)
    cal = tc.calibrate(cam.project(fit), fit, cam.project(hold), hold, k, "arm_base", "synthetic")
    assert cal.valid, cal.problems


def test_thin_strip_of_points_is_rejected():
    fit = np.array([[x, y] for x in np.linspace(60, 340, 6) for y in (0, 12)], float)
    cal = calibrate(fit=fit, hold=HOLD)
    assert any("spread" in p for p in cal.problems)
