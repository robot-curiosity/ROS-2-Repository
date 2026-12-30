"""The guided session without camera or servos: spots, redo, and a full fit through the real calibration code."""
import json
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import aim_session as ai  # noqa: E402
import calibrate_camera as cc  # noqa: E402
import verify_fk as vf  # noqa: E402
from so101_pickup.camera_calib import apply_homography, load_camera_calibration  # noqa: E402
from so101_pickup.joints import RAD_PER_TICK, ArmCalibration  # noqa: E402
from so101_pickup.config import ARM_JOINTS  # noqa: E402
from tests.test_core import make_cal  # noqa: E402

TABLE_TO_PX = np.array([[40.0, -1500.0, 330.0], [-1400.0, 10.0, 560.0], [0.1, 0.02, 1.0]])


@pytest.fixture
def cam(tmp_path, monkeypatch):
    monkeypatch.setattr(cc, "PTS", tmp_path / "camera_points.jsonl")
    monkeypatch.setattr(cc, "CAMERA_CAL_PATH", tmp_path / "camera_table.json")
    monkeypatch.setattr(ai.subprocess, "run", lambda *a, **k: None)
    seen = {"spot": 0}

    def target():
        f, l = ai.SPOTS[seen["spot"]]
        px = apply_homography(TABLE_TO_PX, f / 100 + cc.PAN_AXIS_X, l / 100)
        return {"selection": {"center_px": list(px), "detection": {"conf": 0.9, "x1": 0, "y1": 0, "x2": 640, "y2": 480}}}, ""
    monkeypatch.setattr(cc, "fresh_stable_target", target)
    return seen


def test_camera_session_fits_with_redo_and_refuses_an_unmoved_item(cam, monkeypatch, capsys):
    # (key pressed, spot the item is on)
    script = iter([("", 0), ("", 0), ("", 1), ("r", 1), ("", 1)] + [("", i) for i in range(2, 9)])

    def ask(_):
        key, cam["spot"] = next(script)
        return key
    monkeypatch.setattr("builtins.input", ask)
    monkeypatch.setattr(ai.walk, "__defaults__", (ask,))
    ai.camera(None)
    pts = [json.loads(x) for x in cc.PTS.read_text().splitlines()]
    assert [p["role"] for p in pts] == ["fit", "fit", "holdout"] * 3
    assert np.allclose([p["xy_m"] for p in pts], [(f / 100 + cc.PAN_AXIS_X, l / 100) for f, l in ai.SPOTS])
    assert capsys.readouterr().out.count("NOT saved") == 1
    assert load_camera_calibration(cc.CAMERA_CAL_PATH).validated


def test_nine_spots_on_the_sheet_are_enough_for_the_arm(tmp_path, monkeypatch):
    kin, cal = vf.kinematics(), make_cal(validated=False)
    monkeypatch.setattr(vf, "PTS", tmp_path / "fk.jsonl")
    monkeypatch.setattr(vf, "JOINT_CAL_PATH", tmp_path / "joints.json")
    monkeypatch.setattr("builtins.input", lambda _: "yes")
    cal.save(vf.JOINT_CAL_PATH)
    zero_error = np.array([10, 17, 62, 51, 0])      # ticks; about the 1.5, 5.5 and 4.5 degrees seen on Dec 24
    rng = np.random.default_rng(0)
    for i, (f, l) in enumerate(ai.SPOTS):
        mark = vf.to_base(f, l, 0)
        q = kin.solve_with_tilt_fallback(mark + rng.normal(0, 0.002, 3), tilts_deg=(20, 30, 40, 50)).q
        ticks = {n: int(round(2048 + zero_error[j] + q[j] / RAD_PER_TICK)) for j, n in enumerate(ARM_JOINTS)}
        with open(vf.PTS, "a") as fh:
            fh.write(json.dumps({"ticks": ticks, "measured_m": mark.tolist(), "role": "holdout" if i % 3 == 2 else "fit"}) + "\n")
    vf.fit(kin, cal, vf.load_points())
    saved = ArmCalibration.load(vf.JOINT_CAL_PATH)
    assert all(j.validated for j in saved.joints.values())


def test_a_second_thing_in_view_is_reported_but_not_a_part_of_the_item():
    def box(x, y, r, conf):
        return {"x1": x - r, "y1": y - r, "x2": x + r, "y2": y + r, "conf": conf}
    item = box(300, 200, 30, 0.9)
    state = {"selection": {"detection": item}, "detections": [item, box(310, 210, 8, 0.8), box(50, 60, 9, 0.7), box(500, 60, 9, 0.3)]}
    assert ai.others(state, 0.45) == [(50, 60)]


def test_quit_stops(monkeypatch):
    assert ai.walk(["x"], lambda i, s: None, lambda: None, ask=lambda _: "q") is False
