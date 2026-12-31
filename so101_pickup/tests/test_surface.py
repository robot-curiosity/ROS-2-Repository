"""The arm standing higher than the litter: what is measured, and that camera, plan and limits all follow it."""
import copy
import json

import numpy as np
import pytest

from tests.test_core import make_cal
from tests.test_tag_sheet import GRID, SIZE, View, ts
from tests.test_tag_sheet import ai, cc
import pickup
import verify_fk as vf
from so101_pickup import runtime, surface as sf
from so101_pickup.camera_calib import load_camera_calibration
from so101_pickup.config import fit_jaw, load_config
from so101_pickup.joints import RAD_PER_TICK
from so101_pickup.pickup_checks import limit_to_calibration
from so101_pickup.planner import CLEARANCE_FRAMES, PlanError, plan_pickup

TRUE = sf.Surface(z_m=sf.TABLE_Z - 0.06, x_m=0.02, y_m=-0.01, yaw_rad=0.12, created="true")


def tips(noise=0.002, seed=0, spots=ai.SURFACE_SPOTS):
    return [[*TRUE.spot(p), TRUE.z_m] + np.random.default_rng([seed, i]).normal(0, noise, 3) for i, p in enumerate(spots)]


def test_touching_the_spots_gives_height_and_sheet():
    for seed in range(20):
        s = sf.fit(ai.SURFACE_SPOTS, tips(seed=seed))
        assert abs(s.height_m - 0.06) < 0.004 and s.raised
        assert np.linalg.norm(s.to_base(GRID) - TRUE.to_base(GRID), axis=1).max() < 0.006


def test_a_wrong_spot_is_refused():
    t = tips()
    t[0], t[1] = t[1], t[0]
    with pytest.raises(sf.SurfaceError, match="away from where"):
        sf.fit(ai.SURFACE_SPOTS, t)
    t = tips()
    t[2][2] += 0.04                                                 # a book under one corner
    with pytest.raises(sf.SurfaceError):
        sf.fit(ai.SURFACE_SPOTS, t)
    with pytest.raises(sf.SurfaceError, match="needs 4"):
        sf.fit(ai.SURFACE_SPOTS[:3], tips()[:3])


def test_file_and_a_new_joint_calibration(tmp_path):
    p, cal = tmp_path / "surface.json", make_cal()
    plain = sf.load(p, cal)
    assert plain == sf.Surface() and not plain.raised and np.allclose(plain.to_base(GRID), GRID)
    s = sf.fit(ai.SURFACE_SPOTS, tips(), cal)
    sf.save(s, p)
    assert sf.load(p, cal) == s
    cal.joints["elbow_flex"].zero_ticks += 20
    with pytest.raises(sf.SurfaceError, match="calibrated again"):
        sf.load(p, cal)


def test_without_a_measurement_the_limits_do_not_change():
    cfg = load_config()
    before = copy.deepcopy(cfg["workspace"])
    sf.Surface().apply(cfg)
    assert cfg["workspace"]["z_min_m"] == before["z_min_m"] and cfg["workspace"]["edge_x_m"] is None


@pytest.fixture
def files(tmp_path, monkeypatch):
    monkeypatch.setattr(cc, "PTS", tmp_path / "camera_points.jsonl")
    for name in ("SURFACE_PATH", "CAMERA_CAL_PATH", "JOINT_CAL_PATH"):
        for mod in (runtime, cc, vf, pickup):
            if hasattr(mod, name):
                monkeypatch.setattr(mod, name, tmp_path / f"{name}.json")
    make_cal().save(runtime.JOINT_CAL_PATH)
    monkeypatch.setattr(ai, "start_camera", lambda: None)
    return tmp_path


class Bus:
    """Limp arm, held with its tip on one spot after the other."""

    def __init__(self, *a):
        self.at, self.kin = -1, runtime.kinematics()

    __enter__ = lambda self: self

    def __exit__(self, *a):
        pass

    def read_u8(self, *a):
        return 0

    def present_position(self, servo):
        if servo == 1:
            self.at += 1
            self.q = self.kin.solve_with_tilt_fallback(tips(0.001)[self.at]).q
        return int(round(2048 + self.q[servo - 1] / RAD_PER_TICK)) if servo < 6 else 2000


class Args:
    item_cm = 3.8


def measure(monkeypatch, *answers):
    monkeypatch.setattr(vf, "FeetechBus", Bus)
    keys = iter(answers)
    monkeypatch.setattr("builtins.input", lambda _: next(keys))
    ai.surface(None)


def test_the_whole_session_on_books(files, monkeypatch, capsys):
    """Old camera calibration, then `surface`, `tags`, `pick`: the target is right on the lower surface."""
    view = View(pos=(-0.05, 0.02, 0.45 - 0.06))                     # the camera sees the sheet where it really lies
    corners = {i: view.px(TRUE.to_base(ts.corners_m(i)), TRUE.z_m) for i in ts.TAGS}
    corners = {i: c for i, c in corners.items() if (c > 0).all() and (c < SIZE).all()}
    monkeypatch.setattr(ai, "see_tags", lambda: (SIZE, [corners] * 6))
    monkeypatch.setattr("builtins.input", lambda _: "yes")
    ai.tags(Args)
    old = load_camera_calibration(cc.CAMERA_CAL_PATH)

    measure(monkeypatch, *[""] * 5, "x", "2", "yes")
    s = sf.load(runtime.SURFACE_PATH)
    assert abs(s.height_m - 0.06) < 0.003 and s.edge_x_m == pytest.approx(sf.BASE_FRONT_X + 0.02)
    assert not s.fits(old)
    a = type("A", (), {"target": None})
    with pytest.raises(SystemExit, match="calibrated before the arm's height"):
        pickup.get_target(a, s)

    ai.tags(Args)
    new = load_camera_calibration(cc.CAMERA_CAL_PATH)
    assert s.fits(new) and "6.0 cm above" in capsys.readouterr().out
    ball = view.px(GRID, TRUE.z_m + 0.019)
    assert max(np.hypot(*np.subtract(new.pixel_to_table(*p)[:2], g)) for p, g in zip(ball, GRID)) < 0.005

    ai.flat(None)                                                   # books away again: the camera has to look again too
    assert not runtime.SURFACE_PATH.exists() and not sf.load(runtime.SURFACE_PATH).fits(new)


def test_arm_calibration_is_refused_while_the_arm_counts_as_raised(files, monkeypatch):
    sf.save(TRUE, vf.SURFACE_PATH)
    with pytest.raises(SystemExit, match="same surface as the sheet"):
        ai.arm(type("A", (), {"redo": True}))


def test_one_spot_may_be_skipped_and_redo_goes_back_over_it():
    got, keys = [], iter(["", "s", "", "r", "", "s", "", ""])
    assert ai.walk(["x"], lambda i, s: got.append(s), got.pop, ask=lambda _: next(keys), spots=ai.SURFACE_SPOTS, may_skip=1)
    assert got == [ai.SURFACE_SPOTS[i] for i in (0, 2, 3, 4)]


def plan(height, edge_cm=2.0, forward=0.18, start=(0, -1, 1, 1, -1.5)):
    cfg, kin, cal = load_config(), runtime.kinematics(), make_cal()
    s = sf.Surface(z_m=sf.TABLE_Z - height, edge_x_m=sf.BASE_FRONT_X + edge_cm / 100, created="x")
    s.apply(cfg)
    limit_to_calibration(kin, cal)
    cfg["deposit"] = {"x_m": 0.16 + sf.PAN_AXIS_X, "y_m": -0.1, "z_m": s.z_m + 0.015}
    p = plan_pickup([forward + sf.PAN_AXIS_X, 0, s.z_m + 0.019], np.array(start, float), 0.0, kin, cal, cfg)
    return s, kin, p


@pytest.mark.parametrize("height", [0.05, 0.12, 0.2])
def test_plan_reaches_down_and_stays_clear_of_the_edge(height):
    s, kin, p = plan(height)
    assert kin.tcp_position(p.legs[2].q_to)[2] == pytest.approx(s.z_m + 0.019, abs=0.003)
    for leg in p.legs:
        for q in leg.waypoints_q:
            fr = kin.frames(q)
            at = np.array([fr[f][:3, 3] for f in CLEARANCE_FRAMES])
            assert not np.any((at[:, 0] < s.edge_x_m) & (at[:, 2] < sf.TABLE_Z))


def test_a_long_shelf_in_the_way_is_refused():
    with pytest.raises(PlanError, match="would hit what the arm stands on"):
        plan(0.1, edge_cm=12)


def test_jaw_choice():
    cfg = load_config()
    assert cfg["jaw"]["fitted"] == "stock" and cfg["pickup"]["min_tip_m"] == 0.009
    assert fit_jaw(cfg, "fork_lip")["pickup"]["min_tip_m"] == 0.013
    with pytest.raises(ValueError, match="only has"):
        fit_jaw(cfg, "spoon")


def test_a_jaw_that_was_not_measured_cannot_run_live(files, monkeypatch, tmp_path):
    cfg = fit_jaw(load_config(), "fork_lip")
    cfg["paths"]["log_dir"] = str(tmp_path)
    monkeypatch.setattr(pickup, "CFG", cfg)
    monkeypatch.setattr("sys.argv", ["pickup.py", "--target", "18", "0", "--deposit", "16", "-10", "1.5", "--execute"])
    with pytest.raises(SystemExit, match="jaw 'fork_lip' are not measured"):
        pickup.main()


def test_simulation_runs_the_raised_pickup():
    pytest.importorskip("mujoco")
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "sim"))
    import pickup_sim
    if not pickup_sim.ARM_XML.exists():
        pytest.skip("run sim/fetch_arm_model.sh")
    r = pickup_sim.run(dict(jaw="fork_lip", raise_cm=5.0, item="ball"))
    assert r["gripped"] and not r["hits"], json.dumps(r)
