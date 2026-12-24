import json
from pathlib import Path
import re

import numpy as np
import pytest

from goals import TableEnv, episode
from face_alignment import FaceEnv
from phase2 import TrialEnv, fold, observation, scenes, assess
from phase2_stats import wilson, stats
from object_study import objects, object_env, plan, context, learn
from vision_input import decode


def test_examples_and_contract():
    doc = (Path(__file__).parents[1]/"VISION_INTERFACE.md").read_text(encoding="utf-8-sig")
    msg, *answers = [json.loads(s) for s in re.findall(r"~~~json\n(.*?)~~~", doc, re.S)]
    assert [r["status"] for r in answers] == ["success", "failed", "rejected"]
    env = TableEnv()
    def parse(m):
        return decode(m, now=120.08, expected_id="example-mount-v1", ik=env.ik)
    assert parse(msg)[1] == 347
    assert parse(dict(msg, yaw_deg=None))[1] is None
    for field, bad in [("yaw_deg", 360), ("yaw_deg", True), ("yaw_deg", float("nan")),
                       ("captured_s", 119.), ("frame", "pixels"), ("request_id", ""),
                       ("center_m", [.33,.095,.012]), ("center_m", [.24,0,.024]),
                       ("calibration_id", "unknown")]:
        with pytest.raises(ValueError):
            parse({**msg, field:bad})


def test_fixed_radius_and_missing_data():
    case = scenes(41000, 1)[0][0]
    p,yaw,age = observation(case,"xy15")
    assert np.linalg.norm(np.subtract(p,case["center"])) == pytest.approx(.015)
    assert yaw == case["yaw"] and age == 0
    assert observation(case,"unknown")[1] is None
    assert abs(observation(case,"yaw30")[1]-yaw) == pytest.approx(30)
    env = TrialEnv()
    for drops,reason in [([0]*4, "missing"), ([0,0,0,1], "stale")]:
        row = assess(env, dict(case,drops=drops), "loss50")
        assert row["reason"] == reason and row["elapsed_s"] is None
        assert stats([row])["attempted"] == 0


def test_frozen_orientation_and_rotated_pose():
    p = [.23,.02,.012]
    env = TrialEnv()
    base = episode(FaceEnv(), p,p)
    assert type(env.face_ik) is type(FaceEnv().face_ik)
    actual = episode(env,p,p)
    # Reset explicitly levels the cube, removing about 1e-12 rad settled tilt.
    for key in ("error_mm", "error_xyz_mm", "max_xy_drift_mm", "peak_lift_mm"):
        np.testing.assert_allclose(actual.pop(key), base.pop(key), atol=1e-5, rtol=0)
    assert actual == base
    env.truth_yaw = 60
    env.reset(options={"center_m":p})
    assert env.data.qpos[12] == pytest.approx(.5)
    env.oriented.yaw_deg = fold(60)
    env.oriented.solve([.23,.02,.022],env.data.qpos)
    axis = env.oriented.data.site("pinch").xmat.reshape(3,3)[:,1]
    assert abs(axis @ [np.cos(-np.pi/6),-.5,0]) < .01


def test_object_profiles():
    for case in objects(41001,3)[0]:
        env = object_env(case)
        env.truth_yaw = 41
        env.planned = -35
        env.reset(options={"center_m":case["center"]})
        assert env.face_ik.yaw_deg == -35
        assert env.initial_height*2000 == pytest.approx(case["size_mm"][2], abs=1.5)
        assert env.model.body("object").mass[0]*1000 == pytest.approx(case["mass_g"])
        assert env.model.geom("fixed_pad").friction[0] == case["friction"]


def test_choice_and_statistics():
    assert fold(359) == -1 and fold(90) == 0
    assert plan("short", 100) == -80 and plan("cross", 100) == 10
    assert plan("fixed", 80) is None
    assert context([20,38]) == "elongated"
    assert learn([])[0]["compact"] == "short"
    assert wilson(93,96)[0] == pytest.approx(.9121,abs=.0001)


def test_gaussian_injection_and_reproducibility():
    cases, _ = scenes(41002, 2)
    assert cases == scenes(41002, 2)[0]
    case = dict(cases[0], standard_normal=[1,-2,.75])
    p,yaw,_ = observation(case, "gauss5_10")
    np.testing.assert_allclose(np.subtract(p,case["center"]), [.005,-.01,0])
    assert yaw == pytest.approx(case["yaw"]+7.5)

@pytest.mark.parametrize("name,radius,angle",[
    ("joint1_5",1,5), ("joint2_5",2,5), ("joint2_10",2,10)])
def test_joint_design_points(name,radius,angle):
    case = dict(center=[.22,0,.012], yaw=355., direction=[.6,.8], sign=1)
    center,yaw,age = observation(case,name)
    assert np.linalg.norm(np.subtract(center,case["center"]))*1000 == pytest.approx(radius)
    assert fold(yaw-case["yaw"]) == angle and age == 0


def test_heldout_reader_rejects_missing_rows(tmp_path):
    from phase2_stats import read
    (tmp_path/"protocol.json").write_text(json.dumps({"cases":[{"id":0}],"conditions":["xy1"]}))
    (tmp_path/"episodes.jsonl").write_text("")
    with pytest.raises(ValueError, match="Incomplete"):
        read(tmp_path)


def test_no_pose_or_force_in_vision_controller_input():
    from so101_feedback.simulation import FKBridge
    env = TrialEnv()
    bridge = FKBridge(env.model)
    before = bridge.read(env)
    env.data.qpos[6:9] += [.1, .01,.03]
    env.tracker.held_seconds = 1.
    env.contacts = lambda: pytest.fail("Sensor packet requested privileged contacts")
    after = bridge.read(env)
    for key in vars(before):
        np.testing.assert_array_equal(getattr(before,key),getattr(after,key))
