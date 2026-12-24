import numpy as np
import pytest

from goals import Detection, TableEnv, reachable, episode, sample
from goal_bandit import ACTIONS, learn
from face_alignment import FaceEnv
from so101_feedback.controller import FixedPlacement
from so101_rl_v31.env import ControllerEnv


def test_reset_keeps_original_home_and_moves_only_cube():
    env = TableEnv()
    original = ControllerEnv()
    env.reset(seed=1)
    original.reset(seed=1)
    np.testing.assert_array_equal(env.data.qpos, original.data.qpos)
    env.reset(seed=1, options={"center_m": [.2, -.08, .012]})
    np.testing.assert_array_equal(env.data.qpos[:6], original.data.qpos[:6])
    np.testing.assert_allclose(env.obj[:2], [.2, -.08], atol=1e-10)
    assert env.initial_height == env.obj[2]
    assert env._potential == env._state_potential()


def test_detection_contract():
    p = [.25, 0, .012]
    assert Detection(p, "arm_base", 1, "a").placement(1.01, "a") == FixedPlacement()
    for center, frame, t, cal in [
        (p, "camera", 1, "a"), (p, "arm_base", 1.1, "a"),
        (p, "arm_base", .8, "a"), (p, "arm_base", 1, "b"),
        ([250, 0, 12], "arm_base", 1, "a"), ([.25, np.nan, .012], "arm_base", 1, "a"),
        ([.25, 0, .02], "arm_base", 1, "a")]:
        with pytest.raises(ValueError):
            Detection(center, frame, t, cal).placement(1, "a")


def test_sampling_and_reach():
    env = TableEnv()
    cases, rejected = sample(env, 87, 4)
    assert sample(env, 87, 4) == (cases, rejected)
    assert reachable(env.ik, FixedPlacement())
    assert not reachable(env.ik, FixedPlacement([.33, .095, .012]))
    assert all(reachable(env.ik, FixedPlacement(p)) for p in cases)


def test_policy_tie_and_collision():
    rows = [dict(estimate_m=[.2, .08, .012], residual=a, success=True,
                 collisions={"table/palm": 1} if i == 0 else {}) for i,a in enumerate(ACTIONS)]
    assert learn(rows)["left"]["action"] == ACTIONS[1]
    rows[0]["collisions"] = {}
    assert learn(rows)["left"]["action"] == ACTIONS[0]


def test_face_alignment_and_scoring():
    env = FaceEnv()
    p = [.2, .08, .012]
    q, error = env.face_ik.solve([.2, .08, .022], env.data.qpos)
    assert abs(q[4]) > .3 and error < .001
    assert abs(env.face_ik.data.site("pinch").xmat.reshape(3, 3)[0, 1]) < .01
    row = episode(env, [.25, 0, .012], [.25, 0, .012])
    assert row["success"] and row["peak_lift_mm"] >= 30
    assert row["error_mm"] < 1 and not row["collisions"]
