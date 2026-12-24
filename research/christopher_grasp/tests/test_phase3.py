import copy
import numpy as np
import pytest

from phase3.camera import capture
from phase3.planner import propose, Grasp
from phase3.world import build, start, library, retreat, attempt
from phase3.recovery import empty, diverse, relative, learn, rollout
from phase3.screen import execute


def test_rectangle_and_invalid_masks():
    m = np.zeros((256, 256), np.uint8)
    assert propose(m) == {}
    with pytest.raises(ValueError):
        propose(m + 2)
    m[100:140, 120:140] = 1
    plans = propose(m)
    for name in ("geometry", "pca", "short", "core"):
        g = plans[name][0]
        assert abs(g.yaw) < 1 and abs(g.width - 20) < 1
        assert np.linalg.norm(np.subtract(g.xy, [129.5, 119.5])) < 2
    assert plans["short"][0].point == pytest.approx([0.2365, -0.0085, 0.012])
    m[:, 0:5] = 1
    assert propose(m) == {}


def test_mask_history_and_jaw_rule():
    m = np.zeros((256, 256), np.uint8)
    m[100:144, 120:140] = 1
    plans = propose(m)
    center = plans["pca"][0].xy
    first = plans["geometry"][0]
    assert diverse(plans, center, [relative(first, center)]) != first
    assert empty(-0.15) and not empty(-0.125)


def test_camera_and_physics():
    for c in library(33001, 6)[0]:
        e = build(c)
        start(e, c)
        clean = capture(e, "clean", 0)
        assert clean.sum() > 100
        np.testing.assert_array_equal(clean, capture(e, "delay80", 0))
        assert capture(e, "occluded", 0).sum() < clean.sum()
        assert len(e.parts) == (2 if c["kind"] in ("elbow", "bottle") else 1)
        assert e.model.body("object").mass[0] * 1000 == pytest.approx(c["mass_g"])
        assert execute(e, Grasp((250, 125), 0, 20, 0))["reason"] == "workspace"
        e.close()


def test_failure_retains_world_and_reobserves():
    c = library(33002, 1)[0][0]
    env = build(c)
    start(env, c)
    original = env.obj.copy()
    mask = capture(env, "offset15", c["noise_seed"])
    result = attempt(env, propose(mask)["geometry"][0])
    assert empty(result["jaw"]) and not result["success"]
    t = env.data.time
    after = env.obj.copy()
    env.reset = lambda **kw: pytest.fail("Retry reset physical state")
    retreat(env)
    assert env.data.time > t
    assert np.linalg.norm(env.obj - original) > 0.001
    assert np.linalg.norm(env.obj - after) < 0.002
    assert capture(env, "clean", 1).sum() > 100


def test_q_backup_and_no_oracle_action():
    def step(ok):
        return dict(
            success=ok,
            reason="held" if ok else "no_pad",
            elapsed_s=6.0,
            jaw=0.05 if ok else -0.15,
            empty=not ok,
            collisions={},
        )

    last = dict(
        depth=3, state="3-near", choices={"repeat": step(False), "diverse": step(True)}
    )
    middle = dict(
        depth=2,
        state="2-far",
        choices={
            "repeat": step(False),
            "diverse": dict(
                step(False), next=last, after_retreat_s=12.0, after_collisions={}
            ),
        },
    )
    first = dict(
        depth=1,
        state="start",
        choices={
            "repeat": dict(
                step(False), next=middle, after_retreat_s=8.0, after_collisions={}
            )
        },
    )
    tree = dict(id=0, kind="box", condition="mixed", root=first)
    q = learn([tree])
    assert q["2-far"]["action"] == "diverse"
    assert rollout(tree, "learned", q, 3)["success"]
    assert not rollout(tree, "learned", q, 2)["success"]
    previous = rollout(tree, "learned", q, 3)["path"]
    first["choices"]["repeat"]["success"] = True
    assert rollout(tree, "learned", q, 3)["path"] == previous


def test_session_freshness_and_budget():
    from phase3.runtime import MaskSession

    m = np.zeros((256, 256), np.uint8)
    m[100:144, 120:140] = 1
    session = MaskSession("track", "cal")

    def plan(t):
        return session.propose(
            [(t, m), (t - 0.02, m)], track="track", calibration="cal", now=t + 0.01
        )

    with pytest.raises(ValueError):
        session.propose([(1, m)], track="track", calibration="cal", now=1.2)
    for i in (1, 2, 3):
        plan(i)
        with pytest.raises(ValueError):
            plan(i)
        result = session.observe_jaw(-0.15, now=i + 0.5)
        assert result == ("reobserve" if i < 3 else "stop_unverified")
        with pytest.raises(ValueError):
            plan(i)
    with pytest.raises(ValueError):
        plan(4)


def test_fusion_preserves_constant_bias_and_averages_jitter():
    from phase3.runtime import decide

    m = np.zeros((256, 256), np.uint8)
    m[111:145, 114:137] = 1
    g, _ = decide([m], [])
    biased, _ = decide([np.roll(m, 5, axis=1)] * 5, [])
    fused, _ = decide([np.roll(m, dx, axis=1) for dx in (5, -5, 2, -2, 0)], [])
    assert biased.xy[0] - g.xy[0] == pytest.approx(5, abs=0.001)
    assert fused.xy == pytest.approx(g.xy, abs=0.001)


def test_runtime_matches_reference_burst_and_single_cap():
    from phase3.runtime import decide, select, fuse

    m = np.zeros((256, 256), np.uint8)
    m[100:144, 120:140] = 1
    m[125:144, 120:156] = 1
    frames = [np.roll(m, j, axis=1) for j in (0, 2, 5, -4, -6)]
    assert decide(frames, [])[0] == fuse([select(x) for x in frames])
    tree = dict(
        id=0,
        kind="box",
        condition="clean",
        root=dict(
            depth=1,
            choices={
                "repeat": dict(
                    jaw=-0.15,
                    empty=True,
                    success=False,
                    elapsed_s=6.0,
                    reason="one_pad",
                    collisions={},
                    after_retreat_s=8.0,
                )
            },
        ),
    )
    row = rollout(tree, "single", {}, 3)
    assert row["budget"] == 3 and row["attempts"] == 1 and row["elapsed_s"] == 6.0
