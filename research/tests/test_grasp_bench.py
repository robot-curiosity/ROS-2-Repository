"""grasp_bench: randomization, statistics and (when the model is fetched) physics."""
import math

import pytest

from grasp_bench import metrics as mt
from grasp_bench import objects as ob
from grasp_bench import scene


def test_same_seed_same_episode():
    a = ob.sample_episode(1000, 'can_lying', 2)
    b = ob.sample_episode(1000, 'can_lying', 2)
    assert a == b
    assert a != ob.sample_episode(1001, 'can_lying', 2)


def test_episode_ranges_and_error_magnitude():
    for name in ob.OBJECT_NAMES:
        for err in ob.POSITION_ERRORS_CM:
            ep = ob.sample_episode(2000, name, err)
            assert ob.ZONE_X[0] <= ep.x <= ob.ZONE_X[1]
            assert abs(ep.y) <= ob.ZONE_ABS_Y
            assert 0.3 <= ep.obj_friction <= 1.2
            assert 0.7 <= ep.torque_scale <= 1.0
            seen = math.hypot(ep.est_x - ep.x, ep.est_y - ep.y)
            assert seen == pytest.approx(err / 100.0, abs=1e-9)


def test_rest_height_and_widths():
    can = ob.OBJECTS['can_upright']
    assert can.rest_z == pytest.approx(0.0605)
    assert ob.OBJECTS['can_lying'].rest_z == pytest.approx(0.033)
    assert ob.OBJECTS['paper_ball'].grasp_widths() == (0.07,)
    assert max(ob.OBJECTS['bottle_lying'].grasp_widths()) == pytest.approx(0.205)


def test_seed_sets_do_not_overlap():
    assert not set(ob.TUNE_SEEDS) & set(ob.TEST_SEEDS)


def test_wilson_interval():
    lo, hi = mt.wilson(0, 80)
    assert lo == 0.0 and 0.04 < hi < 0.06
    lo, hi = mt.wilson(40, 80)
    assert lo < 0.5 < hi
    assert all(math.isnan(v) for v in mt.wilson(0, 0))


def test_summary_counts():
    rows = [{'object': 'a', 'err_cm': 0, 'success': s, 'attempted': 1,
             'lifted': s, 'floor_contact': 0, 'floor_hard': 0, 'time_s': 10}
            for s in (1, 0, 0, 0)]
    out = mt.summarize(rows)
    assert out['overall']['successes'] == 1
    assert out['by_object']['a']['trials'] == 4
    assert 'ALL' in mt.format_table(out)


needs_model = pytest.mark.skipif(
    not scene.available(), reason='run research/fetch_models.sh first')


@needs_model
def test_scene_compiles_and_arm_reaches_dev_ik_point():
    mujoco = pytest.importorskip('mujoco')
    from dev_snapshot import arm_logic as al
    import numpy as np
    ep = ob.sample_episode(1000, 'can_upright', 0)
    model = scene.build(ep)
    data = mujoco.MjData(model)
    poses, _ = al.plan_pick_poses(0.40, 0.0)
    data.qpos[:6] = np.radians(poses['grasp'])
    mujoco.mj_forward(model, data)
    site = data.site_xpos[model.site('gripperframe').id]
    # Dev (22d5af4): the frame goes jaw_offset (5 cm) short of the target, at
    # ik_grasp_height 0.012 m.
    cfg = al.PickConfig()
    assert site[0] == pytest.approx(0.40 - cfg.jaw_offset, abs=0.005)
    assert site[2] == pytest.approx(cfg.grasp_height, abs=0.005)


@needs_model
def test_judge_scores_an_object_carried_to_the_gripper():
    """The scorer says success for an object that is up at the gripper."""
    from dev_snapshot import arm_logic as al
    from grasp_bench import sim as gs
    ep = ob.sample_episode(1000, 'paper_ball', 0)
    sim = gs.GraspSim(ep, al.DEFAULT_POSES['stow'])
    floor_z = sim.rest_z
    site = sim.data.site_xpos[sim.site].copy()
    sim.set_object(site, [1, 0, 0, 0])
    sim.rest_z = floor_z
    result = sim.score()
    assert result['success'] == 1 and result['rise_final_m'] >= 0.10


@needs_model
def test_judge_scores_an_object_left_on_the_floor():
    from dev_snapshot import arm_logic as al
    from grasp_bench import sim as gs
    ep = ob.sample_episode(1000, 'paper_ball', 0)
    sim = gs.GraspSim(ep, al.DEFAULT_POSES['stow'])
    result = sim.judge()
    assert result['success'] == 0 and result['max_rise_m'] < 0.01


@needs_model
def test_jaws_hold_a_lying_can_in_mid_air():
    """Physics check: the jaws can hold something (so a 0 is not a bug)."""
    from grasp_bench import hold_check
    assert len(hold_check.held_placements('can_lying')) >= 3
