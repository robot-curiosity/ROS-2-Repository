"""M8: dev's new grab as the baseline, and the wrist turned to the item (SIM ONLY)."""
import math

import pytest

from dev_snapshot import arm_logic as al
from grasp_bench import baseline_dev as bd
from grasp_bench import dev_wrist as dw
from grasp_bench import objects as ob

try:
    from grasp_bench import scene
    HAVE_MODEL = scene.available()
except ImportError:
    scene = None
    HAVE_MODEL = False

needs_model = pytest.mark.skipif(
    not HAVE_MODEL, reason='run research/fetch_models.sh first')


def cfg():
    return bd.pick_config(bd.load_arm_params())


def test_baseline_reads_the_pinned_robot_yaml():
    params = bd.load_arm_params()
    assert params['gripper_open'] == 100.0
    base = bd.DevBaseline()
    assert base.cfg.reach_tolerance == params['reach_tolerance']
    assert base.pick_cfg.jaw_offset == al.PickConfig().jaw_offset == 0.05
    assert base.pick_cfg.gripper_open == 100.0


def test_pinned_pick_sequence_is_the_new_grab():
    names = [n for n, _ in al.SEQUENCES['pick']]
    assert names[-1] == 'carry' and 'stow' not in names
    assert al.SEQUENCES['pick'][0] == ('hover', 'open')


def test_footprint_of_round_and_long_items():
    spec = ob.OBJECTS['bottle_lying']          # long axis = yaw + 90 degrees
    ex, ey = dw.footprint(spec, 0.0)
    assert ey > 3 * ex                          # lies along y
    ex, ey = dw.footprint(spec, math.pi / 2)
    assert ex > 3 * ey
    ex, ey = dw.footprint(ob.OBJECTS['paper_ball'], 0.7)
    assert ex == ey
    ex, ey = dw.footprint(ob.OBJECTS['flat_wrapper'], 0.0)
    assert ex > ey


def test_box_snaps_to_an_axis_or_does_not_turn():
    assert dw.axis_from_box(0.20, 0.06) == 0.0
    assert dw.axis_from_box(0.06, 0.20) == pytest.approx(math.pi / 2)
    assert dw.axis_from_box(0.10, 0.09) is None         # diagonal or round


def test_wrap_roll_stays_in_half_turn():
    for want in range(-360, 361, 15):
        for bearing in range(-90, 91, 30):
            roll = dw.wrap_roll(want, bearing)
            assert -90.0 <= roll < 90.0
            assert (bearing + roll - want) % 180.0 == pytest.approx(
                0.0, abs=1e-9) or (bearing + roll - want) % 180.0 == \
                pytest.approx(180.0, abs=1e-9)


def test_no_axis_gives_dev_poses_unchanged():
    for off in dw.OFFSETS:
        poses, why, roll = dw.plan_rolled_poses(0.45, 0.05, None, cfg(), off)
        ref, _ = al.plan_pick_poses(0.45, 0.05, cfg())
        assert poses == ref and roll == 0.0


def test_roll_changes_only_the_wrist_roll_of_three_poses():
    ref, _ = al.plan_pick_poses(0.45, 0.0, cfg())
    poses, why, roll = dw.plan_rolled_poses(
        0.45, 0.0, math.radians(30), cfg(), 'radial')
    assert poses is not None and roll != 0.0
    for name in ('pre_grasp', 'grasp', 'lift'):
        assert poses[name][4] == roll
        assert poses[name][:4] == ref[name][:4]
        assert poses[name][5] == ref[name][5]


def test_closing_offset_moves_the_aim_point_along_the_closing_axis():
    poses, _, roll = dw.plan_rolled_poses(
        0.45, 0.0, 0.0, cfg(), 'closing')            # long axis along x
    # closing heading is +y or -y; the radial roll would be about +-90 too,
    # but the pan must differ from dev's (the aim point left the x axis).
    assert abs(abs(roll) - 90.0) < 40.0
    assert abs(poses['grasp'][0]) > 5.0


def test_outside_the_zone_is_refused():
    for off in dw.OFFSETS:
        poses, why, _ = dw.plan_rolled_poses(0.80, 0.0, 0.3, cfg(), off)
        assert poses is None and 'outside pick zone' in why


def test_modes_and_offsets_are_checked():
    with pytest.raises(ValueError):
        dw.DevWrist('nope')
    with pytest.raises(ValueError):
        dw.DevWrist('oracle', 'sideways')
    assert dw.DevWrist('box', 'radial').name == 'dev_wrist_box_radial'


def test_estimate_is_the_truth_for_the_oracle_and_none_for_round_items():
    ep = ob.sample_episode(1000, 'bottle_lying', 0)
    assert dw.long_axis_estimate('oracle', ep) == pytest.approx(
        ep.yaw + math.pi / 2)
    ball = ob.sample_episode(1000, 'paper_ball', 0)
    assert dw.long_axis_estimate('oracle', ball) is None
    assert dw.long_axis_estimate('box', ball) is None


@needs_model
def test_closing_heading_matches_the_model():
    from grasp_bench import ik
    for x, y, deg in ((0.45, 0.0, 0), (0.45, 0.10, 30), (0.50, -0.15, -60)):
        poses, _, _ = dw.plan_rolled_poses(
            x, y, math.radians(deg), cfg(), 'closing')
        _, _, c = ik.frame(poses['grasp'][:5])
        heading = math.degrees(math.atan2(c[1], c[0]))
        diff = (heading - (deg + 90) + 90) % 180 - 90
        assert abs(diff) < 2.0


@needs_model
def test_a_lying_bottle_at_zero_error_is_picked_more_often_with_the_wrist():
    """A smoke test on a few seeds, not a result."""
    from dev_snapshot import arm_logic
    from grasp_bench import sim as gs
    wins = {'dev_baseline': 0, 'dev_wrist_oracle': 0}
    for seed in (1000, 1001, 1002, 1003):
        for name in wins:
            ep = ob.sample_episode(seed, 'bottle_lying', 0)
            ep = ep.__class__(**{**ep.__dict__, 'obj_friction': 1.0})
            sim = gs.GraspSim(ep, arm_logic.DEFAULT_POSES['stow'])
            policy = (bd.DevBaseline() if name == 'dev_baseline'
                      else dw.DevWrist('oracle'))
            info = policy.run(sim)
            if info.get('attempted') and int(sim.judge()['success']):
                wins[name] += 1
    assert wins['dev_wrist_oracle'] >= wins['dev_baseline']
