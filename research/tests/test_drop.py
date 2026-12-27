"""M7: bag layout, stage counting, and one physical drop per bag variant."""
import json

import numpy as np
import pytest

from grasp_bench import drop
from grasp_bench import drop_run
from grasp_bench import drop_table as dt
from grasp_bench import objects as ob
from grasp_bench import scene

needs_model = pytest.mark.skipif(
    not scene.available(), reason='run research/fetch_models.sh first')


def test_bag_boxes_enclose_the_mouth_and_start_at_the_floor():
    lay = drop.DropLayout()
    boxes = {n: (c, h) for n, c, h in drop.bag_geoms(lay)}
    assert set(boxes) == {'bag_plate', 'bag_front', 'bag_rear', 'bag_left',
                          'bag_right'}
    centre, half = boxes['bag_plate']
    # a solid slab from the floor to the bag bottom (a thin plate tunnels)
    assert centre[2] - half[2] == pytest.approx(0.0)
    assert centre[2] + half[2] == pytest.approx(lay.rim_z - lay.depth)
    for name in ('bag_front', 'bag_rear', 'bag_left', 'bag_right'):
        c, h = boxes[name]
        assert c[2] + h[2] == pytest.approx(lay.rim_z)
    front = boxes['bag_front'][0][0] - boxes['bag_front'][1][0]
    rear = boxes['bag_rear'][0][0] + boxes['bag_rear'][1][0]
    assert front - rear == pytest.approx(lay.inner)


def test_default_bag_stays_clear_of_the_arm_shelf():
    lay = drop.DropLayout()
    rear_face = lay.mouth_x - lay.inner / 2 - lay.wall
    shelf_front = scene.MOUNT[0] + scene.SHELF_HALF[0]
    assert rear_face > shelf_front + 0.05


def row(**kw):
    base = {'route': 1, 'held_lift': 1, 'held_carry': 1, 'in_bag': 1,
            'no_hard': 1, 'miss': '', 'variant': 'hard', 'object': 'can',
            'obj_mu': '1.0', 'pairs_json': '{}'}
    base.update(kw)
    return {k: str(v) for k, v in base.items()}


def test_stages_are_cumulative_and_out_of_all_requests():
    rows = [row(), row(no_hard=0), row(in_bag=0, miss='rolled_out'),
            row(held_carry=0, in_bag=1),     # fell in transit, landed inside
            row(held_lift=0, held_carry=0, in_bag=0, no_hard=0),
            row(route=0, held_lift=0, held_carry=0, in_bag=0, no_hard=0)]
    n, counts = dt.stage_counts(rows)
    assert n == 6
    assert counts == [5, 4, 3, 2, 1]
    assert dt.misses(rows) == {'rolled_out': 1}
    assert dt.dropped_in_transit(rows) == 1


def test_pair_table_keeps_peak_force_and_depth():
    a = row(pairs_json=json.dumps({'bag-litter': [10.0, 0.002, 5]}))
    b = row(pairs_json=json.dumps({'bag-litter': [30.0, 0.001, 7],
                                   'arm-mast': [2.0, 0.0, 1]}))
    text = dt.pair_table([a, b])
    assert '| bag-litter | 2 | 30.0 | 2.0 |' in text
    assert 'arm-mast' in text


def test_job_list_is_all_requests():
    class Args:
        friction = '0.3,1.0'
        variants = 'none,hard'
        above = '0.04,0.08'
        aim_dx = '0.0'
        open_speed = '100'
        open_to = '100'
        carry_speed = '30'
        via_up = '0.0'
    jobs = drop_run.build_jobs(Args, ob.TEST_SEEDS[:2])
    assert len(jobs) == 2 * 2 * 7 * 4 * 2 * 2


def test_carry_options_multiply_the_jobs_and_default_to_run_1():
    from grasp_bench import scripted as sc

    class Args:
        friction = '1.0'
        variants = 'hard'
        above = '0.04'
        aim_dx = '0.0'
        open_speed = '100'
        open_to = '100'
        carry_speed = '10,30,60'
        via_up = '0.0,0.1'
    jobs = drop_run.build_jobs(Args, ob.TEST_SEEDS[:1])
    assert len(jobs) == 3 * 2 * 7 * 4
    assert drop.DropParams().carry_deg_s == sc.MOVE_DEG_S
    assert drop.DropParams().via_up == 0.0


@needs_model
@pytest.mark.parametrize('variant', ['hard', 'soft'])
def test_item_released_over_the_bag_stays_above_the_bag_bottom(variant):
    """Regression: static bag geoms moved after compile never collided, and a
    thin plate let the item tunnel through to the floor."""
    ep = ob.sample_episode(2000, 'paper_ball', 0)
    lay = drop.DropLayout()
    sim = drop.DropSim(ep, drop.stow_pose(), lay, variant)
    sim.show_bag()
    sim.set_object([lay.mouth_x, lay.mouth_y, lay.rim_z + 0.12],
                   [1.0, 0.0, 0.0, 0.0])
    sim.start_log()
    sim.sleep(2.0)
    x, y, z = sim.object_pos()
    bottom = lay.rim_z - lay.depth
    assert z > bottom + 0.02
    assert sim.in_mouth_xy() and sim.entered
    assert 'bag-litter' in sim.pairs


@needs_model
def test_without_a_bag_the_item_reaches_the_floor_and_the_bag_is_parked():
    ep = ob.sample_episode(2000, 'paper_ball', 0)
    lay = drop.DropLayout()
    sim = drop.DropSim(ep, drop.stow_pose(), lay, 'none')
    sim.set_object([lay.mouth_x, lay.mouth_y, 0.3], [1.0, 0.0, 0.0, 0.0])
    sim.sleep(2.0)
    assert sim.object_pos()[2] == pytest.approx(0.035, abs=0.01)
    hard = drop.DropSim(ep, drop.stow_pose(), lay, 'hard')
    assert hard.bag_ids and not np.any(hard.data.geom_xpos[hard.bag_ids][:, 2] > -1)
    hard.show_bag()
    assert np.all(hard.data.geom_xpos[hard.bag_ids][:, 2] > 0)


@needs_model
def test_one_full_request_runs_and_reports_every_stage():
    from grasp_bench import scripted as sc
    from dataclasses import replace
    ep = replace(ob.sample_episode(2001, 'bottle_lying', 0), obj_friction=1.0)
    sim = drop.DropSim(ep, drop.stow_pose(), drop.DropLayout(), 'hard')
    res = drop.run_drop(sim, sc.load_tuned('yaw_aligned'),
                        drop.DropParams(variant='hard'))
    assert res['route'] == 1
    for key in ('held_lift', 'held_carry', 'in_bag', 'no_hard'):
        assert res[key] in (0, 1)
    assert res['held_lift'] == 1       # fixed seed, a known holder
    assert res['in_bag'] == 1


@needs_model
def test_carry_move_notes_when_the_item_lets_go_and_keeps_the_arm_link_pairs():
    """Run 2: a ball placed far from the gripper is 'lost' on the first step."""
    ep = ob.sample_episode(2001, 'paper_ball', 0)
    sim = drop.DropSim(ep, drop.stow_pose(), drop.DropLayout(), 'hard')
    sim.set_object([0.9, 0.5, 0.5], [1.0, 0.0, 0.0, 0.0])
    cur = list(sim.last_command())
    drop.carry_move(sim, cur, 30.0)
    assert sim.lost_at is not None and 0.0 < sim.lost_at <= 1.0
    assert isinstance(sim.arm_links, dict)


def test_run3_options_default_to_run_2_and_multiply_the_jobs():
    class Args:
        friction = '1.0'
        variants = 'hard'
        above = '0.04'
        aim_dx = '0.0'
        open_speed = '100'
        open_to = '100'
        carry_speed = '30'
        via_up = '0.0'
        pitch = '0,60,75'
        bag_early = '0,1'
    assert drop.DropParams().pitch == 0.0 and drop.DropParams().bag_early == 0
    assert len(drop_run.build_jobs(Args, ob.TEST_SEEDS[:1])) == 3 * 2 * 7 * 4


@needs_model
def test_forced_release_pitch_is_the_only_one_tried():
    lay = drop.DropLayout()
    q, pitch = drop.release_pose_pitch(lay, drop.DropParams(pitch=60.0))
    assert q is None or pitch == 60.0
    auto_q, auto_pitch = drop.release_pose_pitch(lay, drop.DropParams())
    assert auto_pitch in (90, 75, 60, 45, 30) or auto_q is None
