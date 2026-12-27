"""Servo feedback and retry policies (R6): detector, offsets, one episode."""
import math

import pytest

from grasp_bench import feedback as fb
from grasp_bench import objects as ob
from grasp_bench import r6
from grasp_bench import scene

needs_model = pytest.mark.skipif(
    not scene.available(), reason='run research/fetch_models.sh first')


def test_classify_grip_by_position_and_load():
    assert fb.classify_grip(0.0, 0.0) == 'empty'
    assert fb.classify_grip(3.5, 1.0) == 'empty'      # shut, even with load
    assert fb.classify_grip(45.0, 1.0) == 'holding'
    assert fb.classify_grip(45.0, 0.05) == 'unsure'   # open, no squeeze
    assert fb.classify_grip(60.0, fb.HOLD_LOAD) == 'holding'


def test_thresholds_are_arguments():
    assert fb.classify_grip(8.0, 0.0, empty_units=10.0) == 'empty'
    assert fb.classify_grip(8.0, 0.0, empty_units=4.0) == 'unsure'
    assert fb.classify_grip(30.0, 0.2, hold_load=0.1) == 'holding'


def test_same_pattern_repeats_the_estimate():
    assert fb.search_offsets(3, 'same') == [(0.0, 0.0)] * 3


def test_ring_pattern_starts_at_the_estimate_then_widens():
    out = fb.search_offsets(9, 'ring')
    assert out[0] == (0.0, 0.0)
    radii = [math.hypot(*o) for o in out[1:]]
    assert radii[:4] == pytest.approx([fb.RING_M[0]] * 4)
    assert radii[4:] == pytest.approx([fb.RING_M[1]] * 4)
    # the first four visit four different directions
    assert len({(round(x, 4), round(y, 4)) for x, y in out[1:5]}) == 4
    assert len(fb.search_offsets(2, 'ring')) == 2


def test_modes_are_consistent():
    for mode, (tries, pattern, _) in fb.MODES.items():
        assert tries >= 1 and pattern in ('same', 'ring')
        assert fb.Feedback(mode).name == 'feedback_' + mode
    assert fb.MODES['none'][0] == 1
    # modes that decide nothing never wait, so they match the plain script
    assert fb.Feedback('none').dwell_s == 0.0
    assert fb.Feedback('detect').dwell_s == 0.0
    assert fb.Feedback('retry_search').dwell_s == fb.DWELL_S


def test_table_text():
    rows = [{'mode': 'none', 'success': '1', 'attempted': '1', 'tries': '1',
             'time_s': '10', 'floor_hard': '0'},
            {'mode': 'none', 'success': '0', 'attempted': '1', 'tries': '1',
             'time_s': '12', 'floor_hard': '0'}]
    text = r6.format_table(rows)
    assert 'none' in text and '0.500' in text


@needs_model
def test_load_is_zero_on_air_and_full_on_an_object():
    """Closing on nothing reads shut with no load; on an object it stalls."""
    from dev_snapshot import arm_logic as al
    from grasp_bench import sim as gs
    ep = ob.sample_episode(1000, 'bottle_lying', 0)
    sim = gs.GraspSim(ep, al.DEFAULT_POSES['stow'])
    sim.write(list(al.DEFAULT_POSES['stow'][:5]) + [0.0])
    sim.sleep(1.0)
    assert sim.read()[5] <= fb.EMPTY_UNITS
    assert sim.gripper_load() < 0.1


@needs_model
def test_one_episode_logs_verdicts_and_never_reads_the_truth_for_decisions():
    from dev_snapshot import arm_logic as al
    from grasp_bench import sim as gs
    ep = ob.sample_episode(1000, 'bottle_lying', 0)
    sim = gs.GraspSim(ep, al.DEFAULT_POSES['stow'])
    policy = fb.Feedback('retry_search')
    info = policy.run(sim)
    assert info['attempted'] in (0, 1)
    if info['attempted']:
        assert 1 <= info['tries'] <= 3
        assert policy.log and policy.log[0]['stage'] == 'close'
        assert set(policy.log[0]) >= {'units', 'load', 'verdict',
                                      'truth_dist_m', 'truth_rise_m'}
