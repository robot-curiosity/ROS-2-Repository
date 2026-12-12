"""Item 49: safe defaults for the open review findings (docs/reviews/SUMMARY.md)."""
import math
import os

import yaml

from trash_vision import behavior_logic as bl
from trash_vision import drive_logic as dl
from trash_vision import replay_logic as rp
from trash_vision import safety_logic as sfl
from trash_vision import sonar_scheduler as ss
from trash_vision import ultrasonic_logic as ul

CLEAR = [math.inf] * 2
NEAR = [0.1, 0.1]
CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config', 'robot.yaml')


def _stage():
    s = sfl.SafetyStage()
    s.note_update(0.0)
    return s


# Finding #4: required front sonars.

def test_front_sonars_required_by_default():
    assert sfl.DEFAULTS['safety_required_sonars'] == ['front_1', 'front_2']


def test_required_sonar_never_reported_is_a_fault():
    stamps = {'front_1': 0.0, 'rear_1': 0.0}  # front_2 never reported
    assert not sfl.required_sonars_ok(['front_1', 'front_2'], stamps, 0.5, 2.0)
    stamps['front_2'] = 0.4
    assert sfl.required_sonars_ok(['front_1', 'front_2'], stamps, 0.5, 2.0)


def test_required_sonar_stale_is_a_fault():
    stamps = {'front_1': 0.0, 'front_2': 3.0}
    assert not sfl.required_sonars_ok(['front_1', 'front_2'], stamps, 3.0, 2.0)


def test_required_list_empty_entry_means_none_and_unknown_name_stops():
    assert sfl.required_list(['']) == []
    assert sfl.required_list('front_1, front_2') == ['front_1', 'front_2']
    assert sfl.required_sonars_ok([''], {}, 1.0, 2.0)
    assert not sfl.required_sonars_ok(['front_9'], {'front_1': 1.0}, 1.0, 2.0)


def test_safety_stage_stops_with_named_reason_when_required_missing():
    s = _stage()
    assert s.apply(0.05, 0.3, 0.2, math.inf, True, False) == (0.0, 0.0)
    assert s.reason == 'required_sonar_missing'
    # Default argument keeps old callers (sim, sweep) unchanged.
    s = _stage()
    lin, _ = s.apply(0.05, 0.3, 0.0, math.inf, True)
    assert lin > 0.0


def test_replay_stops_without_front_sonars():
    events = [{'t': 0.0, 'topic': '/ultrasonic/rear_1',
               'data': {'range': 2.0}}]
    events += [{'t': 0.1 * i, 'topic': '/behavior/state',
                'data': {'data': 'SEARCH'}} for i in range(1, 4)]
    out = rp.replay(events)
    assert out
    assert all(r['linear'] == 0.0 and r['angular'] == 0.0 for r in out)
    assert any(r['safety'] == 'required_sonar_missing' for r in out)


# Finding #12: reverse out when boxed in during SEARCH.

def test_boxed_in_search_backs_out_after_timeout():
    m = bl.BehaviorMachine({'search_pattern': 'spin'})
    t = 0.0
    while t < 1.9:
        c = m.step(t, None, NEAR, CLEAR, NEAR, NEAR)
        assert (c.linear, c.angular) == (0.0, 0.0)
        assert m.state == bl.SEARCH
        t += 0.1
    m.step(2.05, None, NEAR, CLEAR, NEAR, NEAR)
    assert m.state == bl.RECOVER
    assert m.reason == 'boxed_in'
    c = m.step(2.15, None, NEAR, CLEAR, NEAR, NEAR)
    assert c.linear < 0.0 and c.angular == 0.0


def test_boxed_in_reverse_still_stops_for_rear_obstacle():
    m = bl.BehaviorMachine({'search_pattern': 'spin'})
    for i in range(25):
        m.step(i * 0.1, None, NEAR, NEAR, NEAR, NEAR)
    c = m.step(2.6, None, NEAR, NEAR, NEAR, NEAR)
    assert c.linear >= 0.0  # never reverses into the rear obstacle


def test_boxed_in_timer_resets_when_a_side_clears():
    m = bl.BehaviorMachine({'search_pattern': 'spin'})
    m.step(0.0, None, NEAR, CLEAR, NEAR, NEAR)
    m.step(1.5, None, NEAR, CLEAR, CLEAR, CLEAR)  # sides clear: spins
    m.step(3.0, None, NEAR, CLEAR, NEAR, NEAR)
    assert m.state == bl.SEARCH


def test_boxed_in_reverse_can_be_disabled():
    m = bl.BehaviorMachine({'search_pattern': 'spin',
                            'boxed_in_reverse_after': 0.0})
    for i in range(50):
        c = m.step(i * 0.1, None, NEAR, CLEAR, NEAR, NEAR)
    assert m.state == bl.SEARCH and (c.linear, c.angular) == (0.0, 0.0)


# Finding #11: never-heard rear sonar blocks reversing.

def test_missing_rear_reads_blocked_and_recover_does_not_back_up():
    rear = ss.apply_staleness(ul.REAR_NAMES, {}, {}, 1.0, 2.0,
                              missing_value=0.0)
    assert rear == [0.0, 0.0]
    m = bl.BehaviorMachine()
    m._enter(bl.RECOVER, 0.0)
    c = m.step(0.1, None, CLEAR, rear)
    assert c.linear == 0.0 and m.state == bl.SEARCH


def test_staleness_default_still_treats_missing_as_not_installed():
    assert ss.apply_staleness(['a'], {}, {}, 1.0, 2.0) == [math.inf]
    assert bl.DEFAULTS['recover_requires_rear'] is True


# Finding #2: sonar firing order.

def test_front_priority_order_fires_front_pair_after_each_other_sensor():
    order = ss.firing_order(ul.SENSOR_NAMES, ss.FRONT_PRIORITY)
    assert order[:3] == ['front_1', 'front_2', 'rear_1']
    assert len(order) == 18
    for name in ul.SENSOR_NAMES:
        assert name in order
    # Never the same sensor twice in a row (each gets a settle gap).
    assert all(a != b for a, b in zip(order, order[1:] + order[:1]))


def test_round_robin_is_unchanged_and_bad_mode_raises():
    assert ss.firing_order(ul.SENSOR_NAMES, ss.ROUND_ROBIN) == ul.SENSOR_NAMES
    try:
        ss.firing_order(ul.SENSOR_NAMES, 'fastest')
    except ValueError as exc:
        assert 'front_priority' in str(exc)
    else:
        raise AssertionError('unknown mode accepted')


def test_front_priority_without_front_or_only_front_falls_back():
    assert ss.firing_order(['rear_1', 'left_1']) == ['rear_1', 'left_1']
    assert ss.firing_order(['front_1', 'front_2']) == ['front_1', 'front_2']


def test_default_order_revisits_every_sensor_before_it_goes_stale():
    cfg = yaml.safe_load(open(CONFIG))
    son = cfg['ultrasonic']['ros__parameters']
    beh = cfg['behavior']['ros__parameters']
    order = ss.firing_order(ul.SENSOR_NAMES, son['firing_order'])
    slot = son['settle_gap_s'] + son['echo_timeout_s'] + 0.005  # timer tick
    worst = ss.worst_revisit_s(order, slot)
    assert max(worst.values()) < beh['sonar_stale_timeout']
    rr = ss.worst_revisit_s(ul.SENSOR_NAMES, slot)
    assert worst['front_1'] < rr['front_1'] / 2.0


def test_worst_revisit_single_and_repeated():
    assert ss.worst_revisit_s(['a', 'b', 'a', 'c'], 1.0) == {
        'a': 2.0, 'b': 4.0, 'c': 4.0}


# Finding #3: per-sensor health count.

class FakePin:
    """Echo line driven by a list of levels, one per read."""

    def __init__(self, levels, then=0):
        self.levels = list(levels)
        self.then = then

    def __call__(self):
        return self.levels.pop(0) if self.levels else self.then


class FakeClock:
    def __init__(self, step=0.001):
        self.t = 0.0
        self.step = step

    def __call__(self):
        self.t += self.step
        return self.t


def test_ping_status_ok_no_rise_no_fall_stuck_high():
    fired = []
    pulse, status = ss.ping_with_status(
        lambda: fired.append(1), FakePin([0, 0, 1, 1, 1, 0]), FakeClock(),
        0.025)
    assert status == ss.OK and pulse > 0 and fired == [1]
    assert ss.ping_with_status(
        lambda: None, FakePin([], then=0), FakeClock(), 0.025) == (
            None, ss.NO_RISE)
    assert ss.ping_with_status(
        lambda: None, FakePin([0], then=1), FakeClock(), 0.025) == (
            None, ss.NO_FALL)
    fired = []
    assert ss.ping_with_status(
        lambda: fired.append(1), FakePin([1]), FakeClock(), 0.025) == (
            None, ss.STUCK_HIGH)
    assert fired == []  # never triggered into a stuck line


def test_no_fall_is_nothing_in_range_not_a_fault():
    assert ss.NO_FALL not in ss.FAULTS
    assert ss.validate_range(None) == (ul.HC_SR04_MAX_RANGE_M, ss.NO_ECHO)


def test_health_flags_after_limit_and_clears_on_good_ping():
    h = ss.SonarHealth(3)
    assert h.update('front_1', ss.NO_RISE) == 'pending'
    assert h.update('front_1', ss.STUCK_HIGH) == 'pending'
    assert h.update('front_1', ss.NO_RISE) == 'faulty'
    assert h.update('front_2', ss.NO_RISE) == 'pending'  # per sensor
    assert h.update('front_1', ss.PING_ERROR) == 'faulty'
    assert h.update('front_1', ss.OK) == 'ok'
    assert h.update('front_1', ss.NO_RISE) == 'pending'
    assert h.update('front_1', ss.NO_FALL) == 'ok'


def test_health_check_off_with_zero_limit():
    h = ss.SonarHealth(0)
    for _ in range(10):
        assert h.update('a', ss.NO_RISE) == 'ok'


def test_faulty_sonar_published_as_zero_blocks_motion():
    # The node publishes 0.0 for a faulty sensor; check what that does.
    s = _stage()
    s.apply(0.05, 0.3, 0.0, math.inf)
    lin, _ = s.apply(0.1, 0.3, 0.0, sfl.front_minimum([0.0, 2.0]))
    assert lin == 0.0 and s.reason == 'front_hard_stop'


# Finding #6: stop bypasses the slew limit (pure function only).

def test_stop_bypasses_slew():
    assert dl.STOP_BYPASSES_SLEW is True
    assert dl.slew_with_stop(0.4, 0.0, 1.0, 0.02) == 0.0
    assert dl.slew_with_stop(0.4, math.nan, 1.0, 0.02) == 0.0
    assert dl.slew_with_stop(0.0, 0.4, 1.0, 0.02) == 0.02
    assert dl.slew_with_stop(0.4, 0.2, 1.0, 0.02) == 0.38
    assert dl.slew_with_stop(0.4, 0.0, 1.0, 0.02, False) == 0.38


# Config: new parameters are in robot.yaml with the safe defaults.

def test_yaml_has_item_49_defaults():
    cfg = yaml.safe_load(open(CONFIG))
    son = cfg['ultrasonic']['ros__parameters']
    beh = cfg['behavior']['ros__parameters']
    assert son['firing_order'] == ss.FRONT_PRIORITY
    assert son['fault_limit'] == 3
    assert beh['safety_required_sonars'] == ['front_1', 'front_2']
    assert beh['recover_requires_rear'] is True
    assert beh['boxed_in_reverse_after'] == 2.0
