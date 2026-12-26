"""Adaptive scheduler: how often to look, with how many threads, in each mode."""
import copy

import pytest

from so101_pickup.config import load_config
from so101_pickup.perception_scheduler import Observation, Scheduler, SchedulerConfigError

CFG = load_config()["scheduler"]
SEEN, NONE = Observation(detected=True), Observation(detected=False)
STABLE = Observation(detected=True, stable=True)


def sched(**kw):
    c = copy.deepcopy(CFG)
    for k, v in kw.items():
        c[k] = v
    return Scheduler(c)


def drive(s, t0, t1, obs, dt=1 / 15, temp=60.0):
    """Offer 15 FPS frames; return times at which the scheduler ran inference."""
    ran, t = [], t0
    while t < t1:
        if s.should_process(captured=t, now=t, temp_c=temp):
            s.observe(obs, t)
            ran.append(t)
        t += dt
    return ran


def test_shipped_defaults_are_off_and_valid():
    assert CFG["enabled"] is False
    sched()


def test_searching_runs_near_its_limit_not_at_camera_rate():
    n = len(drive(sched(), 0, 10, NONE))
    assert abs(n / 10 - CFG["searching"]["fps"]) < 0.8


def test_goes_idle_when_nothing_is_seen_then_wakes_on_a_detection():
    s = sched()
    drive(s, 0, CFG["idle_after_s"] + 1, NONE)
    assert s.mode == "idle"
    t = CFG["idle_after_s"] + 1
    assert len(drive(s, t, t + 10, NONE)) <= 10 * CFG["idle"]["fps"] + 1
    s.observe(SEEN, t + 11)
    assert s.mode == "confirmation"


def test_scene_change_wakes_idle_without_waiting_for_the_next_slow_look():
    s = sched()
    drive(s, 0, CFG["idle_after_s"] + 1, NONE)
    s.scene_changed(now=100.0)
    assert s.mode == "searching" and s.should_process(100.0, 100.0, 60.0)


def test_stable_target_moves_to_verification_and_loss_returns_to_searching():
    s = sched()
    s.observe(SEEN, 0.0)
    s.observe(STABLE, 1.0)
    assert s.mode == "verification"
    s.observe(NONE, 1.1)
    assert s.mode == "verification"                         # one miss is tolerated
    s.observe(NONE, 1.1 + CFG["lost_after_s"] + 0.01)
    assert s.mode == "searching"


def test_confirmation_that_never_becomes_stable_times_out():
    s = sched()
    drive(s, 0, CFG["confirmation_timeout_s"] + 0.5, SEEN)
    assert s.mode == "searching"
    s.observe(SEEN, CFG["confirmation_timeout_s"] + 0.6)
    assert s.mode == "searching"                            # flicker cannot hold the fast mode


def test_only_frames_captured_after_the_due_time_are_used():
    s = sched()
    assert s.should_process(captured=0.0, now=0.0, temp_c=60)
    period = 1 / CFG["searching"]["fps"]
    assert not s.should_process(captured=period * 0.7, now=period * 1.1, temp_c=60)     # old frame: wait for the next
    assert s.should_process(captured=period * 1.05, now=period * 1.1, temp_c=60)


def test_duplicate_or_backwards_frames_are_never_processed_twice():
    s = sched()
    assert s.should_process(1.0, 1.0, 60)
    assert not s.should_process(1.0, 9.0, 60)
    assert not s.should_process(0.5, 9.0, 60)


def test_long_pause_does_not_cause_a_burst():
    s = sched()
    drive(s, 0, 1, NONE)
    n = len(drive(s, 100, 101, NONE))
    assert n <= CFG["searching"]["fps"] + 1


def test_hot_pi_slows_down_and_recovers_with_hysteresis():
    s = sched()
    hot = len(drive(s, 0, 10, SEEN, temp=CFG["hot_c"] + 1))
    assert hot <= 10 * CFG["hot_fps"] + 1 and s.hot
    s.should_process(20, 20, CFG["cool_c"] + 0.5)
    assert s.hot
    s.should_process(21, 21, CFG["cool_c"] - 0.5)
    assert not s.hot


def test_unknown_temperature_is_treated_as_hot():
    s = sched()
    s.should_process(0.0, 0.0, None)
    assert s.hot


@pytest.mark.parametrize("bad", [{"searching": {"fps": 0}}, {"threads": 5},
                                 {"cool_c": 90.0}, {"lost_after_s": -1.0}, {"hot_fps": float("nan")}])
def test_bad_configuration_is_refused(bad):
    with pytest.raises(SchedulerConfigError):
        sched(**bad)


def test_modes_are_fast_enough_for_the_existing_stability_and_staleness_rules():
    pk = load_config()["pickup"]
    fps = CFG["confirmation"]["fps"]
    assert 1 / fps < pk["max_frame_age_s"]
    assert pk["min_stable_frames"] / fps < CFG["confirmation_timeout_s"]
