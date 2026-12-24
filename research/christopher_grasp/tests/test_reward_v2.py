import numpy as np
import pytest
from so101_rl.success import PickupTracker
from so101_rl_v2.objective import transition_reward, run_physics
from so101_rl_v2.env import PickupEnvV2
from so101_rl.config import TaskConfig


def test_stationary_touch_hover_and_hold_have_no_repeatable_positive_income():
    for phi in (0,.25,1,2):
        reward,terms=transition_reward(phi,phi,False,False,.02)
        assert reward<0
        assert terms['success_bonus']==0


def test_drop_relift_cycles_cannot_earn_positive_net_shaping():
    total=0
    values=[.1,1.8,.1,1.8,.1]
    for old,new in zip(values,values[1:]):
        total+=transition_reward(old,new,False,False,.02)[0]
    assert total<0


def test_terminal_failure_cancels_potential_and_success_is_one_time():
    failure,_=transition_reward(.2,2,False,True,.02)
    success,_=transition_reward(.2,2,True,True,.02)
    assert abs(failure-(-2.202))<1e-12
    assert abs(success-9.798)<1e-12


def test_early_failure_cannot_escape_remaining_episode_time_cost():
    early=transition_reward(0,0,False,True,.02,remaining_seconds=5.98)[0]
    late=299*transition_reward(0,0,False,False,.02)[0]+transition_reward(0,0,False,True,.02)[0]
    assert abs(early-late)<1e-12


def test_success_at_first_physics_sample_ends_before_later_contact_loss():
    tracker=PickupTracker(.498)
    samples=iter([(.06,.02,False,True),(.06,.02,False,False)])
    advanced=[]
    success,count=run_physics(lambda:advanced.append(1),lambda:next(samples),tracker,10,.002)
    assert success and count==1
    assert len(advanced)==1
    assert abs(tracker.held_seconds-.5)<1e-9


def test_finite_horizon_is_absorbing_and_posttermination_steps_are_rejected():
    env=PickupEnvV2(TaskConfig(horizon=1))
    env.reset(seed=123)
    _,_,term,trunc,info=env.step(np.zeros(4))
    assert term and not trunc
    assert info['termination_reason']=='timeout'
    assert info['reward_components']['potential_next']==0
    with pytest.raises(RuntimeError,match='reset'):
        env.step(np.zeros(4))
    env.close()
