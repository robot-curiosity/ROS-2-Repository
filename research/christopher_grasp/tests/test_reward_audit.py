import numpy as np
from so101_rl.reward_audit import reward_components, AuditEnv
from so101_rl.env import PickupEnv
from so101_rl.success import PickupTracker


def test_component_accounting_has_hand_checked_values():
    terms=reward_components(.05,0,.04,True,False,False,np.ones(4))
    assert terms['progress']==.5
    assert terms['proximity']==.02
    assert terms['contact']==.1
    assert terms['lift']==.12
    assert terms['success']==0
    assert terms['action_cost']==-.003
    assert abs(sum(terms.values())-.737)<1e-12


def test_instrumentation_does_not_change_dynamics_or_reward():
    a,b=PickupEnv(),AuditEnv()
    a.reset(seed=10000)
    b.reset(seed=10000)
    for _ in range(20):
        action=np.array([0,0,-1,1],dtype=np.float32)
        expected=a.step(action)
        actual=b.step(action)
        np.testing.assert_array_equal(expected[0],actual[0])
        assert expected[1:4]==actual[1:4]
        assert abs(sum(actual[4]['audit']['reward_components'].values())-actual[1])<1e-10
        assert abs(actual[4]['audit']['physics_elapsed']-.02)<1e-10
    a.close()
    b.close()


def test_hold_requires_250_valid_two_millisecond_physics_steps_and_resets():
    for broken in ((.049,False,True),(.06,True,True),(.06,False,False)):
        tracker=PickupTracker()
        for _ in range(249):
            assert not tracker.update(.06,.02,False,True,.002)
        assert not tracker.update(broken[0],.02,broken[1],broken[2],.002)
        assert tracker.held_seconds==0
        for _ in range(249):
            assert not tracker.update(.06,.02,False,True,.002)
        assert tracker.update(.06,.02,False,True,.002)
