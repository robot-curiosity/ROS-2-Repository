import numpy as np
import pytest
import mujoco
from so101_rl_v31.env import ControllerEnv, snapshot, restore
from so101_rl_v31.contract import encode, CONTRACT_ID


def test_hidden_commands_visible_and_privileged_state_excluded():
    e=ControllerEnv()
    try:
        o,_=e.reset(seed=10000)
        assert o.shape==(29,)
        e.target[0]+=.008
        assert not np.array_equal(o,e._obs())
        o=e._obs().copy(); e.data.ctrl[0]+=.03
        assert not np.array_equal(o,e._obs())
        o=e._obs().copy(); e.data.qpos[6:9]+=[.01,.02,.04]; e.data.qvel[6:9]=[1,2,3]
        e.initial_height=-10; e.tracker.held_seconds=100
        mujoco.mj_forward(e.model,e.data)
        e.contacts=lambda: (_ for _ in ()).throw(AssertionError('Actor contact leak'))
        np.testing.assert_array_equal(o,e._obs())
    finally:e.close()


def test_snapshot_restores_exact_learner_visited_controller_and_sensor_state():
    a=ControllerEnv(); b=ControllerEnv()
    try:
        a.reset(seed=10000); a.step([.1,0,-.5,1]); state=snapshot(a)
        restore(b,state)
        np.testing.assert_array_equal(a._obs(),b._obs())
        for action in ([0,0,-1,1],[0,0,0,-1]):
            ao,ar,ad,_,ai=a.step(action);bo,br,bd,_,bi=b.step(action)
            np.testing.assert_array_equal(ao,bo);assert ar==br and ad==bd
    finally:a.close();b.close()


def test_encoder_rejects_bad_sensor_or_controller_values():
    args=[np.zeros(6),np.zeros(6),np.zeros(4),0,np.zeros(3),np.zeros(6),np.zeros(3)]
    assert encode(*args).shape==(29,)
    args[4]=np.array([np.nan,0,0])
    with pytest.raises(ValueError):encode(*args)
