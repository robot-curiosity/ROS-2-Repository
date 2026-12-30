import numpy as np
import mujoco
from so101_feedback.simulation import FKBridge,ResidualEnv,CALIBRATION_ID
from so101_feedback.controller import FixedController,FixedPlacement
from so101_rl_v31.env import ControllerEnv


def test_fk_bridge_does_not_read_object_or_success_state():
    e=ControllerEnv();bridge=FKBridge(e.model)
    try:
        before=bridge.read(e)
        e.data.qpos[6:9]+=[.1,.1,.1];e.tracker.held_seconds=100;e.initial_height=-10
        mujoco.mj_forward(e.model,e.data)
        e.contacts=lambda: (_ for _ in ()).throw(AssertionError('Privileged controller read'))
        after=bridge.read(e)
        np.testing.assert_array_equal(before.fk_tcp_m,after.fk_tcp_m)
    finally:e.close()


def test_zero_residual_reproduces_complete_baseline_trajectory_exactly():
    a=ControllerEnv();b=ResidualEnv();bridge=FKBridge(a.model)
    try:
        a.reset(seed=10000);obs,_=b.reset(seed=10000)
        c=FixedController(FixedPlacement(),calibration_id=CALIBRATION_ID);c.reset(bridge.read(a),now=a.data.time)
        assert obs.shape==(35,)
        for _ in range(300):
            act,_=c.action(bridge.read(a),now=a.data.time)
            _,r,done,_,info=a.step(act);_,br,bd,_,bi=b.step(np.zeros(3))
            np.testing.assert_array_equal(act,bi['executed_action'])
            np.testing.assert_array_equal(a.data.qpos,b.env.data.qpos)
            np.testing.assert_array_equal(a.data.qvel,b.env.data.qvel)
            np.testing.assert_array_equal(a.data.ctrl,b.env.data.ctrl)
            assert r==br and done==bd
            if done:break
        assert info['is_success'] and bi['is_success']
    finally:a.close();b.close()


def test_residual_observation_does_not_expose_object_or_success_state():
    env=ResidualEnv()
    try:
        before,_=env.reset(seed=10000)
        env.env.data.qpos[6:9]+=[.01,.02,.03]
        env.env.data.qvel[6:9]=[1,2,3]
        env.env.tracker.held_seconds=10;env.env.initial_height=-10
        mujoco.mj_forward(env.env.model,env.env.data)
        env.env.contacts=lambda: (_ for _ in ()).throw(AssertionError('Actor privileged read'))
        after=env._obs(env.env._obs())
        np.testing.assert_array_equal(before,after)
    finally:env.close()


def test_command_memory_exposes_effective_bounded_setpoint():
    env=ResidualEnv()
    try:
        env.reset(seed=10000)
        bound=env.env.model.actuator_ctrlrange[3,1]
        env.env.data.ctrl[3]=bound+.1
        packet=env.bridge.read(env.env)
        assert packet.commanded_joint_rad[3]==bound
        assert env._obs(env.env._obs())[23]==np.float32(bound)
    finally:env.close()
