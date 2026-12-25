import numpy as np
import pytest

from so101_rl_v3.contract import encode, EncoderHistory, CONTRACT_ID
from so101_rl_v3.env import PickupEnvV3


def test_actor_encoding_is_exact_and_rejects_bad_values():
    obs=encode(np.arange(6)/10,np.arange(6),[.1,.2,.3,.4],.5)
    assert obs.shape==(17,) and obs.dtype==np.float32
    np.testing.assert_array_equal(obs[:6],np.arange(6,dtype=np.float32)/10)
    assert obs[-1]==.5
    for q,v,a,p in [([0]*5,[0]*6,[0]*4,0),([0]*6,[np.nan]*6,[0]*4,0),([0]*6,[0]*6,[2]*4,0),([0]*6,[0]*6,[0]*4,1.1)]:
        with pytest.raises(ValueError): encode(q,v,a,p)


def test_encoder_history_needs_real_two_samples_and_valid_fresh_calibration():
    history=EncoderHistory('verified-fit-id')
    def packet(t,q,cal='verified-fit-id'):
        return {'timestamp_unix_s':t,'joint_positions_rad':q,'calibration_id':cal}
    assert history.observe(packet(10,[0]*6),now=10,previous_action=[0]*4,phase=0) is None
    obs=history.observe(packet(10.02,[.01]*6),now=10.02,previous_action=[0]*4,phase=0)
    np.testing.assert_allclose(obs[6:12],.5)
    with pytest.raises(ValueError): history.observe(packet(10.03,[0]*6,'unknown'),now=10.03,previous_action=[0]*4,phase=0)
    with pytest.raises(ValueError): history.observe(packet(10.04,[0]*6),now=11,previous_action=[0]*4,phase=0)
    with pytest.raises(ValueError): history.observe(packet(10.02,[0]*6),now=10.02,previous_action=[0]*4,phase=0)


def test_privileged_state_cannot_change_actor_observation():
    env=PickupEnvV3()
    try:
        obs,_=env.reset(seed=10000)
        assert obs.shape==(17,) and env.cfg.position_jitter==0
        env.data.qpos[6:9]+=[.03,.02,.04]
        env.data.qvel[6:9]=[1,2,3]
        env.tracker.held_seconds=100
        env.initial_height=-100
        env.contacts=lambda: (_ for _ in ()).throw(AssertionError('Actor read contact state'))
        np.testing.assert_array_equal(obs,env._obs())
        assert env.contract_id==CONTRACT_ID
    finally: env.close()


def test_v3_step_preserves_reward_and_physical_success_definition():
    env=PickupEnvV3()
    try:
        env.reset(seed=10001)
        obs,reward,done,trunc,info=env.step(np.array([.1,0,0,-.2]))
        np.testing.assert_allclose(obs[12:16],[.1,0,0,-.2])
        assert obs[-1]==np.float32(1/300)
        assert all(k in info for k in ('held_seconds','table_support','grasp_contact','reward_components'))
        assert abs(sum(info['reward_components'][k] for k in ('potential_delta','time_cost','success_bonus','failure_penalty'))-reward)<1e-9
    finally: env.close()
