import numpy as np
import torch
from so101_rl.env import PickupEnv
from so101_rl.learner import make_model
from so101_rl.persistence import save_checkpoint,restore_checkpoint


def test_checkpoint_restores_physics_task_rng_and_action(tmp_path):
    torch.set_num_threads(1)
    env=PickupEnv()
    model=make_model(env,'cpu')
    model.learning_starts=8
    model.learn(24)
    obs=env._obs().copy()
    predicted=model.predict(obs,deterministic=True)[0]
    checkpoint=save_checkpoint(model,env,tmp_path,'test')
    expected=env.step(predicted)
    restored_env=PickupEnv()
    restored=restore_checkpoint(checkpoint,restored_env,'cpu')
    np.testing.assert_allclose(obs,restored_env._obs(),atol=1e-6)
    np.testing.assert_array_equal(predicted,restored.predict(obs,deterministic=True)[0])
    actual=restored_env.step(predicted)
    np.testing.assert_allclose(expected[0],actual[0],atol=1e-6)
    assert expected[1:4]==actual[1:4]
    assert restored.replay_buffer.size()==model.replay_buffer.size()
    restored.learn(8,reset_num_timesteps=False)
    assert restored.num_timesteps==32
    env.close()
    restored_env.close()
