import numpy as np
import torch
from so101_rl.env import PickupEnv
from so101_rl.learner import make_model


def test_demonstration_regularizer_is_active_during_sac_and_survives_reload(tmp_path):
    from stable_baselines3 import SAC
    torch.set_num_threads(1)
    env=PickupEnv()
    model=make_model(env,'cpu')
    obs,_=env.reset(seed=1)
    model.demo_observations=np.repeat(obs[None],32,axis=0)
    model.demo_actions=np.ones((32,4),dtype=np.float32)*.5
    model.imitation_weight=3.
    model.learning_starts=8
    model.learn(24)
    assert model.last_imitation_loss>0
    model.save(tmp_path/'demo-sac')
    from so101_rl.learner import DemonstrationSAC
    restored=DemonstrationSAC.load(tmp_path/'demo-sac',env=PickupEnv(),device='cpu')
    np.testing.assert_array_equal(restored.demo_actions,model.demo_actions)
    assert restored.imitation_weight==3.
    env.close()
