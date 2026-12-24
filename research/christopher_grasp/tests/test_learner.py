import numpy as np
import torch
from stable_baselines3 import SAC
from so101_rl.env import PickupEnv
from so101_rl.learner import make_model


def test_sac_updates_actor_and_reloads_identical_predictions(tmp_path):
    torch.set_num_threads(1)
    env=PickupEnv()
    model=make_model(env,'cpu',seed=123)
    before=[p.detach().clone() for p in model.actor.parameters()]
    model.learning_starts=16
    model.learn(64)
    assert any(not torch.equal(a,b) for a,b in zip(before,model.actor.parameters()))
    obs,_=env.reset(seed=10)
    expected=model.predict(obs,deterministic=True)[0]
    model.save(tmp_path/'policy')
    restored=SAC.load(tmp_path/'policy',device='cpu')
    np.testing.assert_array_equal(expected,restored.predict(obs,deterministic=True)[0])
    env.close()
