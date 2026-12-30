import numpy as np
from so101_rl.env import PickupEnv


def test_reset_seed_units_actions_and_physics():
    env = PickupEnv()
    a, _ = env.reset(seed=12)
    b, _ = env.reset(seed=12)
    np.testing.assert_array_equal(a, b)
    assert env.model.nu == 6
    assert env.model.neq == 0
    assert env.model.opt.gravity[2] == -9.81
    assert env.action_space.shape == (4,)
    for _ in range(20):
        obs, reward, terminated, truncated, info = env.step(np.zeros(4))
        assert np.isfinite(obs).all() and np.isfinite(reward)
    assert info['table_support']
    env.close()
