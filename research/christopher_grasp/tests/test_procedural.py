from so101_rl.env import PickupEnv
from so101_rl.procedural import action


def test_procedural_lifts_with_two_jaw_contacts_without_table_support():
    env=PickupEnv()
    env.reset(seed=1)
    success=False
    for _ in range(env.cfg.horizon):
        _,_,term,trunc,info=env.step(action(env))
        if term or trunc:
            success=info['is_success']
            break
    assert success
    assert not info['table_support']
    assert info['lift_m'] >= .03
    assert info['held_seconds'] >= .5 - 1e-9
    assert env.model.neq==0
    env.close()
