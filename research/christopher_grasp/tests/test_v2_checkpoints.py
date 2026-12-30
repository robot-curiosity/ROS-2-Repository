import json
import numpy as np
import pytest
import torch
from so101_rl.learner import make_model
from so101_rl.config import TaskConfig
from so101_rl_v2.env import PickupEnvV2
from so101_rl_v2.checkpoints import save_v2,restore_v2
from so101_rl_v2.objective import transition_reward


def test_objective_marker_exists_when_latest_is_published(tmp_path,monkeypatch):
    import so101_rl.persistence as persistence
    torch.set_num_threads(1)
    env=PickupEnvV2()
    model=make_model(env,'cpu')
    real=persistence.atomic_json
    def observed(path,value):
        if path.name=='latest.json':
            assert (__import__('pathlib').Path(value['checkpoint'])/'objective.json').exists()
        return real(path,value)
    monkeypatch.setattr(persistence,'atomic_json',observed)
    save_v2(model,env,tmp_path,'test')
    env.close()


def test_multiple_v2_checkpoints_have_distinct_generation_directories(tmp_path):
    torch.set_num_threads(1)
    env=PickupEnvV2()
    model=make_model(env,'cpu')
    first=save_v2(model,env,tmp_path,'first')
    second=save_v2(model,env,tmp_path,'second')
    assert first!=second
    assert first.name.startswith('first-') and second.name.startswith('second-')
    assert (first/'objective.json').is_file() and (second/'objective.json').is_file()
    env.close()


def test_task_mismatch_is_rejected_before_loading_replay(tmp_path):
    from so101_rl_v2 import OBJECTIVE_ID
    env=PickupEnvV2(TaskConfig(horizon=1))
    (tmp_path/'objective.json').write_text(json.dumps({'objective_id':OBJECTIVE_ID,'objective':env.objective.dict()}))
    (tmp_path/'metadata.json').write_text(json.dumps({'task':TaskConfig(horizon=2).dict()}))
    with pytest.raises(ValueError,match='task'):
        restore_v2(tmp_path,env)
    env.close()


def test_unmarked_v1_checkpoint_is_rejected_before_deserialization(tmp_path):
    env=PickupEnvV2()
    with pytest.raises(ValueError,match='old replay'):
        restore_v2(tmp_path,env)
    env.close()


def test_v2_checkpoint_restores_reward_state_and_continues_learning(tmp_path):
    torch.set_num_threads(1)
    env=PickupEnvV2()
    model=make_model(env,'cpu')
    model.learning_starts=8
    model.learn(24)
    path=save_v2(model,env,tmp_path,'test')
    action=model.predict(env._obs(),deterministic=True)[0]
    expected=env.step(action)
    restored_env=PickupEnvV2()
    restored=restore_v2(path,restored_env)
    actual=restored_env.step(action)
    np.testing.assert_allclose(expected[0],actual[0],atol=1e-6)
    assert abs(expected[1]-actual[1])<1e-9
    assert expected[2:4]==actual[2:4]
    restored_env.reset(seed=123)
    restored._last_obs=None
    restored.learn(8,reset_num_timesteps=False)
    assert restored.num_timesteps==32
    env.close()
    restored_env.close()


def test_discounted_shaping_telescopes_independently_of_hover_lift_path():
    for values in ([.1,.8,.3,0],[.1,0,2,0]):
        total=0
        for index,(previous,next_value) in enumerate(zip(values,values[1:])):
            _,terms=transition_reward(previous,next_value,False,index==2,.02)
            total+=(.99**index)*terms['potential_delta']
        assert abs(total-(-.1))<1e-12
