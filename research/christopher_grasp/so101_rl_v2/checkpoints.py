import json
from pathlib import Path
from so101_rl.persistence import save_checkpoint,restore_checkpoint,atomic_json
from . import OBJECTIVE_ID


def save_v2(model,env,run,tag,extra_json=None):
    assert model.gamma==env.objective.gamma
    record={'objective_id':OBJECTIVE_ID,'objective':env.objective.dict(),
                'state':{'potential':env._potential,'done':env._done,'episode_start_time':env.episode_start_time},
                'replay_rewards':'generated under v2 only; no v1 replay loaded'}
    extra=dict(extra_json or {})
    if 'objective.json' in extra:
        raise ValueError('Objective metadata cannot be overridden')
    extra['objective.json']=record
    return save_checkpoint(model,env,run,tag,extra_json=extra)


def restore_v2(path,env,device='cpu'):
    path=Path(path)
    # Reject v1 BEFORE deserializing any model/replay pickle.
    if not (path/'objective.json').exists():
        raise ValueError('Checkpoint has no v2 objective marker; refusing old replay rewards')
    record=json.loads((path/'objective.json').read_text())
    if record['objective_id']!=OBJECTIVE_ID or record['objective']!=env.objective.dict():
        raise ValueError('Objective mismatch; replay rewards cannot be reused')
    metadata=json.loads((path/'metadata.json').read_text())
    if metadata['task']!=env.cfg.dict():
        raise ValueError('Saved task differs; replay rewards and terminal semantics cannot be reused')
    model=restore_checkpoint(path,env,device)
    if model.gamma!=env.objective.gamma:
        raise ValueError('Learner discount differs from potential-shaping discount')
    env._potential=record['state']['potential']
    env._done=record['state']['done']
    env.episode_start_time=record['state']['episode_start_time']
    return model
