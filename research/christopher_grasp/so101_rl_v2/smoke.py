"""Fresh v2 demonstration replay and short SAC verification; no long run."""
import json,time,hashlib,argparse
from pathlib import Path
import numpy as np
import torch
from stable_baselines3 import SAC
from so101_rl.learner import make_model,demonstrations,behavior_clone
from so101_rl.generalization import rollout,summarize
from .env import PickupEnvV2
from .checkpoints import save_v2,restore_v2
from . import OBJECTIVE_ID


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--run',default='runs/reward-v2-smoke')
    args=parser.parse_args()
    torch.set_num_threads(1)
    out=Path(args.run)
    out.mkdir(exist_ok=False)
    started=time.time()
    env=PickupEnvV2()
    from gymnasium.utils.env_checker import check_env
    from stable_baselines3.common.env_checker import check_env as sb3_check
    check_env(env,skip_render_check=True)
    sb3_check(env)
    model=make_model(env,'cpu',seed=42)
    assert model.gamma==env.objective.gamma and model.replay_buffer.size()==0
    observations,actions=demonstrations(model,env,20)
    loss=behavior_clone(model,observations,actions,5000)
    model._last_obs=model.get_env().reset()
    model._last_episode_starts=np.ones(1,dtype=bool)
    initial=save_v2(model,env,out,'initialized-v2')
    before=[p.detach().clone() for p in model.actor.parameters()]
    model.learning_starts=0
    model.learn(1000,reset_num_timesteps=False)
    checkpoint=save_v2(model,env,out,'sac-v2')
    changed=any(not torch.equal(a,b) for a,b in zip(before,model.actor.parameters()))
    # Saved-policy validation on the existing validation set only.
    saved=SAC.load(checkpoint/'model.zip',device='cpu')
    evaluation_env=PickupEnvV2()
    evaluation=summarize([rollout(evaluation_env,saved,seed) for seed in range(10000,10010)])
    restored_env=PickupEnvV2()
    restored=restore_v2(checkpoint,restored_env)
    restored.learn(10,reset_num_timesteps=False)
    source={str(path):hashlib.sha256(path.read_bytes()).hexdigest() for path in Path('so101_rl_v2').glob('*.py')}
    result={'objective_id':OBJECTIVE_ID,'wall_seconds':time.time()-started,'old_models_loaded':False,
            'old_replay_loaded':False,'initial_replay_size':0,'new_demonstration_transitions':len(observations),
            'bc_mse':loss,'sac_steps':model.num_timesteps,'sac_updates':model._n_updates,
            'actor_changed':changed,'resumed_steps':restored.num_timesteps,'checkpoint':str(checkpoint.resolve()),
            'objective':env.objective.dict(),'saved_policy_validation':evaluation,'source_sha256':source,
            'reserved_final_seeds_used':False,'hardware_deployment_enabled':False}
    (out/'results.json').write_text(json.dumps(result,indent=2))
    print(json.dumps({k:v for k,v in result.items() if k not in ('saved_policy_validation','source_sha256')},indent=2),flush=True)
    print('V2_VALIDATION',{k:v for k,v in evaluation.items() if k!='rows'},flush=True)
    env.close()
    evaluation_env.close()
    restored_env.close()


if __name__=='__main__':
    main()
