"""End-to-end local pilot: actual SAC, checkpoint reload, resume and validation."""
import json,time
from pathlib import Path
import torch
from so101_rl.env import PickupEnv
from so101_rl.learner import make_model,demonstrations,behavior_clone
from so101_rl.persistence import save_checkpoint,restore_checkpoint,isolated_rng,atomic_json
from so101_rl.evaluate import evaluate
from stable_baselines3 import SAC

torch.set_num_threads(1)
run=Path('runs/pilot-regularized')
run.mkdir(parents=True,exist_ok=True)
env=PickupEnv()
model=make_model(env,'cpu')
start=time.time()
obs,acts=demonstrations(model,env,20)
loss=behavior_clone(model,obs,acts,5000)
print('BC_MSE',loss,flush=True)
model._last_obs=model.get_env().reset()
model._last_episode_starts=__import__('numpy').ones(1,dtype=bool)
initialized=save_checkpoint(model,env,run,'bc')
with isolated_rng():
    initial=evaluate(SAC.load(initialized/'model.zip',device='cpu'),range(10000,10010))
print('INITIAL',{k:v for k,v in initial.items() if k!='rows'},flush=True)
before=[p.detach().clone() for p in model.actor.parameters()]
model.learning_starts=0
model.learn(3000,reset_num_timesteps=False)
checkpoint=save_checkpoint(model,env,run,'sac')
changed=any(not torch.equal(a,b) for a,b in zip(before,model.actor.parameters()))
with isolated_rng():
    final=evaluate(SAC.load(checkpoint/'model.zip',device='cpu'),range(10000,10010),run/'trained-validation.mp4')
print('AFTER_SAC',{k:v for k,v in final.items() if k!='rows'},flush=True)
env2=PickupEnv()
resumed=restore_checkpoint(checkpoint,env2,'cpu')
resumed.learn(100,reset_num_timesteps=False)
atomic_json(run/'pilot.json',{'wall_seconds':time.time()-start,'demo_transitions':len(obs),'bc_mse':loss,'sac_timesteps':model.num_timesteps,'sac_updates':model._n_updates,'actor_changed_during_sac':changed,'resumed_timesteps':resumed.num_timesteps,'initial_validation':initial,'after_sac_validation':final,'checkpoint':str(checkpoint.resolve())})
env.close()
env2.close()
