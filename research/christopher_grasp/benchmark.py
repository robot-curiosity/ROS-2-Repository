import json,time
from pathlib import Path
import torch
from so101_rl.env import PickupEnv
from so101_rl.learner import make_model,demonstrations

torch.set_num_threads(1)
results=[]
for device in ['cpu']+(['cuda'] if torch.cuda.is_available() else []):
    env=PickupEnv()
    model=make_model(env,device,123)
    model.demo_observations,model.demo_actions=demonstrations(model,env,1)
    model.learning_starts=32
    model.learn(64)  # warm up kernels and optimizers before timing
    if device=='cuda':
        torch.cuda.synchronize()
    before=[p.detach().clone() for p in model.actor.parameters()]
    start=time.perf_counter()
    model.learn(1000,reset_num_timesteps=False)
    if device=='cuda':
        torch.cuda.synchronize()
    seconds=time.perf_counter()-start
    updated=any(not torch.equal(a,b) for a,b in zip(before,model.actor.parameters()))
    row={'device':device,'steps':1000,'seconds':seconds,'steps_per_second':1000/seconds,'actor_updated':updated,'imitation_weight':model.imitation_weight,'task':env.cfg.dict()}
    print(row,flush=True)
    results.append(row)
    model.save(f'runs/benchmark-{device}')
    env.close()
Path('runs/benchmark.json').write_text(json.dumps(results,indent=2))
