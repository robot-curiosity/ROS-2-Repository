import json,time,hashlib
from pathlib import Path
import numpy as np
from gymnasium.utils.env_checker import check_env
from stable_baselines3.common.env_checker import check_env as sb3_check
from so101_rl.env import PickupEnv
from so101_rl.procedural import action
from so101_rl.scene import scene_xml

env=PickupEnv()
check_env(env,skip_render_check=True)
sb3_check(env)
start=time.perf_counter()
results=[]
for seed in range(10):
    env.reset(seed=seed)
    total=0.
    for step in range(env.cfg.horizon):
        _,r,done,trunc,info=env.step(action(env))
        total+=r
        if done or trunc:
            break
    results.append(dict(seed=seed,steps=step+1,episode_return=total,**info))
    print(results[-1],flush=True)
elapsed=time.perf_counter()-start
Path('runs').mkdir(exist_ok=True)
report={'episodes':results,'successes':sum(x['is_success'] for x in results),'seconds':elapsed,'steps_per_second':sum(x['steps'] for x in results)/elapsed,'scene_sha256':hashlib.sha256(scene_xml(env.cfg).encode()).hexdigest()}
Path('runs/baseline_validation.json').write_text(json.dumps(report,indent=2))
print(json.dumps(report),flush=True)
env.close()
