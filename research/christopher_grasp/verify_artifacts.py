import json
from pathlib import Path
import imageio.v2 as imageio
import torch
from stable_baselines3 import SAC
from so101_rl.evaluate import evaluate

out=Path('runs/25000-heldout')
result=json.loads((out/'results.json').read_text())
checkpoint=Path(result['checkpoint'])
model=SAC.load(checkpoint,device='cpu')
run=Path('runs/overnight')
initializer=Path(json.loads((run/'initializer.json').read_text())['checkpoint'])
initial=SAC.load(initializer/'model.zip',device='cpu')
changed=any(not torch.equal(a,b) for a,b in zip(initial.actor.parameters(),model.actor.parameters()))
success_seed=next(row['seed'] for row in result['policies']['trained']['rows'] if row['success'])
rollout=evaluate(model,[success_seed],out/'learned-success.mp4')
assert rollout['successes']==1
assert changed and model._n_updates>0
reader=imageio.get_reader(out/'learned-success.mp4')
frames=reader.count_frames()
metadata=reader.get_meta_data()
imageio.imwrite(out/'learned-success-last.png',reader.get_data(frames-1))
reader.close()
audit={'checkpoint':str(checkpoint),'sac_steps':model.num_timesteps,'sac_updates':model._n_updates,
       'actor_differs_from_imitation_initializer':changed,'successful_seed':success_seed,
       'rollout':rollout,'video_frames':frames,'video_fps':metadata['fps'],
       'video_duration_seconds':metadata['duration'],'video_size':metadata['size']}
(out/'artifact_audit.json').write_text(json.dumps(audit,indent=2))
print(json.dumps(audit),flush=True)
