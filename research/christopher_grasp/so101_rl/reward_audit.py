"""Read-only instrumentation of the unchanged v1 objective and physics."""
import json,hashlib,subprocess,time
from pathlib import Path
from collections import Counter
import numpy as np
from .env import PickupEnv
from .config import ROOT


def reward_components(previous_distance,distance,lift,grasp,supported,success,action):
    return {'progress':10*(previous_distance-distance),'proximity':float(.02*np.exp(-30*distance)),
            'contact':float(.1*grasp),'lift':float(3*min(lift,.08)*grasp*(not supported)),
            'success':float(10*success),'action_cost':float(-.001*np.square(np.asarray(action)[:3]).sum())}


class RecordedTracker:
    def __init__(self,tracker,env):
        self.tracker=tracker
        self.env=env
        self.events=[]

    @property
    def held_seconds(self):
        return self.tracker.held_seconds

    def update(self,height,initial_height,supported,grasp,dt):
        before=self.held_seconds
        success=self.tracker.update(height,initial_height,supported,grasp,dt)
        self.events.append({'physics_time_s':float(self.env.data.time),'object_z_m':float(height),
                            'lift_m':float(height-initial_height),'initial_height_m':float(initial_height),
                            'supported':bool(supported),'bilateral_contact':bool(grasp),
                            'valid_lift':bool(height-initial_height>=.03 and not supported and grasp),
                            'dt_s':dt,'held_before_s':before,'held_seconds':self.held_seconds,
                            'success_at_physics_sample':bool(success)})
        return success


class AuditEnv(PickupEnv):
    def reset(self,seed=None,options=None):
        obs,info=super().reset(seed=seed,options=options)
        self.tracker=RecordedTracker(self.tracker,self)
        self.episode_start_time=float(self.data.time)
        return obs,info

    def step(self,action):
        previous_distance=self.last_distance
        previous_time=float(self.data.time)
        self.tracker.events=[]
        obs,reward,term,trunc,info=super().step(action)
        distance=float(np.linalg.norm(self.obj-self.ee))
        terms=reward_components(previous_distance,distance,info['lift_m'],info['grasp_contact'],info['table_support'],info['is_success'],np.clip(action,-1,1))
        assert abs(sum(terms.values())-reward)<1e-9
        physics=self.tracker.events
        assert abs(self.data.time-previous_time-self.cfg.timestep*self.cfg.frame_skip)<1e-9
        info['audit']={'reward_components':terms,'object_z_m':float(self.obj[2]),
                       'initial_height_m':self.initial_height,'object_xyz_m':self.obj.tolist(),
                       'pinch_xyz_m':self.ee.tolist(),'joint_positions_rad':self.data.qpos[:6].tolist(),
                       'gripper_rad':float(self.data.qpos[5]),'finger_contacts':sorted(self.contacts()[2]),
                       'physics_elapsed':float(self.data.time-previous_time),
                       'episode_time_s':float(self.data.time-self.episode_start_time),
                       'physics_samples':physics,
                       'transient_success_suppressed':any(p['success_at_physics_sample'] for p in physics) and not info['is_success']}
        return obs,reward,term,trunc,info


def audit():
    from stable_baselines3 import SAC
    import torch
    import imageio.v2 as imageio
    torch.set_num_threads(1)
    root=ROOT/'runs/reward-audit'
    output=root/'evaluation'
    output.mkdir(exist_ok=False)
    source={}
    for filename in ('so101_rl/env.py','so101_rl/success.py','so101_rl/config.py','so101_rl/scene.py'):
        frozen=subprocess.check_output(['git','show',f'20871ed:{filename}'],cwd=ROOT)
        current=(ROOT/filename).read_bytes().replace(b'\r\n',b'\n')
        assert frozen.replace(b'\r\n',b'\n')==current,filename
        source[filename]=hashlib.sha256(current).hexdigest()
    result={'seeds':list(range(10000,10010)),'settings':'CPU deterministic predict; original fixed task/horizon/control interval; identical frozen v1 env sources as launch commit 20871ed','source_hashes':source,'checkpoints':{},'reserved_final_seeds_used':False}
    for step in (300000,350000,375000):
        checkpoint=root/'frozen'/str(step)/'model.zip'
        model=SAC.load(checkpoint,device='cpu')
        env=AuditEnv()
        rows=[]
        for seed in range(10000,10010):
            obs,_=env.reset(seed=seed)
            env.action_space.seed(seed+900000)
            sums={name:0. for name in reward_components(0,0,0,False,False,False,np.zeros(4))}
            total=0.
            max_hold=0.
            max_lift=0.
            valid_seconds=0.
            resets=0
            suppressed=0
            first_success_time=None
            video_path=output/f'{step}-seed{seed}.mp4'
            writer=imageio.get_writer(video_path,fps=25,codec='libx264') if seed==10000 else None
            with (output/f'{step}-seed{seed}-steps.jsonl').open('w') as steps_log,(output/f'{step}-seed{seed}-physics.jsonl').open('w') as physics_log:
                for episode_step in range(env.cfg.horizon):
                    action=model.predict(obs,deterministic=True)[0]
                    obs,reward,term,trunc,info=env.step(action)
                    details=info.pop('audit')
                    physics=details.pop('physics_samples')
                    for event in physics:
                        # Independently check the validity predicate and time integral.
                        valid=event['lift_m']>=.03 and not event['supported'] and event['bilateral_contact']
                        expected=event['held_before_s']+event['dt_s'] if valid else 0.
                        assert abs(event['held_seconds']-expected)<1e-12
                        max_hold=max(max_hold,event['held_seconds'])
                        max_lift=max(max_lift,event['lift_m'])
                        valid_seconds+=event['dt_s'] if valid else 0.
                        resets+=int(event['held_before_s']>0 and not valid)
                        if event['success_at_physics_sample'] and first_success_time is None:
                            first_success_time=event['physics_time_s']-env.episode_start_time
                        physics_log.write(json.dumps(dict(step=episode_step+1,**event))+'\n')
                    suppressed+=int(details['transient_success_suppressed'])
                    for key,value in details['reward_components'].items():
                        sums[key]+=value
                    total+=reward
                    reason='success' if info['is_success'] else (info['failure'] or 'continuing')
                    steps_log.write(json.dumps({'step':episode_step+1,'action':action.tolist(),'reward':reward,'reward_sum':total,'terminated':term,'truncated':trunc,'termination_reason':reason,**info,**details})+'\n')
                    if writer and episode_step%2==0:
                        writer.append_data(env.render())
                    if term or trunc:
                        break
            if writer:
                writer.close()
                video_path.rename(output/f"{step}-seed{seed}-{'success' if info['is_success'] else 'failed'}.mp4")
            row={'seed':seed,'success':info['is_success'],'return':total,'reward_components':sums,'steps':episode_step+1,
                 'duration_s':env.steps*env.cfg.frame_skip*env.cfg.timestep,'max_continuous_hold_s':max_hold,
                 'total_valid_lift_s':valid_seconds,'max_lift_m':max_lift,'hold_reset_count':resets,
                 'transient_success_suppression_count':suppressed,'first_success_time_s':first_success_time,
                 'termination_reason':'success' if info['is_success'] else info['failure']}
            rows.append(row)
            print('AUDIT',step,seed,row,flush=True)
        env.close()
        summary={'successes':sum(row['success'] for row in rows),'episodes':len(rows),
                 'mean_return':float(np.mean([row['return'] for row in rows])),
                 'mean_components':{name:float(np.mean([row['reward_components'][name] for row in rows])) for name in sums},
                 'mean_duration_s':float(np.mean([row['duration_s'] for row in rows])),
                 'max_observed_continuous_hold_s':max(row['max_continuous_hold_s'] for row in rows),
                 'hold_resets':sum(row['hold_reset_count'] for row in rows),
                 'transient_success_suppression_count':sum(row['transient_success_suppression_count'] for row in rows),'rows':rows}
        result['checkpoints'][str(step)]=summary
        (output/'results.json').write_text(json.dumps(result,indent=2))
        print('SUMMARY',step,{key:value for key,value in summary.items() if key!='rows'},flush=True)
    (root/'audit_complete.json').write_text(json.dumps({'completed_at':time.time(),'results':str(output/'results.json')},indent=2))


if __name__=='__main__':
    audit()
