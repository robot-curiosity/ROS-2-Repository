"""Local-only expert/replay/alignment and bounded single-demo BC diagnostics. No RL."""
import argparse,hashlib,json,time
from pathlib import Path
import numpy as np
import torch
from so101_rl.procedural import action as expert_action
from so101_rl.persistence import atomic_json
from .env import PickupEnvV3
from .training import load_policy

THRESHOLDS={'action_max_abs':.1,'target_error_m':.005,'tcp_error_m':.005,'jaw_error_rad':.1}


class RecordedComponent:
    """Diagnostic oracle hybrid only. Never label this a learned-policy success."""
    def __init__(self,model,actions,component):
        self.model=model
        self.actions=np.asarray(actions)
        if component not in ('XYZ','gripper') or not len(self.actions):
            raise ValueError('Expected recorded XYZ/gripper component')
        self.component=component

    def predict(self,obs,deterministic=True):
        value=self.model.predict(obs,deterministic=True)[0].copy()
        index=min(int(round(float(obs[-1])*300)),len(self.actions)-1)
        # Beyond successful demonstration end, hold its last recorded component.
        if self.component=='XYZ': value[:3]=self.actions[index,:3]
        else: value[3]=self.actions[index,3]
        return value,None


def stage(step):
    return 'approach' if step<25 else ('descent' if step<90 else ('closure' if step<190 else 'lift'))


def compare_rows(expert,bc):
    rows=[]
    for a,b in zip(expert,bc):
        rows.append({'step':a['step'],'time_s':a['step']*.02,'stage':stage(a['step']),
                     'action_error':(np.asarray(b['action'])-a['action']).tolist(),
                     'action_max_abs':float(np.max(np.abs(np.asarray(b['action'])-a['action']))),
                     'target_error_m':float(np.linalg.norm(np.asarray(b['target'])-a['target'])),
                     'tcp_error_m':float(np.linalg.norm(np.asarray(b['ee'])-a['ee'])),
                     'jaw_error_rad':abs(b['q'][5]-a['q'][5])})
    first_action=next((r for r in rows if r['action_max_abs']>THRESHOLDS['action_max_abs']),None)
    first_trajectory=next((r for r in rows if any(r[k]>THRESHOLDS[k] for k in ('target_error_m','tcp_error_m','jaw_error_rad'))),None)
    return {'thresholds':THRESHOLDS,'first_action_error':first_action,
            'first_trajectory_error':first_trajectory,'per_step':rows}


def capture(policy,seed=10000):
    env=PickupEnvV3()
    obs,_=env.reset(seed=seed)
    rows=[]
    observations=[obs.copy()]
    actions=[]
    previous=np.zeros(4,dtype=np.float32)
    try:
        for step in range(300):
            pre_q=env.data.qpos[:6].copy()
            pre_target=env.target.copy()
            pre_ctrl=env.data.ctrl[:6].copy()
            simtime=float(env.data.time)
            assert obs[-1]==np.float32(step/300)
            np.testing.assert_array_equal(obs[12:16],previous)
            np.testing.assert_allclose(obs[:6],pre_q,rtol=1e-6,atol=1e-7)
            oracle=expert_action(env)
            if isinstance(policy,str):
                act=oracle
            elif isinstance(policy,np.ndarray):
                if step>=len(policy): raise RuntimeError('Recorded actions ended before termination')
                act=policy[step]
            else:
                act=policy.predict(obs,deterministic=True)[0]
                np.testing.assert_array_equal(act,policy.predict(obs,deterministic=True)[0])
            act=np.asarray(act,dtype=np.float32)
            assert np.isfinite(act).all() and np.max(abs(act))<=1
            rows.append({'step':step,'phase':float(obs[-1]),'simtime_s':simtime,
                         'episode_time_s':simtime-env.episode_start_time,'obs':obs.tolist(),
                         'action':act.tolist(),'oracle_on_this_state':oracle.tolist(),
                         'target':pre_target.tolist(),'ctrl':pre_ctrl.tolist(),'q':pre_q.tolist(),
                         'ee':env.ee.tolist(),'object':env.obj.tolist()})
            obs,reward,done,trunc,info=env.step(act)
            np.testing.assert_allclose(env.target,np.clip(pre_target+act[:3]*.004,[.13,-.10,.01],[.34,.10,.23]),atol=1e-9)
            np.testing.assert_allclose(obs[6:12],(env.data.qpos[:6]-pre_q)/info['physics_dt_s'],rtol=1e-5,atol=1e-6)
            assert abs(env.data.ctrl[5]-(-.15+(float(act[3])+1)*.525))<1e-12
            np.testing.assert_allclose(obs[12:16],act,atol=0)
            rows[-1]['post']={'q':env.data.qpos[:6].tolist(),'target':env.target.tolist(),
                              'ee':env.ee.tolist(),'object':env.obj.tolist(),'info':info,'reward':reward}
            observations.append(obs.copy())
            actions.append(act.copy())
            previous=act.copy()
            if done or trunc: break
        return {'success':info['is_success'],'steps':len(actions),'termination':info['termination_reason'],
                'final_lift_m':info['lift_m'],'held_s':info['held_seconds'],'rows':rows},np.asarray(observations),np.asarray(actions)
    finally: env.close()


def hidden_state_probe():
    env=PickupEnvV3()
    try:
        obs,_=env.reset(seed=10000)
        before=expert_action(env)
        env.target[0]+=.008
        after=expert_action(env)
        result={'actor_observation_unchanged':np.array_equal(obs,env._obs()),
                'changed_software_command_x_m':.008,'expert_before':before.tolist(),'expert_after':after.tolist(),
                'evidence':'Controller-state counterexample, not proof it is the sole cause of a natural rollout failure.'}
        env.target[0]-=.008
        ctrl=env.data.ctrl[:6].copy()
        env.data.ctrl[0]+=.03
        result['arm_ctrl_observation_unchanged']=np.array_equal(obs,env._obs())
        result['gripper_command_is_derived_from_previous_action']=True
        env.data.ctrl[:6]=ctrl
        return result
    finally: env.close()


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--run',default='runs/v3-bc-diagnostic-20261209')
    parser.add_argument('--bc-seconds',type=float,default=120)
    args=parser.parse_args()
    out=Path(args.run)
    out.mkdir(parents=True,exist_ok=False)
    torch.set_num_threads(1)
    started=time.time()
    source=Path('runs/v3-proprio-fixed-development-20261209/checkpoints/initial-bc-000000000')
    source_hash=hashlib.sha256((source/'model.zip').read_bytes()).hexdigest()
    expert,observations,actions=capture('expert')
    atomic_json(out/'expert.json',expert)
    np.savez(out/'expert-recording.npz',observations=observations,actions=actions)
    recording=np.load(out/'expert-recording.npz')
    replay,replay_obs,_=capture(recording['actions'])
    atomic_json(out/'replay.json',replay)
    replay_error=float(np.max(np.abs(replay_obs-recording['observations'])))
    if not expert['success'] or not replay['success'] or replay_error>1e-6:
        raise RuntimeError('Expert/recording/controller inconsistency; refusing BC fitting')
    model=load_policy(source)
    original,_,_=capture(model)
    atomic_json(out/'original-bc.json',original)
    comparison=compare_rows(expert['rows'],original['rows'])
    atomic_json(out/'original-comparison.json',comparison)
    hybrids={}
    for component in ('XYZ','gripper'):
        hybrid,_,_=capture(RecordedComponent(model,actions,component))
        atomic_json(out/f'hybrid-expert-{component}.json',hybrid)
        hybrids[component]={key:value for key,value in hybrid.items() if key!='rows'}
    atomic_json(out/'hybrid-summary.json',{'warning':'Recorded expert component intervention, NOT learned-policy success.',
                                         'expert_component':hybrids})
    expert_obs=observations[:-1]
    expected=np.tile(expert_obs,(20,1))
    dataset_error=float(np.max(np.abs(model.demo_observations-expected)))
    action_dataset_error=float(np.max(np.abs(model.demo_actions-np.tile(actions,(20,1)))))
    with torch.no_grad():
        predictions=model.predict(expert_obs,deterministic=True)[0]
    forcing={'MSE':float(np.mean((predictions-actions)**2)),
             'max_abs_error':float(np.max(abs(predictions-actions))),
             'per_action_RMSE':np.sqrt(np.mean((predictions-actions)**2,axis=0)).tolist()}
    atomic_json(out/'teacher-forced-errors.json',{'summary':forcing,'predictions':predictions.tolist(),'expert_actions':actions.tolist()})
    probe=hidden_state_probe()
    atomic_json(out/'hidden-controller-state.json',probe)
    print('EXPERT_REPLAY',expert['success'],replay['success'],replay_error,flush=True)
    print('FIRST_DIVERGENCE',comparison['first_trajectory_error'],flush=True)
    print('DATA_ALIGNMENT',dataset_error,action_dataset_error,flush=True)
    optimizer=torch.optim.Adam(model.actor.parameters(),lr=.001)
    x=torch.as_tensor(expert_obs)
    y=torch.as_tensor(actions)
    fit_started=time.time()
    deadline=fit_started+args.bc_seconds
    milestones=[]
    steps=0
    while steps<20000 and time.time()<deadline:
        loss=(model.actor(x,deterministic=True)-y).square().mean()
        optimizer.zero_grad()
        loss.backward()
        optimizer.step()
        steps+=1
        if steps in (1000,5000,10000,20000):
            model.save(out/f'single-demo-bc-extra-{steps}')
            rollout,_,_=capture(model)
            atomic_json(out/f'single-demo-extra-{steps}.json',rollout)
            with torch.no_grad(): mse=float((model.actor(x,deterministic=True)-y).square().mean())
            milestones.append({'extra_BC_updates':steps,'training_MSE':mse,'success':rollout['success'],
                               'comparison':compare_rows(expert['rows'],rollout['rows'])})
            print('SINGLE_DEMO',steps,mse,rollout['success'],flush=True)
            if rollout['success']: break
    if not milestones or milestones[-1]['extra_BC_updates']!=steps:
        model.save(out/f'single-demo-bc-extra-{steps}')
        rollout,_,_=capture(model)
        atomic_json(out/f'single-demo-extra-{steps}.json',rollout)
        with torch.no_grad(): mse=float((model.actor(x,deterministic=True)-y).square().mean())
        milestones.append({'extra_BC_updates':steps,'training_MSE':mse,'success':rollout['success'],
                           'comparison':compare_rows(expert['rows'],rollout['rows'])})
    assert hashlib.sha256((source/'model.zip').read_bytes()).hexdigest()==source_hash
    result={'source_BC_model_sha256':source_hash,'expert_success':expert['success'],'replay_success':replay['success'],
            'replay_max_obs_error':replay_error,'recorded_demonstration_obs_error':dataset_error,
            'recorded_demonstration_action_error':action_dataset_error,'teacher_forced':forcing,
            'original_first_divergence':comparison['first_trajectory_error'],'hidden_state':probe,'hybrid_interventions':hybrids,
            'single_demo_milestones':milestones,'extra_BC_updates':steps,
            'BC_wall_budget_s':args.bc_seconds,'wall_seconds':time.time()-started,
            'RL_updates':0,'hardware_access':False,'final_test_seeds_used':False}
    atomic_json(out/'results.json',result)
    print('COMPLETE',steps,'extra BC updates; no RL',flush=True)


if __name__=='__main__': main()
