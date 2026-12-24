"""Bounded fresh BC plus verified-recovery DAgger. Never starts RL or hardware."""
import argparse,copy,hashlib,json,pickle,random,subprocess,time
from datetime import datetime
from pathlib import Path
import numpy as np
import torch
from stable_baselines3 import SAC
from so101_rl.learner import DemonstrationSAC
from so101_rl.procedural import action as expert
from so101_rl.persistence import atomic_json
from .env import ControllerEnv,snapshot,restore
from .contract import CONTRACT_ID,FIELDS,OFFSET,SCALE


def check_contract(path):
    data=json.loads((Path(path)/'contract.json').read_text())
    if data.get('contract_id')!=CONTRACT_ID or data.get('actor_dim')!=29:
        raise ValueError('Incompatible observation contract; do not reuse checkpoint/replay')
    if data.get('fields')!=FIELDS or data.get('normalization_offset')!=OFFSET.tolist() or data.get('normalization_scale')!=SCALE.tolist():
        raise ValueError('Observation layout/normalization mismatch; versioned checkpoint required')


def rank(result):
    if result.get('termination')=='budget' or (not result['success'] and result.get('early_comparison_steps',90)<90):
        return (-1,float('-inf'),float('-inf'))
    return (int(result['success']),-result['peak_early_tcp_m'],-max(result['early_action_rmse']))


def rollout(policy,deadline,*,initial=None,options=None,reference=None,collect=False):
    env=ControllerEnv()
    obs,_=env.reset(seed=10000,options=options)
    if initial is not None:obs=restore(env,initial)
    rows=[]; observations=[]; actions=[]; states=[]; max_hold=0.; max_lift=0.
    info={'is_success':False,'termination_reason':'budget'}
    try:
        while env.steps<300 and time.time()<deadline:
            oracle=expert(env)
            act=oracle if policy is None else policy.predict(obs,deterministic=True)[0]
            if collect and env.steps in (5,10,20,40,70):states.append((env.steps,snapshot(env)))
            observations.append(obs.copy());actions.append(oracle.copy())
            row={'step':env.steps,'time_s':env.steps*.02,'obs':obs.tolist(),'q':env.data.qpos[:6].tolist(),
                 'target':env.target.tolist(),'ctrl':env.data.ctrl[:6].tolist(),'ee':env.ee.tolist(),
                 'action':np.asarray(act).tolist(),'oracle_action_same_state':oracle.tolist(),
                 'object_xyz_evaluation_only':env.obj.tolist()}
            obs,reward,done,trunc,info=env.step(act)
            max_hold=max(max_hold,info['held_seconds']);max_lift=max(max_lift,info['lift_m'])
            row['post']={'ee':env.ee.tolist(),'target':env.target.tolist(),'q':env.data.qpos[:6].tolist(),
                         'reward':reward,'info':info}
            rows.append(row)
            if done or trunc:break
        early=[r for r in rows if r['step']<90]
        errors=np.array([np.array(r['action'])-r['oracle_action_same_state'] for r in early])
        diffs=[]
        if reference:
            refs={r['step']:r for r in reference['rows']}
            for row in rows:
                if row['step'] in refs:
                    r=refs[row['step']]
                    diffs.append({'step':row['step'],'time_s':row['time_s'],
                                  'tcp_error_m':float(np.linalg.norm(np.array(row['ee'])-r['ee'])),
                                  'tcp_xyz_error_m':(np.array(row['ee'])-r['ee']).tolist(),
                                  'target_error_m':float(np.linalg.norm(np.array(row['target'])-r['target']))})
        def peak(lo,hi):return max([r['tcp_error_m'] for r in diffs if lo<=r['step']<hi],default=0.)
        result={'success':bool(info['is_success']),'steps':len(rows),'termination':info['termination_reason'],
                'max_hold_s':max_hold,'max_lift_m':max_lift,'rows':rows,'trajectory_errors':diffs,
                'early_action_rmse':np.sqrt(np.mean(errors**2,axis=0)).tolist() if len(errors) else [float('inf')]*4,
                'early_action_max_abs':np.max(abs(errors),axis=0).tolist() if len(errors) else [float('inf')]*4,
                'peak_approach_tcp_m':peak(0,25),'peak_descent_tcp_m':peak(25,90),'peak_early_tcp_m':peak(0,90),
                'early_comparison_steps':sum(r['step']<90 for r in diffs),
                'first_tcp_over_5mm':next((r for r in diffs if r['tcp_error_m']>.005),None)}
        return result,np.asarray(observations,dtype=np.float32),np.asarray(actions,dtype=np.float32),states
    finally:env.close()


def save(model,optimizer,out,label,updates,x,y):
    path=out/'checkpoints'/label
    path.mkdir(parents=True,exist_ok=False)
    model.save(path/'model.zip')
    model.save_replay_buffer(path/'empty-replay.pkl')
    torch.save(optimizer.state_dict(),path/'bc-optimizer.pt')
    np.savez_compressed(path/'demonstrations.npz',observations=x,actions=y)
    atomic_json(path/'contract.json',{'contract_id':CONTRACT_ID,'actor_dim':29,'fields':FIELDS,
                                    'normalization_offset':OFFSET.tolist(),'normalization_scale':SCALE.tolist(),
                                    'BC_updates':updates,'RL_updates':model._n_updates,
                                    'checkpoint_semantics':'BC phase boundary; no exact mid-episode RL resume'})
    with (path/'rng.pkl').open('wb') as stream:
        pickle.dump({'python':random.getstate(),'numpy':np.random.get_state(),'torch':torch.get_rng_state()},stream)
    return path


def compact(result):return {key:value for key,value in result.items() if key not in ('rows','trajectory_errors')}


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--run',default='runs/v31-controller-repair-20261209')
    parser.add_argument('--end-time',required=True)
    parser.add_argument('--rounds',type=int,default=12)
    args=parser.parse_args()
    deadline=datetime.fromisoformat(args.end_time).timestamp()
    if deadline<=time.time():raise RuntimeError('Diagnostic deadline expired')
    started=time.time();out=Path(args.run);out.mkdir(parents=True,exist_ok=False)
    torch.set_num_threads(1)
    torch.manual_seed(20261210);np.random.seed(20261210);random.seed(20261210)
    atomic_json(out/'manifest.json',{'contract_id':CONTRACT_ID,'started':started,'deadline':deadline,
               'deadline_local':args.end_time,'maximum_budget_minutes':45,'hardware_access':False,'RL_updates':0,
               'source_sha':subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
               'fields':FIELDS,'normalization_offset':OFFSET.tolist(),'normalization_scale':SCALE.tolist(),
               'initialization':'fresh29-input128x128 actor and critics; fresh BC Adam; no old model/replay loaded',
               'data':'fresh nominal demonstration; only verified-success expert recovery continuations admitted',
               'task':'exact initial XY(.25,0),fixed24mm25g cube; same physical criterion as V2; no object jitter',
               'final_test_seeds_used':False,'selection':'pickup, then peak early TCP, then worst per-axis action RMSE'})
    (out/'source').mkdir()
    for p in Path('so101_rl_v31').glob('*.py'):(out/'source'/p.name).write_bytes(p.read_bytes())
    nominal,x,y,_=rollout(None,deadline)
    atomic_json(out/'expert.json',nominal)
    if not nominal['success']:raise RuntimeError('Nominal expert failed; no BC training')
    np.savez(out/'fresh-nominal-demonstration.npz',observations=x,actions=y)
    print('FRESH_EXPERT',nominal['success'],len(x),flush=True)
    env=ControllerEnv()
    model=DemonstrationSAC('MlpPolicy',env,device='cpu',seed=20261210,learning_rate=3e-4,
        buffer_size=50000,learning_starts=1000,batch_size=128,train_freq=1,gradient_steps=1,
        gamma=.99,tau=.005,ent_coef='auto_0.01',policy_kwargs={'net_arch':[128,128]},verbose=0)
    optimizer=torch.optim.Adam(model.actor.parameters(),lr=3e-4)
    assert model.replay_buffer.size()==0 and model._n_updates==0
    reports=[];recoveries=[];updates=0;best=None;best_path=None;successful=None
    dataset_origins=[{'kind':'fresh_nominal','transitions':len(x),'success':True}]
    seen=set()
    for iteration in range(args.rounds):
        if time.time()>deadline-90:break
        tx=torch.as_tensor(x);ty=torch.as_tensor(y)
        weights=1+3*(torch.abs(ty[:,:3]).amax(dim=1)>.1).float()
        for _ in range(2000):
            if time.time()>deadline-90:break
            indices=torch.multinomial(weights,512,replacement=True)
            loss=(model.actor(tx[indices],deterministic=True)-ty[indices]).square().mean()
            optimizer.zero_grad();loss.backward();optimizer.step();updates+=1
        with torch.no_grad():model.actor.log_std.weight.zero_();model.actor.log_std.bias.fill_(-3.)
        model.demo_observations=x.copy();model.demo_actions=y.copy()
        path=save(model,optimizer,out,f'bc-{updates:06d}',updates,x,y)
        candidate,_,_,states=rollout(model,deadline,reference=nominal,collect=True)
        atomic_json(out/f'rollout-{updates}.json',candidate)
        with torch.no_grad():
            fit_errors=(model.actor(torch.as_tensor(x),deterministic=True)-torch.as_tensor(y)).numpy()
        report={'updates':updates,'checkpoint':str(path.resolve()),'dataset_transitions':len(x),
                'teacher_forced_per_axis_rmse':np.sqrt(np.mean(fit_errors**2,axis=0)).tolist(),**compact(candidate)}
        reports.append(report)
        print('BC',json.dumps(report),flush=True)
        if best is None or rank(candidate)>rank(best):
            best=candidate;best_path=path
            atomic_json(out/'best.json',{'checkpoint':str(path.resolve()),'result':compact(candidate),'selection':'pickup; peak early TCP; action RMSE'})
        atomic_json(out/'progress.json',{'state':'BC','updates':updates,'reports':reports,'recoveries':recoveries,
                                       'remaining_seconds':deadline-time.time()})
        if candidate['success']:
            successful=(path,candidate)
            break
        # Only actual learner-visited snapshots; no nominal repetition as correction.
        for step,state in states:
            if time.time()>deadline-90:break
            state_hash=hashlib.sha256(state['physics'].tobytes()+state['task']['target'].tobytes()).hexdigest()
            if state_hash in seen:continue
            seen.add(state_hash)
            recovered,rx,ry,_=rollout(None,deadline,initial=state)
            entry={'after_BC_updates':updates,'visited_step':step,'state_sha256':state_hash,
                   'expert_recovers':recovered['success'],'transitions':len(rx),'termination':recovered['termination']}
            recoveries.append(entry)
            stem=f'recovery-{updates}-{step}'
            with (out/(stem+'-state.pkl')).open('wb') as stream:pickle.dump(state,stream)
            atomic_json(out/(stem+'.json'),recovered)
            if recovered['success']:
                np.savez_compressed(out/(stem+'-labels.npz'),observations=rx,actions=ry)
                x=np.concatenate([x,rx]);y=np.concatenate([y,ry]);dataset_origins.append(entry)
            print('RECOVERY',json.dumps(entry),flush=True)
    probes=[];repeats=[]
    if successful and time.time()<deadline-30:
        # Freeze before modest-start probes; these probes do not select a different policy.
        check_contract(successful[0])
        frozen=SAC.load(successful[0]/'model.zip',device='cpu')
        atomic_json(out/'frozen-baseline.json',{'checkpoint':str(successful[0].resolve()),
                    'model_sha256':hashlib.sha256((successful[0]/'model.zip').read_bytes()).hexdigest(),
                    'selection':'first successful repaired BC, frozen before perturbation probes'})
        for i in range(3):
            if time.time()>deadline-30:break
            result,_,_,_=rollout(frozen,deadline,reference=nominal)
            repeats.append(compact(result));atomic_json(out/f'reproducibility-{i}.json',result)
        for joint in range(6):
            for sign in (-1,1):
                if time.time()>deadline-20:break
                offset=np.zeros(6);offset[joint]=sign*.01
                options={'joint_offset_rad':offset.tolist()}
                reference,_,_,_=rollout(None,deadline,options=options)
                result,_,_,_=rollout(frozen,deadline,options=options,reference=reference)
                probes.append({'joint':joint,'offset_rad':sign*.01,'expert_success':reference['success'],**compact(result)})
                atomic_json(out/f'probe-joint{joint}-{sign}.json',result)
                print('START_PROBE',joint,sign,result['success'],flush=True)
    result={'nominal_expert':compact(nominal),'reports':reports,'recoveries':recoveries,
            'dataset_origins':dataset_origins,'reproducibility':repeats,'start_perturbations':probes,
            'BC_success':bool(successful),'updates':updates,'best_checkpoint':str(best_path.resolve()) if best_path else None,
            'baseline_checkpoint':str(successful[0].resolve()) if successful else None,
            'wall_seconds':time.time()-started,'deadline':deadline,'hardware_access':False,'RL_updates':0,
            'final_test_seeds_used':False,'new_contract_id':CONTRACT_ID}
    atomic_json(out/'results.json',result)
    atomic_json(out/'status.json',{'state':'complete','BC_success':bool(successful),'RL_updates':0})
    env.close()
    print('COMPLETE',json.dumps({k:v for k,v in result.items() if k not in ('reports','recoveries','dataset_origins','start_perturbations','reproducibility')}),flush=True)


if __name__=='__main__':main()
