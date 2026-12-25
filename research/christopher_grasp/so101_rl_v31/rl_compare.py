"""One locked, bounded BC-vs-SAC development comparison; no hardware transport."""
import argparse,hashlib,json,pickle,random,shutil,subprocess,time
from collections import Counter
from datetime import datetime
from pathlib import Path
import numpy as np
import torch
from stable_baselines3 import SAC
from so101_rl.learner import DemonstrationSAC,demonstrations
from so101_rl.persistence import RunLock,atomic_json,isolated_rng
from so101_rl_v2.training import ObjectiveMonitor,digest
from .env import ControllerEnv,snapshot
from .contract import CONTRACT_ID,FIELDS,OFFSET,SCALE
from .repair import check_contract,rollout,compact


def development_cases():
    cases=[{'id':f'nominal-{i}','group':'nominal','options':None} for i in range(3)]
    for joint in range(6):
        for sign in (-1,1):
            offset=np.zeros(6);offset[joint]=sign*.01
            cases.append({'id':f'joint{joint}-{sign:+d}','group':'perturbed','options':{'joint_offset_rad':offset.tolist()}})
    return cases


def regressed(candidate,baseline):
    return any(candidate[g]['successes']<baseline[g]['successes'] for g in ('nominal','perturbed'))


def better(candidate,current):
    return not regressed(candidate,current) and any(candidate[g]['successes']>current[g]['successes'] for g in ('nominal','perturbed'))


def failure_stage(result):
    """First trajectory-divergence stage; not proof of physical failure cause."""
    if result['success']:return 'success'
    first=result.get('first_tcp_over_5mm')
    if first:
        step=first['step']
        return 'approach' if step<25 else ('descent' if step<90 else ('closure' if step<190 else 'lift'))
    return 'closure' if result.get('max_hold_s',0)==0 else 'lift_hold'


def evaluate(policy,out,label,cases,references,deadline):
    rows=[];unscored=[]
    for case in cases:
        if time.time()>=deadline:break
        result,_,_,_=rollout(policy,deadline,options=case['options'],reference=references[case['id']])
        atomic_json(out/f'{label}-{case["id"]}.json',result)
        row={'case':case['id'],'group':case['group'],'options':case['options'],
             **compact(result),'first_divergence_stage':failure_stage(result)}
        if result['termination']=='budget':
            unscored.append(row)
            break
        rows.append(row)
    summary={'cases':rows,'unscored_cases':unscored,'complete':len(rows)==len(cases) and not unscored}
    for group in ('nominal','perturbed'):
        subset=[r for r in rows if r['group']==group]
        summary[group]={'successes':sum(r['success'] for r in subset),'episodes':len(subset),
                        'first_divergence_stages_on_failed_episodes':dict(Counter(r['first_divergence_stage'] for r in subset if not r['success'])),
                        'mean_peak_approach_tcp_m':float(np.mean([r['peak_approach_tcp_m'] for r in subset])) if subset else None,
                        'mean_peak_descent_tcp_m':float(np.mean([r['peak_descent_tcp_m'] for r in subset])) if subset else None,
                        'worst_peak_approach_tcp_m':max([r['peak_approach_tcp_m'] for r in subset],default=None),
                        'worst_peak_descent_tcp_m':max([r['peak_descent_tcp_m'] for r in subset],default=None)}
    atomic_json(out/f'{label}-summary.json',summary)
    print('EVALUATION',label,json.dumps({g:summary[g] for g in ('nominal','perturbed')}),flush=True)
    return summary


class BudgetMonitor(ObjectiveMonitor):
    def __init__(self,out,train_until):
        super().__init__(out);self.train_until=train_until
    def _on_step(self):
        valid=super()._on_step()
        return valid and time.time()<self.train_until


def checkpoint(model,env,monitor,out,label):
    path=out/'checkpoints'/label;path.mkdir(parents=True,exist_ok=False)
    model.save(path/'model.zip');model.save_replay_buffer(path/'replay.pkl')
    atomic_json(path/'contract.json',{'contract_id':CONTRACT_ID,'actor_dim':29,'fields':FIELDS,
        'normalization_offset':OFFSET.tolist(),'normalization_scale':SCALE.tolist(),
        'timesteps':model.num_timesteps,'RL_updates':model._n_updates,'BC_source_updates':16000})
    with (path/'state.pkl').open('wb') as stream:
        pickle.dump({'env':snapshot(env),'monitor':monitor.state,'python':random.getstate(),
                     'numpy':np.random.get_state(),'torch':torch.get_rng_state(),
                     'note':'No automatic restart/resume in this bounded comparison'},stream)
    atomic_json(out/'latest.json',{'checkpoint':str(path.resolve()),'timesteps':model.num_timesteps,'RL_updates':model._n_updates})
    return path


def run(args):
    out=Path(args.run)
    with RunLock(Path('runs'),'v31-rl-comparison.lock'):
        out.mkdir(parents=True,exist_ok=False)
        started=time.time();deadline=min(started+900,datetime.fromisoformat(args.end_time).timestamp())
        if deadline-started<180:raise RuntimeError('Insufficient remaining evaluation reserve')
        torch.set_num_threads(1)
        plan=json.loads(Path('runs/v31-controller-repair-20261209/rl-comparison-plan.json').read_text())
        source=Path(plan['baseline']['checkpoint']);check_contract(source)
        if hashlib.sha256((source/'model.zip').read_bytes()).hexdigest()!=plan['baseline']['model_sha256']:
            raise RuntimeError('Frozen BC hash mismatch')
        hashes={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in source.iterdir() if p.is_file()}
        frozen=out/'frozen-bc';shutil.copytree(source,frozen)
        cases=development_cases()
        atomic_json(out/'manifest.json',{'started':started,'deadline':deadline,'train_until':deadline-120,
             'max_SAC_steps':5000,'max_wall_seconds':900,'evaluation_every_steps':1000,'contract_id':CONTRACT_ID,
             'cases':cases,'case_status':'previously inspected development cases; nominal repeats deterministic',
             'source_sha':subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
             'BC_source':str(source.resolve()),'frozen_files_sha256':hashes,'hardware_access':False,
             'final_test_seeds_used':False,'stop_on_regression':'any nominal or perturbed pickup-count drop from BC',
             'selection':'pickup counts only; retain initial model on equal counts; no return selection'})
        (out/'source').mkdir()
        for p in Path('so101_rl_v31').glob('*.py'):(out/'source'/p.name).write_bytes(p.read_bytes())
        bc=SAC.load(frozen/'model.zip',device='cpu')
        references={}
        for case in cases:
            reference,_,_,_=rollout(None,deadline,options=case['options'])
            if reference['termination']=='budget':raise RuntimeError('Reference evaluation incomplete')
            references[case['id']]=reference
            atomic_json(out/f'expert-{case["id"]}.json',reference)
        with isolated_rng():baseline=evaluate(bc,out,'frozen-bc',cases,references,deadline)
        if not baseline['complete'] or baseline['nominal']['successes']!=3:
            raise RuntimeError('BC baseline incomplete or nominal pickup failed')
        env=ControllerEnv()
        model=DemonstrationSAC('MlpPolicy',env,device='cpu',seed=20261211,learning_rate=3e-4,
            buffer_size=50000,learning_starts=0,batch_size=128,train_freq=1,gradient_steps=1,
            gamma=.99,tau=.005,ent_coef='auto_0.01',policy_kwargs={'net_arch':[128,128]},verbose=0)
        critic_hash=digest(model.critic.parameters())
        model.actor.load_state_dict(bc.actor.state_dict())
        assert digest(model.actor.parameters())==digest(bc.actor.parameters())
        assert digest(model.critic.parameters())==critic_hash
        assert not model.actor.optimizer.state and not model.critic.optimizer.state
        assert model.replay_buffer.size()==0 and model._n_updates==0
        # Fresh rewards/terminals under unchanged V3.1; no old replay read.
        fresh_obs,fresh_actions=demonstrations(model,env,20,deadline-120)
        corpus=np.load(frozen/'demonstrations.npz')
        model.demo_observations=corpus['observations'].copy();model.demo_actions=corpus['actions'].copy()
        if model.demo_observations.shape[1]!=29:raise RuntimeError('Invalid imitation corpus contract')
        model.imitation_weight=3.0
        model._last_obs=model.get_env().reset();model._last_episode_starts=np.ones(1,dtype=bool)
        atomic_json(out/'initialization.json',{
            'actor':{'reused':'entire frozen actor state_dict including log_std,128x128','parameters_sha256':digest(model.actor.parameters()),
                     'source_model_sha256':hashes['model.zip']},
            'supervised_labels':{'reused':'compatible frozen BC observations/actions for existing imitation regularizer',
                                 'rows':len(model.demo_observations),'lambda_MSE':3.0,'file_sha256':hashes['demonstrations.npz']},
            'critics':{'reused':False,'fresh_seed':20261211,'parameters_sha256':critic_hash,'target':'fresh copy of fresh critic'},
            'optimizers':'fresh actor/critic Adam3e-4, empty states; BC optimizer NOT reused',
            'entropy':'fresh auto0.01, fresh optimizer','normalization':{'reused':True,'offset':OFFSET.tolist(),'scale':SCALE.tolist()},
            'replay':{'old_buffer_loaded':False,'before_generation':0,'new_transitions':model.replay_buffer.size(),
                      'expert_episodes_started':int(np.count_nonzero(fresh_obs[:,16]==0)),'reward_objective':env.objective_id},
            'SAC_updates_before_initial_evaluation':model._n_updates})
        monitor=BudgetMonitor(out,deadline-120)
        initial=checkpoint(model,env,monitor,out,'initial-zero-updates')
        with isolated_rng():zero=evaluate(model,out,'updates-0000',cases,references,deadline)
        if not zero['complete']:raise RuntimeError('Zero-update evaluation incomplete; no training')
        for a,b in zip(baseline['cases'],zero['cases']):
            if a['success']!=b['success']:raise RuntimeError('Copied actor changed initial outcome')
            aa=json.loads((out/f'frozen-bc-{a["case"]}.json').read_text())['rows']
            bb=json.loads((out/f'updates-0000-{b["case"]}.json').read_text())['rows']
            np.testing.assert_array_equal(np.asarray([r['action'] for r in aa]),np.asarray([r['action'] for r in bb]))
        assert model._n_updates==0
        best=zero;selected=initial
        atomic_json(out/'best.json',{'checkpoint':str(initial.resolve()),'kind':'initial_BC','counts':{g:zero[g] for g in ('nominal','perturbed')}})
        evaluations=[{'steps':0,'updates':0,'checkpoint':str(initial.resolve()),'evaluation':zero}]
        reason='5000_step_limit'
        while model.num_timesteps<5000:
            if time.time()>=deadline-120:reason='time_budget';break
            model.learn(min(1000,5000-model.num_timesteps),callback=monitor,reset_num_timesteps=False)
            path=checkpoint(model,env,monitor,out,f'rl-{model.num_timesteps:06d}')
            if monitor.violation:reason='objective_violation';break
            with isolated_rng():value=evaluate(model,out,f'updates-{model.num_timesteps:04d}',cases,references,deadline)
            evaluations.append({'steps':model.num_timesteps,'updates':model._n_updates,'checkpoint':str(path.resolve()),'evaluation':value})
            atomic_json(out/'evaluations.json',evaluations)
            if not value['complete']:reason='evaluation_incomplete';break
            if regressed(value,baseline):reason='pickup_regression';break
            if better(value,best):
                best=value;selected=path
                atomic_json(out/'best.json',{'checkpoint':str(path.resolve()),'kind':'RL','counts':{g:value[g] for g in ('nominal','perturbed')}})
        for name,value in hashes.items():
            assert hashlib.sha256((source/name).read_bytes()).hexdigest()==value
            assert hashlib.sha256((frozen/name).read_bytes()).hexdigest()==value
        last=evaluations[-1]['evaluation']
        paired={}
        for group in ('nominal','perturbed'):
            pairs=[(a,b) for a,b in zip(baseline['cases'],last['cases']) if a['group']==group]
            paired[group]={'BC_only':sum(a['success'] and not b['success'] for a,b in pairs),
                           'RL_only':sum(not a['success'] and b['success'] for a,b in pairs)}
        result={'reason':reason,'timesteps':model.num_timesteps,'SAC_updates':model._n_updates,
                'wall_seconds':time.time()-started,'baseline':baseline,'evaluations':evaluations,
                'selected_checkpoint':str(selected.resolve()),'paired_last_vs_BC':paired,
                'baseline_preserved_hashes':True,'hardware_access':False,'final_test_seeds_used':False}
        atomic_json(out/'results.json',result)
        atomic_json(out/'status.json',{'state':'complete','reason':reason,'timesteps':model.num_timesteps,'SAC_updates':model._n_updates})
        env.close()
        print('COMPLETE',reason,model.num_timesteps,model._n_updates,flush=True)


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--run',default='runs/v31-rl-comparison-20261209')
    parser.add_argument('--end-time',required=True)
    args=parser.parse_args()
    run(args)


if __name__=='__main__':main()
