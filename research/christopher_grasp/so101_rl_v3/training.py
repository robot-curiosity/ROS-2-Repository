"""Bounded local V3 development run, fresh training, no hardware or final-test use."""
import argparse,hashlib,json,pickle,random,subprocess,time
from pathlib import Path
import numpy as np
import torch
from stable_baselines3 import SAC
from so101_rl.learner import make_model,demonstrations
from so101_rl.persistence import atomic_json,isolated_rng
from so101_rl_v2.evaluation import episode,summary,final_seed_permission
from so101_rl_v2.training import ObjectiveMonitor
from .contract import CONTRACT_ID,FIELDS
from .env import PickupEnvV3


def prefer_success(candidate,current):
    return candidate['episodes']==10 and candidate['successes']>current['successes']


def consider_best(run,path,result,current):
    if prefer_success(result,current):
        atomic_json(Path(run)/'best.json',{'checkpoint':str(Path(path).resolve()),'successes':result['successes'],'kind':'rl'})
        return result
    return current


def clone_counted(model,observations,actions,updates,deadline):
    model.demo_observations=observations.copy()
    model.demo_actions=actions.copy()
    obs=torch.as_tensor(observations,device=model.device)
    acts=torch.as_tensor(actions,device=model.device)
    optimizer=torch.optim.Adam(model.actor.parameters(),lr=1e-3)
    executed=0
    loss=None
    while executed<updates and time.time()<deadline:
        indices=torch.randint(len(obs),(256,),device=model.device)
        value=(model.actor(obs[indices],deterministic=True)-acts[indices]).square().mean()
        optimizer.zero_grad()
        value.backward()
        optimizer.step()
        loss=float(value.detach().cpu())
        executed+=1
    if executed:
        with torch.no_grad():
            model.actor.log_std.weight.zero_()
            model.actor.log_std.bias.fill_(-3.)
    return loss,executed


def check_contract(path):
    record=json.loads((Path(path)/'contract.json').read_text())
    if record.get('contract_id')!=CONTRACT_ID or record.get('actor_dim')!=17:
        raise ValueError('Actor contract mismatch; never slice/reinterpret an old checkpoint')


def load_policy(path):
    check_contract(path)
    model=SAC.load(Path(path)/'model.zip',device='cpu')
    if model.actor.latent_pi[0].in_features!=17 or model.observation_space.shape!=(17,):
        raise ValueError('Saved actor architecture does not match contract')
    return model


def save(model,run,label):
    path=run/'checkpoints'/f'{label}-{model.num_timesteps:09d}'
    temporary=path.with_suffix('.partial')
    temporary.mkdir(parents=True,exist_ok=False)
    model.save(temporary/'model.zip')
    model.save_replay_buffer(temporary/'replay.pkl')
    atomic_json(temporary/'contract.json',{'contract_id':CONTRACT_ID,'actor_dim':17,'fields':FIELDS,
                'normalization':'identity','critic_inputs':'same17; no privileged critic',
                'reward_objective_id':model.get_env().envs[0].unwrapped.objective_id,
                'timesteps':model.num_timesteps,'updates':model._n_updates,
                'checkpoint_semantics':'phase boundary; model/optimizer/replay and RNG saved; exact mid-episode resume not implemented'})
    with (temporary/'rng.pkl').open('wb') as stream:
        pickle.dump({'python':random.getstate(),'numpy':np.random.get_state(),'torch':torch.get_rng_state()},stream)
    temporary.rename(path)
    return path


def evaluate(path,run,label,deadline):
    policy=load_policy(path)
    env=PickupEnvV3()
    rows=[]
    seeds=list(range(10000,10010))
    final_seed_permission(seeds)
    try:
        for i,seed in enumerate(seeds):
            row=episode(env,policy,seed,deadline,
                        run/f'{label}.mp4' if i==0 else None,
                        run/f'{label}.jsonl' if i==0 else None)
            if row is None: break
            rows.append(row)
    finally: env.close()
    result=summary(rows,10)
    result['evidence']='development only; deterministic fixed reset, repeated seeds are not independent random scenes'
    atomic_json(run/f'{label}.json',result)
    return result


def audit_v2(run):
    source=Path('runs/v2-20261208-night/initial_checkpoint.json')
    if not source.exists(): return
    path=Path(json.loads(source.read_text())['checkpoint'])
    policy=SAC.load(path/'model.zip',device='cpu')
    weights=policy.actor.latent_pi[0].weight.detach().cpu().numpy()
    atomic_json(run/'v2-actor-audit.json',{
        'checkpoint':str(path.resolve()),'model_sha256':hashlib.sha256((path/'model.zip').read_bytes()).hexdigest(),
        'actor_first_layer_inputs':policy.actor.latent_pi[0].in_features,
        'actor_feature_extractor':type(policy.actor.features_extractor).__name__,
        'critic_first_layer_inputs':policy.critic.qf0[0].in_features,
        'nonzero_actor_first_layer_weights_per_input':np.count_nonzero(weights,axis=0).tolist(),
        'interpretation':'All29 inputs are wired into actor. Nonzero weights establish connectivity, not causal importance. Critic receives29 plus4 actions.'})


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--run',default='runs/v3-proprio-fixed-development')
    parser.add_argument('--minutes',type=float,default=5)
    parser.add_argument('--steps',type=int,default=10000)
    args=parser.parse_args()
    if args.minutes<=0 or args.steps<=0: raise ValueError('Positive bounded budget required')
    started=time.time()
    deadline=started+args.minutes*60
    run=Path(args.run)
    run.mkdir(parents=True,exist_ok=False)
    torch.set_num_threads(1)
    audit_v2(run)
    manifest={'contract_id':CONTRACT_ID,'started_unix_s':started,'deadline_unix_s':deadline,
              'source_sha':subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
              'source_files_sha256':{str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in Path('so101_rl_v3').glob('*.py')},
              'task':{'object_center_xy_m':[.25,0],'xy_jitter_m':0,'cube_side_m':.024,'cube_mass_kg':.025,
                      'fixed_initial_robot_pose':True,'horizon_s':6,'domain_randomization':'none'},
              'actor':{'inputs':17,'hidden':[64,64],'normalization':'identity','fields':FIELDS},
              'initialization':{'pretrained_actor':'none; fresh17-input actor; requested BC5000 updates from20 new episodes seeds0-19; actual counts in initialization.json',
                  'teacher':'privileged procedural teacher; object access only for labels, not actor features',
                  'critic':'fresh random; same17 observations','optimizers':'fresh actor/critic Adam; BC uses separate Adam',
                  'entropy':'fresh auto0.01','replay':'empty before fresh V3 demonstrations; no V1/V2 replay loaded'},
              'development_seeds':[10000,10009],'final_test_seeds_used':False,'hardware_access':False,
              'limitation':'Blind fixed-location skill; object is free to move but actor cannot observe/recover from object displacement.'}
    atomic_json(run/'manifest.json',manifest)
    # Copy exact V3 source so an uncommitted local implementation is reproducible.
    (run/'source').mkdir()
    for source in Path('so101_rl_v3').glob('*.py'):
        (run/'source'/source.name).write_bytes(source.read_bytes())
    env=PickupEnvV3()
    model=make_model(env,'cpu',seed=20261209)
    assert model.observation_space.shape==(17,) and model.replay_buffer.size()==0
    obs,acts=demonstrations(model,env,20,deadline-60)
    if len(obs)==0: raise RuntimeError('Budget exhausted before demonstrations')
    loss,bc_updates=clone_counted(model,obs,acts,5000,deadline-60)
    demo_episodes=int(np.count_nonzero(obs[:,-1]==0))
    atomic_json(run/'initialization.json',{'actual_bc_updates':bc_updates,'actual_demonstration_episodes':demo_episodes,
                'actual_demo_transitions':len(obs),'SAC_updates':model._n_updates,
                'old_model_or_replay_loaded':False,'normalization':'identity'})
    model._last_obs=model.get_env().reset()
    model._last_episode_starts=np.ones(1,dtype=bool)
    initial=save(model,run,'initial-bc')
    assert model._n_updates==0
    if bc_updates!=5000 or demo_episodes!=20:
        atomic_json(run/'status.json',{'state':'incomplete_initialization_no_RL','bc_updates':bc_updates,'demo_episodes':demo_episodes})
        env.close()
        return
    with isolated_rng(): baseline=evaluate(initial,run,'initial-bc-validation',deadline)
    if baseline['episodes']!=10: raise RuntimeError('Incomplete initial baseline; no RL permitted')
    initial_hash=hashlib.sha256((initial/'model.zip').read_bytes()).hexdigest()
    atomic_json(run/'best.json',{'checkpoint':str(initial.resolve()),'successes':baseline['successes'],'kind':'initial_bc'})
    print('INITIAL_BC',baseline['successes'],baseline['episodes'],'UPDATES',model._n_updates,flush=True)
    monitor=ObjectiveMonitor(run)
    model.learning_starts=0
    results=[]
    best=baseline
    while model.num_timesteps<args.steps and time.time()<deadline-45:
        model.learn(min(1000,args.steps-model.num_timesteps),callback=monitor,reset_num_timesteps=False)
        if monitor.violation: raise RuntimeError('Objective violation; audit before any continuation')
        if model.num_timesteps%5000==0 or model.num_timesteps>=args.steps:
            path=save(model,run,'rl')
            with isolated_rng(): result=evaluate(path,run,f'rl-{model.num_timesteps}-validation',deadline)
            results.append({'steps':model.num_timesteps,'checkpoint':str(path.resolve()),'result':result})
            best=consider_best(run,path,result,best)
            print('RL_VALIDATION',model.num_timesteps,result['successes'],result['episodes'],flush=True)
        atomic_json(run/'status.json',{'state':'training','steps':model.num_timesteps,'updates':model._n_updates,'updated':time.time()})
    if not results or results[-1]['steps']!=model.num_timesteps:
        path=save(model,run,'phase-end')
        with isolated_rng(): result=evaluate(path,run,'phase-end-validation',deadline)
        results.append({'steps':model.num_timesteps,'checkpoint':str(path.resolve()),'result':result})
        best=consider_best(run,path,result,best)
    assert hashlib.sha256((initial/'model.zip').read_bytes()).hexdigest()==initial_hash
    last=results[-1]['result']
    pairs=list(zip(baseline['rows'],last['rows']))
    result={'baseline':baseline,'rl':results,'bc_mse':loss,'bc_updates':bc_updates,'demonstration_episodes':demo_episodes,'demonstration_transitions':len(obs),
            'initial_model_sha256_preserved':initial_hash,'wall_seconds':time.time()-started,
            'paired':{'initial_only':sum(a['success'] and not b['success'] for a,b in pairs),
                      'rl_only':sum(not a['success'] and b['success'] for a,b in pairs)},
            'final_test_seeds_used':False,'hardware_access':False}
    atomic_json(run/'results.json',result)
    lines=['# V3 fixed-location development results','',
           f'Initial BC: {baseline["successes"]}/{baseline["episodes"]} before any RL updates.',
           *[f'RL {r["steps"]} updates: {r["result"]["successes"]}/{r["result"]["episodes"]}.' for r in results],
           '',f'Paired last RL versus BC: {result["paired"]}.',
           'Equal pickup counts do not establish RL improvement. Returns alone do not establish improvement.',
           'All episodes use the same V2 physical success criterion, but V3 has zero XY jitter versus V2 8mm square.',
           'Development only: deterministic fixed reset; repeated seeds do not establish independent success probability.',
           'No final seeds used, hardware access, physical deployment, or object feedback. No slip recovery claim.',
           'Initial BC remains preserved; best.json retains earlier policy on pickup ties.',
           'Checkpoints preserve model/optimizers/replay/RNG; exact mid-episode continuation is not implemented.']
    (run/'RESULTS.md').write_text('\n'.join(lines))
    atomic_json(run/'status.json',{'state':'complete','steps':model.num_timesteps,'updated':time.time()})
    env.close()


if __name__=='__main__': main()
