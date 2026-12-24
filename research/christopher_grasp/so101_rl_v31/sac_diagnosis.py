"""Bounded one-factor SAC diagnostics and separately labelled corrective BC work."""
import argparse,copy,hashlib,json,pickle,random,time
from datetime import datetime
from pathlib import Path
import numpy as np
import torch
import torch.nn.functional as F
from stable_baselines3 import SAC
from stable_baselines3.common.logger import configure
from stable_baselines3.common.utils import polyak_update
from so101_rl.learner import DemonstrationSAC
from so101_rl.persistence import RunLock,atomic_json,isolated_rng
from so101_rl_v2.training import digest
from .env import ControllerEnv,restore,snapshot
from .repair import check_contract,rollout,compact
from .rl_compare import development_cases,evaluate,BudgetMonitor,checkpoint

ORIGINAL=Path('runs/v31-rl-comparison-20261209')
BC=Path('runs/v31-controller-repair-20261209/checkpoints/bc-016000')


def load_audit_model(path):
    # SB3 loads may seed global generators; inspection must not alter experiments.
    with isolated_rng():return SAC.load(path,device='cpu')


def discounted_returns(rewards,gamma=.99):
    result=np.zeros(len(rewards));value=0.
    for i in reversed(range(len(rewards))):value=float(rewards[i])+gamma*value;result[i]=value
    return result


def gaussian_kl(mu,log_std,ref_mu,ref_log_std):
    return .5*(torch.exp(2*(log_std-ref_log_std))+(mu-ref_mu).square()*torch.exp(-2*ref_log_std)-1+2*(ref_log_std-log_std)).mean()


def reject(value,baseline):
    return value['nominal']['successes']<baseline['nominal']['successes'] and value['perturbed']['successes']<=baseline['perturbed']['successes']


class DiagnosticSAC(DemonstrationSAC):
    def _update_learning_rate(self,optimizers):
        super()._update_learning_rate(optimizers)
        for group in self.actor.optimizer.param_groups:group['lr']*=getattr(self,'actor_lr_factor',1.)

    def _excluded_save_params(self):
        return super()._excluded_save_params()+['anchor_mu','anchor_logstd','anchor_observations']

    def train(self,gradient_steps,batch_size=64):
        hook=None
        if getattr(self,'anchor_beta',0)>0:
            def anchor(optimizer,args,kwargs):
                start=(self._n_updates*batch_size)%len(self.anchor_observations)
                indices=(torch.arange(batch_size)+start)%len(self.anchor_observations)
                with torch.enable_grad():
                    mu,ls,_=self.actor.get_action_dist_params(self.anchor_observations[indices])
                    penalty=self.anchor_beta*gaussian_kl(mu,ls,self.anchor_mu[indices],self.anchor_logstd[indices])
                    penalty.backward()
            hook=self.actor.optimizer.register_step_pre_hook(anchor)
        try:super().train(gradient_steps,batch_size)
        finally:
            if hook:hook.remove()


def load_initial():
    source=ORIGINAL/'checkpoints/initial-zero-updates';check_contract(source)
    env=ControllerEnv()
    model=DiagnosticSAC.load(source/'model.zip',env=env,device='cpu')
    model.load_replay_buffer(source/'replay.pkl')
    with (source/'state.pkl').open('rb') as stream:state=pickle.load(stream)
    model.get_env().reset();obs=restore(env,state['env'])
    model._last_obs=obs[None];model._last_episode_starts=np.ones(1,dtype=bool)
    model.set_logger(configure(folder=None,format_strings=[]))
    random.setstate(state['python']);np.random.set_state(state['numpy']);torch.set_rng_state(state['torch'])
    model.actor_lr_factor=1.;model.anchor_beta=0.
    assert model.num_timesteps==model._n_updates==0
    return model,env


def actor_metrics(model,observations,reference):
    obs=torch.as_tensor(observations,dtype=torch.float32)
    with isolated_rng(),torch.no_grad():
        mu,ls,_=model.actor.get_action_dist_params(obs)
        predicted=model.actor(obs,deterministic=True)
        ref=reference.actor(obs,deterministic=True)
        samples=torch.stack([model.actor(obs,deterministic=False) for _ in range(16)])
    return {'alpha':float(model.log_ent_coef.detach().exp()),
            'actor_lr':model.actor.optimizer.param_groups[0]['lr'],
            'critic_lr':model.critic.optimizer.param_groups[0]['lr'],
            'mean_std_pretanh':ls.exp().mean(0).tolist(),
            'mean_sample_std_action':samples.std(0).mean(0).tolist(),
            'deterministic_action_drift_RMSE':(predicted-ref).square().mean(0).sqrt().tolist(),
            'saturation_fraction_abs_over_098':(predicted.abs()>.98).float().mean(0).tolist()}


def critic_audit(model,replay,reference_paths):
    result={}
    for label,path in reference_paths.items():
        rows=json.loads(path.read_text())['rows']
        obs=torch.tensor([r['obs'] for r in rows],dtype=torch.float32)
        actions=torch.tensor([r['action'] for r in rows],dtype=torch.float32)
        returns=discounted_returns([r['post']['reward'] for r in rows])
        with torch.no_grad():q=torch.cat(model.critic(obs,actions),1).numpy()
        result[label]={'mean_Q1_Q2':q.mean(0).tolist(),'mean_discounted_physical_return':float(returns.mean()),
                       'RMSE_vs_discounted_physical_return':np.sqrt(np.mean((q-returns[:,None])**2,axis=0)).tolist(),
                       'mean_Q1_Q2_disagreement':float(np.mean(abs(q[:,0]-q[:,1])))}
    n=replay.size();indices=np.linspace(0,n-1,min(1024,n),dtype=int)
    obs=torch.as_tensor(replay.observations[indices,0]);act=torch.as_tensor(replay.actions[indices,0]);nxt=torch.as_tensor(replay.next_observations[indices,0])
    rewards=torch.as_tensor(replay.rewards[indices]);dones=torch.as_tensor(replay.dones[indices])
    with isolated_rng(),torch.no_grad():
        a,lp=model.actor.action_log_prob(nxt)
        tq=torch.cat(model.critic_target(nxt,a),1).min(1,keepdim=True).values
        target=rewards+(1-dones)*model.gamma*(tq-model.log_ent_coef.exp()*lp[:,None])
        q=torch.cat(model.critic(obs,act),1)
    result['one_step_soft_TD_RMSE']=((q-target).square().mean(0).sqrt()).tolist()
    result['qualification']='Deterministic logged-policy physical returns differ from stochastic maximum-entropy Q; this is a diagnostic discrepancy, NOT an unbiased soft-Q calibration estimate.'
    return result


def gradient_first_update(model,out,deadline):
    saved_method=model.actor.action_log_prob;cache={};records={}
    # Capture the actual replay observation of the actor's gradient-enabled call.
    def capture(obs):
        acts,lp=saved_method(obs)
        if torch.is_grad_enabled() and not cache:
            cache.update(actions=acts,log_prob=lp,alpha=float(model.log_ent_coef.detach().exp()),obs=obs)
        return acts,lp
    model.actor.action_log_prob=capture
    def after_critic(optimizer,args,kwargs):
        if not cache or records:return
        params=list(model.actor.parameters())
        minq=torch.cat(model.critic(cache['obs'],cache['actions']),1).min(1).values
        entropy=cache['alpha']*cache['log_prob'].mean();qterm=-minq.mean()
        ox=torch.as_tensor(model.demo_observations[:128]);oy=torch.as_tensor(model.demo_actions[:128])
        imitation=model.imitation_weight*(model.actor(ox,deterministic=True)-oy).square().mean()
        vectors={}
        for label,value in [('Q',qterm),('entropy',entropy),('teacher_imitation_fixed128',imitation)]:
            grads=torch.autograd.grad(value,params,retain_graph=True,allow_unused=True)
            vectors[label]=torch.cat([(torch.zeros_like(p) if g is None else g).flatten() for p,g in zip(params,grads)])
        records['norms']={k:float(v.norm()) for k,v in vectors.items()}
        records['cosine_Q_entropy']=float(torch.nn.functional.cosine_similarity(vectors['Q'][None],vectors['entropy'][None]))
        records['mean_log_prob']=float(cache['log_prob'].mean().detach());records['alpha_used']=cache['alpha']
        records['qualification']='Q/entropy gradients use actual first sampled batch after critic update; imitation gradient uses a fixed128 corpus slice, not necessarily the hook minibatch.'
    hook=model.critic.optimizer.register_step_post_hook(after_critic)
    monitor=BudgetMonitor(out,deadline)
    try:model.learn(1,callback=monitor,reset_num_timesteps=False)
    finally:hook.remove();model.actor.action_log_prob=saved_method
    if monitor.violation:raise RuntimeError('Reward/success invariant failure')
    return records


def warm_critic(model,steps,deadline):
    actor_hash=digest(model.actor.parameters());alpha=model.log_ent_coef.detach().clone()
    performed=0
    with isolated_rng():
        for _ in range(steps):
            if time.time()>=deadline:break
            batch=model.replay_buffer.sample(128)
            with torch.no_grad():
                na,lp=model.actor.action_log_prob(batch.next_observations)
                nxt=torch.cat(model.critic_target(batch.next_observations,na),1).min(1,keepdim=True).values
                target=batch.rewards+(1-batch.dones)*model.gamma*(nxt-model.log_ent_coef.exp()*lp[:,None])
            current=model.critic(batch.observations,batch.actions)
            loss=.5*sum(F.mse_loss(q,target) for q in current)
            model.critic.optimizer.zero_grad();loss.backward();model.critic.optimizer.step()
            polyak_update(model.critic.parameters(),model.critic_target.parameters(),model.tau);performed+=1
    assert actor_hash==digest(model.actor.parameters()) and torch.equal(alpha,model.log_ent_coef.detach())
    return performed


def references():return {c['id']:json.loads((ORIGINAL/f'expert-{c["id"]}.json').read_text()) for c in development_cases()}


def run_candidates(out,deadline):
    baseline=json.loads((ORIGINAL/'frozen-bc-summary.json').read_text());cases=development_cases();refs=references()
    bc=SAC.load(BC/'model.zip',device='cpu');corpus=np.load(BC/'demonstrations.npz')['observations']
    probes=corpus[np.linspace(0,len(corpus)-1,512,dtype=int)]
    paths={'expert':ORIGINAL/'expert-nominal-0.json','frozen_BC':ORIGINAL/'frozen-bc-nominal-0.json','failed_RL1000':ORIGINAL/'updates-1000-nominal-0.json'}
    first,env=load_initial()
    with (ORIGINAL/'checkpoints/rl-001000/replay.pkl').open('rb') as stream:last_buffer=pickle.load(stream)
    retention={name:bool(np.array_equal(getattr(first.replay_buffer,name)[:4460],getattr(last_buffer,name)[:4460])) for name in ('observations','next_observations','actions','rewards','dones')}
    audit={'replay':{'initial':4460,'final':last_buffer.size(),'capacity':last_buffer.buffer_size,'retained_demo_prefix':retention,
                     'demo_fraction_after_1000':4460/last_buffer.size(),'initial_unique_demo_obs':len(np.unique(first.replay_buffer.observations[:4460,0],axis=0))},
           'critic_initial':critic_audit(first,first.replay_buffer,paths),'actor_initial':actor_metrics(first,probes,bc)}
    # Loading SB3 artifacts sets global RNGs; preserve the initial probe stream.
    past=load_audit_model(ORIGINAL/'checkpoints/rl-001000/model.zip')
    audit['critic_saved_1000']=critic_audit(past,last_buffer,paths);audit['actor_saved_1000']=actor_metrics(past,probes,bc)
    probe_dir=out/'first-update-inspection';probe_dir.mkdir()
    audit['first_actor_update_gradients']=gradient_first_update(first,probe_dir,deadline-120)
    audit['actor_after_one_update']=actor_metrics(first,probes,bc)
    atomic_json(out/'saved-run-audit.json',audit);env.close()
    variants=[('critic-warmup',{'critic_only_updates':1000}),('actor-lr-0p1',{'actor_lr_factor':.1}),
              ('frozen-BC-KL-anchor',{'frozen_BC_KL_beta':1.}),('initial-alpha-0p001',{'initial_alpha':.001})]
    summaries=[]
    for name,factor in variants:
        if time.time()>deadline-120:break
        folder=out/name;folder.mkdir();model,env=load_initial();warm=0
        if 'critic_only_updates' in factor:warm=warm_critic(model,1000,deadline-120)
        if 'actor_lr_factor' in factor:model.actor_lr_factor=.1
        if 'initial_alpha' in factor:
            with torch.no_grad():model.log_ent_coef.fill_(np.log(.001))
        if 'frozen_BC_KL_beta' in factor:
            model.anchor_beta=1.;model.anchor_observations=torch.as_tensor(model.demo_observations)
            with torch.no_grad():model.anchor_mu,model.anchor_logstd,_=bc.actor.get_action_dist_params(model.anchor_observations)
        atomic_json(folder/'settings.json',{'one_factor':factor,'source':'exact saved zero-update model/replay/RNG','critic_warmup_performed':warm,
                    'unchanged':{'teacher_imitation_lambda':3,'actor_default_lr':.0003,'critic_lr':.0003,'entropy_optimizer_lr':.0003,'auto_alpha_initial_default':.01},
                    'anchor_definition':'KL(current Gaussian||frozen BC Gaussian), mean over batch and4actiondims; fixed corpus batches; no stochastic-RNG consumption',
                    'actor_hash_before_updates':digest(model.actor.parameters()),'critic_hash_before_updates':digest(model.critic.parameters()),
                    'actor':actor_metrics(model,probes,bc)})
        critic_before=critic_audit(model,model.replay_buffer,paths)
        checkpoints=[];reason='1000_update_cap'
        monitor=BudgetMonitor(folder,deadline-90)
        for goal in (1,10,50,100,250,500,1000):
            if time.time()>deadline-90:reason='budget';break
            model.learn(goal-model.num_timesteps,callback=monitor,reset_num_timesteps=False)
            cp=checkpoint(model,env,monitor,folder,f'updates-{model.num_timesteps:04d}')
            if monitor.violation:reason='objective_violation';break
            with isolated_rng():value=evaluate(model,folder,f'updates-{goal:04d}',cases,refs,deadline-60)
            item={'updates':model._n_updates,'cases':value,'actor':actor_metrics(model,probes,bc),'checkpoint':str(cp.resolve())}
            checkpoints.append(item);atomic_json(folder/'checkpoints.json',checkpoints)
            print('CANDIDATE',name,goal,value['nominal']['successes'],value['perturbed']['successes'],flush=True)
            if not value['complete']:reason='incomplete';break
            if reject(value,baseline):reason='nominal_loss_without_perturbed_gain';break
        summary={'name':name,'factor':factor,'reason':reason,'critic_before':critic_before,
                 'critic_after':critic_audit(model,model.replay_buffer,paths),'checkpoints':checkpoints,'SAC_updates':model._n_updates,
                 'critic_only_warmup':warm,'selection':'original BC reference remains selected; development screening only'}
        summaries.append(summary);atomic_json(folder/'results.json',summary);atomic_json(out/'RL-candidates.json',summaries);env.close()
    return summaries


def strengthen_bc(out,deadline):
    folder=out/'separate-BC-corrections';folder.mkdir()
    source=json.loads((ORIGINAL/'frozen-bc-summary.json').read_text());refs=references();cases=development_cases()
    model=SAC.load(BC/'model.zip',device='cpu');corpus=np.load(BC/'demonstrations.npz');x=corpus['observations'].copy();y=corpus['actions'].copy()
    random.seed(20261212);np.random.seed(20261212);torch.manual_seed(20261212)
    corrections=[]
    failed=[c for c in cases if any(r['case']==c['id'] and not r['success'] for r in source['cases'])]
    for case in failed:
        if time.time()>deadline-90:break
        env=ControllerEnv();obs,_=env.reset(seed=10000,options=case['options']);states=[]
        try:
            for _ in range(300):
                if env.steps in (0,20,70):states.append((env.steps,snapshot(env)))
                a=model.predict(obs,deterministic=True)[0];obs,_,done,_,_=env.step(a)
                if done:break
        finally:env.close()
        for step,state in states:
            if time.time()>deadline-90:break
            recovery,rx,ry,_=rollout(None,deadline-60,initial=state)
            stem=f'{case["id"]}-step{step}'
            atomic_json(folder/(stem+'.json'),recovery)
            with (folder/(stem+'-state.pkl')).open('wb') as stream:pickle.dump(state,stream)
            corrections.append({'case':case['id'],'visited_step':step,'expert_success':recovery['success'],'rows':len(rx)})
            if recovery['success']:
                np.savez_compressed(folder/(stem+'-labels.npz'),observations=rx,actions=ry)
                x=np.concatenate([x,rx]);y=np.concatenate([y,ry])
    atomic_json(folder/'recovery-admission.json',corrections)
    optimizer=torch.optim.Adam(model.actor.parameters(),lr=.0001);tx=torch.as_tensor(x);ty=torch.as_tensor(y)
    weights=1+3*(torch.abs(ty[:,:3]).amax(1)>.1).float();reports=[];best=None
    for goal in (1000,2000,4000,6000):
        start=reports[-1]['BC_updates'] if reports else 0
        performed=start
        for _ in range(goal-start):
            if time.time()>deadline-60:break
            ids=torch.multinomial(weights,512,replacement=True)
            loss=(model.actor(tx[ids],deterministic=True)-ty[ids]).square().mean()
            optimizer.zero_grad();loss.backward();optimizer.step();performed+=1
        if performed==start:break
        model.save(folder/f'bc-extra-{performed}')
        with isolated_rng():value=evaluate(model,folder,f'bc-extra-{performed}',cases,refs,deadline-20)
        report={'BC_updates':performed,'RL_updates':0,'evaluation':value,'dataset_rows':len(x)};reports.append(report)
        atomic_json(folder/'BC-results.json',reports)
        print('SEPARATE_BC',performed,value['nominal']['successes'],value['perturbed']['successes'],flush=True)
        if value['complete'] and value['nominal']['successes']==3 and (best is None or value['perturbed']['successes']>best['evaluation']['perturbed']['successes']):
            best=report;atomic_json(folder/'best-candidate.json',{'model':str((folder/f'bc-extra-{performed}.zip').resolve()),'result':value,'not_selected_over_original_reference_without_fresh_validation':True})
        if not value['complete'] or reject(value,source):break
    result={'recovery_attempts':corrections,'new_dataset_rows':len(x),'reports':reports,'best':best,
            'evidence':'Corrective BC fitting on inspected development starts; NOT RL improvement or fresh validation.'}
    atomic_json(folder/'results.json',result)
    np.savez_compressed(folder/'combined-corpus.npz',observations=x,actions=y)
    return result


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',default='runs/v31-sac-diagnostics-20261210');parser.add_argument('--end-time',required=True)
    args=parser.parse_args();deadline=datetime.fromisoformat(args.end_time).timestamp()
    if deadline<=time.time():raise RuntimeError('Expired diagnostic deadline')
    with RunLock(Path('runs'),'v31-rl-comparison.lock'):
        out=Path(args.run);out.mkdir(parents=True,exist_ok=False);started=time.time();torch.set_num_threads(1)
        source_hash=hashlib.sha256((BC/'model.zip').read_bytes()).hexdigest()
        atomic_json(out/'manifest.json',{'started':started,'deadline':deadline,'deadline_local':args.end_time,
                  'original_BC_hash':source_hash,'hardware_access':False,'lower_surface_curriculum_started':False,
                  'case_status':'same inspected development cases, not fresh tests','original_BC_stays_selected':True,
                  'candidate_actor_step_cap':1000,'candidate_screen_at':[1,10,50,100,250,500,1000]})
        (out/'source.py').write_bytes(Path(__file__).read_bytes())
        candidates=run_candidates(out,deadline)
        bc=strengthen_bc(out,deadline) if time.time()<deadline-90 else None
        assert hashlib.sha256((BC/'model.zip').read_bytes()).hexdigest()==source_hash
        atomic_json(out/'results.json',{'RL_candidates':candidates,'separate_BC':bc,'wall_seconds':time.time()-started,
                     'BC_hash_preserved':True,'selected_reference':str(BC.resolve()),'hardware_access':False,
                     'lower_surface_curriculum_started':False,'deadline':deadline})
        atomic_json(out/'status.json',{'state':'complete','original_BC_selected':True,'hardware_access':False})


if __name__=='__main__':main()
