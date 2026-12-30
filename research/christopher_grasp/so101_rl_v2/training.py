"""Bounded V2 SAC runner with initialization baseline and objective monitoring."""
import argparse,json,os,time,hashlib,subprocess,traceback,shutil
from pathlib import Path
from datetime import datetime
from importlib.metadata import distributions
import numpy as np
import torch
from stable_baselines3 import SAC
from stable_baselines3.common.callbacks import BaseCallback
from so101_rl.config import ROOT,MODEL_REVISION,TaskConfig
from so101_rl.learner import make_model,demonstrations
from so101_rl.persistence import RunLock,atomic_json,isolated_rng
from .env import PickupEnvV2
from .checkpoints import save_v2,restore_v2
from . import OBJECTIVE_ID
from .evaluation import validation,final_comparison,COMPONENTS
from .budget import resolve_deadline


def digest(parameters):
    value=hashlib.sha256()
    for parameter in parameters:
        value.update(parameter.detach().cpu().numpy().tobytes())
    return value.hexdigest()


def prefer_pickup(candidate,current):
    return candidate['episodes']==10 and candidate['successes']>current.get('successes',-1)


def objective_violation(info,done,episode_return):
    if info['is_success'] and (not done or info['held_seconds']<.5-1e-9 or info['lift_m']<.03 or info['table_support'] or not info['grasp_contact']):
        return 'Success disagrees with physical hold criterion'
    if done and not info['is_success'] and episode_return>1e-5:
        return 'Unsuccessful episode earned positive V2 return'
    return None


class ObjectiveMonitor(BaseCallback):
    def __init__(self,run,state=None):
        super().__init__()
        self.run=run
        self.state=state or {'components':{name:0. for name in COMPONENTS},'return':0.,'steps':0,'episodes':0,'max_lift':0.,'max_hold':0.}
        self.violation=None

    def _on_step(self):
        info=self.locals['infos'][0]
        reward=float(self.locals['rewards'][0])
        done=bool(self.locals['dones'][0])
        terms=info['reward_components']
        expected=sum(terms[name] for name in COMPONENTS)
        self.state['return']+=reward
        self.state['steps']+=1
        for name in COMPONENTS:
            self.state['components'][name]+=terms[name]
        self.state['max_lift']=max(self.state['max_lift'],info['lift_m'])
        self.state['max_hold']=max(self.state['max_hold'],info['held_seconds'])
        issue=objective_violation(info,done,self.state['return'])
        if abs(expected-reward)>1e-5 or not 0<=terms['potential_next']<=2.000001 or (done and terms['potential_next']!=0):
            issue='Reward accounting/potential invariant failed'
        if info['is_success'] and terms['success_bonus']!=10:
            issue='Success bonus disagrees with completion'
        if issue:
            safe_info={key:value for key,value in info.items() if key!='terminal_observation'}
            self.violation={'issue':issue,'timesteps':self.num_timesteps,'info':safe_info,'episode':self.state}
            atomic_json(self.run/'objective_violation.json',self.violation)
            return False
        if done:
            row={'timesteps':self.num_timesteps,'success':info['is_success'],'termination':info['termination_reason'],**self.state}
            with (self.run/'training_episodes.jsonl').open('a') as stream:
                stream.write(json.dumps(row)+'\n')
            self.state={'components':{name:0. for name in COMPONENTS},'return':0.,'steps':0,'episodes':self.state['episodes']+1,'max_lift':0.,'max_hold':0.}
        return True


def checkpoint(model,env,run,tag,monitor):
    return save_v2(model,env,run,tag,extra_json={'monitor.json':monitor.state})


def select(run,path,result,kind='best_sac.json'):
    if kind=='best_sac.json' and json.loads((path/'metadata.json').read_text())['updates']<=0:
        return
    target=run/kind
    current=json.loads(target.read_text()) if target.exists() else {'successes':-1}
    if prefer_pickup(result,current):
        atomic_json(target,{'checkpoint':str(path.resolve()),'successes':result['successes'],'episodes':result['episodes'],
                            'selection':'pickup count only; earliest checkpoint retained on ties'})


def validation_due(run,path):
    marker=run/'validated'/f'{path.name}.json'
    return not marker.exists() or json.loads(marker.read_text())['episodes']!=10


def validate_checkpoint(run,path,deadline):
    directory=run/'validated'
    directory.mkdir(exist_ok=True)
    marker=directory/f'{path.name}.json'
    if validation_due(run,path):
        with isolated_rng():
            result=validation(SAC.load(path/'model.zip',device='cpu'),deadline)
        atomic_json(marker,result)
        with (run/'validation.jsonl').open('a') as stream:
            stream.write(json.dumps({'timesteps':json.loads((path/'metadata.json').read_text())['timesteps'],'checkpoint':str(path),'result':result})+'\n')
    else:
        result=json.loads(marker.read_text())
    select(run,path,result)
    select(run,path,result,'best_overall.json')
    return result


def source_hashes():
    paths=list((ROOT/'so101_rl_v2').glob('*.py'))
    paths += [ROOT/'so101_rl'/name for name in ('env.py','success.py','config.py','scene.py','control.py','learner.py','persistence.py')]
    return {str(path.relative_to(ROOT)):hashlib.sha256(path.read_bytes()).hexdigest() for path in paths}


def initialize(run,manifest):
    source=Path(manifest['actor_source'])
    source_record=json.loads((source/'metadata.json').read_text())
    if source_record['updates']!=0 or source_record['timesteps']!=0:
        raise RuntimeError('Initializer must be the pre-SAC V2 BC checkpoint')
    source_objective=json.loads((source/'objective.json').read_text())
    if source_objective['objective_id']!=OBJECTIVE_ID:
        raise RuntimeError('Initializer has wrong objective version')
    pretrained=SAC.load(source/'model.zip',device='cpu')
    env=PickupEnvV2()
    model=make_model(env,'cpu',seed=20261206)
    critic_before=digest(model.critic.parameters())
    model.actor.load_state_dict(pretrained.actor.state_dict())
    actor_source=digest(pretrained.actor.parameters())
    assert digest(model.actor.parameters())==actor_source
    assert digest(model.critic.parameters())==critic_before
    assert len(model.actor.optimizer.state)==len(model.critic.optimizer.state)==0
    assert model.replay_buffer.size()==0 and model._n_updates==0
    obs,acts=demonstrations(model,env,20,deadline=manifest['train_until'])
    if len(obs)==0:
        raise RuntimeError('No fresh V2 demonstrations collected before deadline')
    model.demo_observations=obs
    model.demo_actions=acts
    model.learning_starts=0
    model._last_obs=model.get_env().reset()
    model._last_episode_starts=np.ones(1,dtype=bool)
    monitor=ObjectiveMonitor(run)
    provenance={'actor':{'source':str(source.resolve()),'source_model_sha256':hashlib.sha256((source/'model.zip').read_bytes()).hexdigest(),
                         'parameters_sha256':actor_source,'pretraining':'5000 Adam BC steps, lr 0.001, batch256, 20 V2 procedural episodes seeds0-19; no SAC updates',
                         'copied':'actor state_dict only, including log_std=-3 initialization'},
                'demonstrations':{'episodes':20,'seeds':[0,19],'newly_simulated_transitions':len(obs),'rewards':'new corrected V2 rewards, regenerated now'},
                'critic':{'initialization':'fresh random seed20261206; no critic state inherited','parameters_sha256':critic_before,'target':'fresh copy of fresh critic'},
                'optimizers':{'actor':'fresh Adam lr0.0003, state empty','critic':'fresh Adam lr0.0003, state empty','BC_optimizer':'not inherited',
                              'entropy':'fresh auto alpha0.01 and fresh optimizer'},
                'normalization':{'type':'identity','observation_dim':29,'running_statistics':'none'},
                'replay':{'before_demonstrations':0,'initial_transitions':model.replay_buffer.size(),'old_replay_loaded':False},
                'imitation_penalty_weight':model.imitation_weight,'SAC_updates_before_initial_evaluation':model._n_updates}
    atomic_json(run/'initialization.json',provenance)
    initial=checkpoint(model,env,run,'initial-v2',monitor)
    atomic_json(run/'initial_checkpoint.json',{'checkpoint':str(initial.resolve())})
    before=digest(model.actor.parameters())
    with isolated_rng():
        result=validation(SAC.load(initial/'model.zip',device='cpu'),deadline=manifest['train_until'],video=run/'initial-validation.mp4',trace=run/'initial-validation.jsonl')
    assert before==digest(model.actor.parameters()) and model._n_updates==0
    atomic_json(run/'initial_validation.json',dict(result,SAC_updates=0,actor_parameters_sha256=before))
    if result['episodes']!=10:
        raise RuntimeError('Initial validation incomplete; no SAC updates permitted before baseline evaluation')
    select(run,initial,result,'best_overall.json')
    print('INITIAL_VALIDATION',result['successes'],result['episodes'],'SAC_UPDATES',model._n_updates,flush=True)
    return model,env,monitor


def train(args):
    torch.set_num_threads(1)
    run=Path(args.run).resolve()
    run.mkdir(parents=True,exist_ok=True)
    with RunLock(run):
        if args.resume:
            manifest=json.loads((run/'manifest.json').read_text())
            if manifest['objective_id']!=OBJECTIVE_ID:
                raise RuntimeError('Wrong objective; do not reuse replay')
            if manifest.get('source_files_sha256') and manifest['source_files_sha256']!=source_hashes():
                raise RuntimeError('Training source changed since launch; refusing incompatible resume')
            if (run/'objective_violation.json').exists():
                raise RuntimeError('Objective violation requires audit; automatic resume refused')
            if (run/'final_selection.json').exists():
                result=final_comparison(run,manifest)
                atomic_json(run/'status.json',{'state':'complete' if result['complete'] else 'evaluation_incomplete','updated_timestamp':time.time()})
                return
            path=Path(json.loads((run/'latest.json').read_text())['checkpoint'])
            env=PickupEnvV2()
            model=restore_v2(path,env)
            monitor=ObjectiveMonitor(run,json.loads((path/'monitor.json').read_text()))
            if not (run/'initial_checkpoint.json').exists():
                if model.num_timesteps or model._n_updates:
                    raise RuntimeError('Missing initialization provenance; refusing to guess')
                atomic_json(run/'initial_checkpoint.json',{'checkpoint':str(path.resolve())})
            if not (run/'initial_validation.json').exists() or json.loads((run/'initial_validation.json').read_text())['episodes']!=10:
                with isolated_rng():
                    initial=Path(json.loads((run/'initial_checkpoint.json').read_text())['checkpoint'])
                    result=validation(SAC.load(initial/'model.zip',device='cpu'),manifest['train_until'])
                atomic_json(run/'initial_validation.json',dict(result,SAC_updates=0))
                if result['episodes']!=10:
                    raise RuntimeError('Initial validation still incomplete; training remains blocked')
                select(run,initial,result,'best_overall.json')
            if model._n_updates>0:
                validate_checkpoint(run,path,manifest['deadline'])
        else:
            if (run/'manifest.json').exists():
                raise RuntimeError('Run exists; use resume, never overwrite')
            deadline=resolve_deadline(args.end_time,args.hours,time.time())
            args.end_time=datetime.fromtimestamp(deadline).astimezone().isoformat()
            if deadline-time.time()<60:
                raise RuntimeError('Deadline too close for initialization')
            source_sha=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip()
            manifest={'started_timestamp':time.time(),'started_at':datetime.now().astimezone().isoformat(),'end_time':args.end_time,'deadline':deadline,
                      'train_until':deadline-args.eval_reserve,'eval_reserve_seconds':args.eval_reserve,'objective_id':OBJECTIVE_ID,
                      'source_sha':source_sha,'model_revision':MODEL_REVISION,'actor_source':str(Path(args.actor_source).resolve()),
                      'source_files_sha256':source_hashes(),
                      'task':TaskConfig().dict(),'normalization':{'type':'identity','observation_dim':29},'seed':20261206,
                      'validation_seeds':[10000,10009],'final_seed_start':args.final_start,'final_episodes':args.final_episodes,
                      'v1_pinned_model':str((ROOT/'runs/reward-audit/frozen/300000/model.zip').resolve()),
                      'objective':'gamma-consistent bounded potential; one-time completion; physical hold unchanged',
                      'hardware_deployment_enabled':False,'curriculum_broadened':False,
                      'versions':sorted({d.metadata['Name']:d.version for d in distributions()}.items())}
            atomic_json(run/'manifest.json',manifest)
            model,env,monitor=initialize(run,manifest)
        before=digest(model.actor.parameters())
        last_eval=(model.num_timesteps//25000)*25000
        while time.time()<manifest['train_until'] and not (run/'PAUSE').exists():
            episode_log=run/'training_episodes.jsonl'
            if shutil.disk_usage(run).free<1024**3 or (episode_log.exists() and episode_log.stat().st_size>100*1024**2):
                (run/'PAUSE').write_text('Disk/log bound reached; checkpoint pause, no final seeds.\n')
                break
            model.learn(1000,callback=monitor,reset_num_timesteps=False)
            if monitor.violation:
                model.save(run/'model-at-objective-violation')
                atomic_json(run/'status.json',{'state':'paused_objective_violation','timesteps':model.num_timesteps,'updated_timestamp':time.time()})
                return
            if model.num_timesteps-last_eval>=25000:
                path=checkpoint(model,env,run,'periodic-v2',monitor)
                result=validate_checkpoint(run,path,manifest['train_until'])
                print('VALIDATION',model.num_timesteps,result['successes'],result['episodes'],result['mean_components'],flush=True)
                last_eval=model.num_timesteps
            status={'state':'training','pid':os.getpid(),'timesteps':model.num_timesteps,'updates':model._n_updates,
                    'updated_timestamp':time.time(),'deadline':manifest['deadline'],'train_until':manifest['train_until'],
                    'elapsed_seconds':time.time()-manifest['started_timestamp'],'actor_changed_since_resume':digest(model.actor.parameters())!=before}
            atomic_json(run/'status.json',status)
            if model.num_timesteps%5000==0:
                print(json.dumps(status),flush=True)
        path=checkpoint(model,env,run,'phase-end-v2',monitor)
        if (run/'PAUSE').exists():
            atomic_json(run/'status.json',{'state':'paused_checkpointed','timesteps':model.num_timesteps,'checkpoint':str(path),'updated_timestamp':time.time()})
            return
        if model._n_updates<=0:
            atomic_json(run/'status.json',{'state':'initialization_only','timesteps':model.num_timesteps,'updated_timestamp':time.time()})
            (run/'RESULTS.md').write_text('Initialization only: no SAC updates completed. No trained-policy or final-test success claimed. Reserved final seeds not used.\n')
            return
        result=validate_checkpoint(run,path,manifest['deadline'])
        atomic_json(run/'phase_end_validation.json',result)
        select(run,path,result)
        select(run,path,result,'best_overall.json')
        if not (run/'best_sac.json').exists():
            raise RuntimeError('No complete post-SAC validation; refusing final-policy selection')
        initial=Path(json.loads((run/'initial_checkpoint.json').read_text())['checkpoint'])/'model.zip'
        trained=Path(json.loads((run/'best_sac.json').read_text())['checkpoint'])/'model.zip'
        policies={'procedural':'procedural','random':'random','v1_300k':manifest['v1_pinned_model'],'initial_v2':str(initial),'trained_v2':str(trained)}
        selection={'phase':'final_evaluation','frozen_at':datetime.now().astimezone().isoformat(),'policies':policies,
                   'model_sha256':{name:hashlib.sha256(Path(value).read_bytes()).hexdigest() for name,value in policies.items() if value not in ('procedural','random')},
                   'selection':'validation pickup count only; earliest tie; initial and post-SAC tracked separately',
                   'seed_start':manifest['final_seed_start'],'episodes_per_policy':manifest['final_episodes'],
                   'final_seeds':[manifest['final_seed_start'],manifest['final_seed_start']+manifest['final_episodes']-1]}
        atomic_json(run/'training_finished.json',{'timesteps':model.num_timesteps,'updates':model._n_updates,'elapsed_seconds':time.time()-manifest['started_timestamp'],
                                                'actor_changed':digest(model.actor.parameters())!=before,'latest_checkpoint':str(path)})
        atomic_json(run/'final_selection.json',selection)
        atomic_json(run/'status.json',{'state':'final_evaluation','pid':os.getpid(),'updated_timestamp':time.time()})
        result=final_comparison(run,manifest)
        atomic_json(run/'status.json',{'state':'complete' if result['complete'] else 'evaluation_incomplete','updated_timestamp':time.time()})
        env.close()


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--run',default='runs/v2-bounded')
    parser.add_argument('--actor-source',default='runs/reward-v2-smoke-02/checkpoints/initialized-v2-000000000-1796585463489107600')
    parser.add_argument('--end-time')
    parser.add_argument('--hours',type=float,default=8)
    parser.add_argument('--eval-reserve',type=float,default=1500)
    parser.add_argument('--final-start',type=int,default=20000)
    parser.add_argument('--final-episodes',type=int,default=100)
    parser.add_argument('--resume',action='store_true')
    args=parser.parse_args()
    try:
        train(args)
    except Exception:
        run=Path(args.run)
        run.mkdir(parents=True,exist_ok=True)
        (run/f'failure-{os.getpid()}.txt').write_text(traceback.format_exc())
        raise


if __name__=='__main__':
    main()
