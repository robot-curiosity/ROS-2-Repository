import argparse,json,os,subprocess,time,traceback,hashlib
from datetime import datetime
from importlib.metadata import distributions
from pathlib import Path
import numpy as np
import torch
from stable_baselines3.common.callbacks import BaseCallback
from .config import TaskConfig,MODEL_REVISION,ROOT
from .env import PickupEnv
from .scene import scene_xml
from .learner import make_model,demonstrations,behavior_clone
from .evaluate import evaluate,comparison
from .persistence import atomic_json,deadline_timestamp,RunLock,save_checkpoint,restore_checkpoint,isolated_rng


def validation_score(result):
    if result['episodes']!=10 or result.get('deadline_interrupted',False):
        return None
    return result['successes'],result['mean_return']


class Progress(BaseCallback):
    def __init__(self,env,run,manifest):
        super().__init__()
        self.physical_env=env
        self.run=run
        self.manifest=manifest
        self.last_save=0
        self.last_eval=0
        self.last_log=0
        self.best=(-1,-1e30)
        if (run/'best.json').exists():
            self.best=tuple(json.loads((run/'best.json').read_text())['score'])

    def _on_step(self):
        n=self.num_timesteps
        now=time.time()
        if n-self.last_log>=1000:
            status={'state':'training','pid':os.getpid(),'timesteps':n,'updates':self.model._n_updates,
                    'elapsed_seconds':now-self.manifest['started_timestamp'],
                    'deadline':self.manifest['deadline'],'updated_timestamp':now}
            atomic_json(self.run/'status.json',status)
            print(json.dumps(status),flush=True)
            self.last_log=n
        return True

    def checkpoint_and_validate(self):
        n=self.model.num_timesteps
        if n-self.last_eval>=25000 and time.time()<self.manifest['deadline']-self.manifest['final_eval_reserve_seconds']:
            checkpoint=save_checkpoint(self.model,self.physical_env,self.run,'periodic')
            # Load the saved policy for evaluation, rather than the live network.
            from stable_baselines3 import SAC
            with isolated_rng():
                policy=SAC.load(checkpoint/'model.zip',device=self.model.device)
                result=evaluate(policy,range(10000,10010),config=self.physical_env.cfg,deadline=self.manifest['deadline']-self.manifest['final_eval_reserve_seconds'])
            summary={k:v for k,v in result.items() if k!='rows'}
            with (self.run/'validation.jsonl').open('a') as stream:
                stream.write(json.dumps({'timesteps':n,'checkpoint':str(checkpoint),'summary':summary})+'\n')
            score=validation_score(result)
            if score is not None and score>self.best:
                self.best=score
                atomic_json(self.run/'best.json',{'checkpoint':str(checkpoint.resolve()),'score':score})
            self.last_save=n
            self.last_eval=n
            print('VALIDATION',json.dumps(summary),flush=True)


def train(args):
    torch.set_num_threads(1)
    run=Path(args.run).resolve()
    run.mkdir(parents=True,exist_ok=True)
    gate=json.loads((ROOT/'runs/baseline_validation.json').read_text())
    if len(gate['episodes'])<10 or gate['successes']<len(gate['episodes']) or gate.get('scene_sha256')!=hashlib.sha256(scene_xml(TaskConfig()).encode()).hexdigest():
        raise RuntimeError('Procedural baseline gate failed; do not train broken physics')
    with RunLock(run):
        if args.resume:
            manifest=json.loads((run/'manifest.json').read_text())
            env=PickupEnv(TaskConfig(**manifest['task']))
            checkpoint=Path(json.loads((run/'latest.json').read_text())['checkpoint'])
            model=restore_checkpoint(checkpoint,env,manifest['device'])
        else:
            if (run/'manifest.json').exists():
                raise RuntimeError('Run already exists. Use --resume; never overwrite a run.')
            now=time.time()
            deadline=deadline_timestamp(now,args.hours,args.end_time)
            if deadline<=now+30:
                raise RuntimeError('Configured deadline already passed or too close')
            device=args.device
            if device=='auto':
                benchmark=json.loads((ROOT/'runs/benchmark.json').read_text())
                device=max(benchmark,key=lambda x:x['steps_per_second'])['device']
            env=PickupEnv()
            sha=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip()
            dirty=subprocess.check_output(['git','status','--porcelain'],cwd=ROOT,text=True).strip()
            manifest={'started_timestamp':now,'started_at':datetime.fromtimestamp(now).astimezone().isoformat(),
                      'deadline':deadline,'end_time':args.end_time,'budget_hours':args.hours,
                      'final_eval_reserve_seconds':min(900,max(10,args.hours*3600*.1)),
                      'device':device,'source_sha':sha,'dirty_status':dirty,'model_revision':MODEL_REVISION,
                      'task':env.cfg.dict(),'demo_episodes':args.demo_episodes,'bc_updates':args.bc_updates,
                      'algorithm':'SB3 SAC + actor demonstration MSE penalty','imitation_weight':3.0,
                      'seed':42,'validation_seeds':[10000,10009],'final_seeds':[20000,20099],
                      'normalization':{'type':'identity','observation_dim':29},
                      'versions':sorted({d.metadata['Name']:d.version for d in distributions()}.items())}
            atomic_json(run/'manifest.json',manifest)
            (run/'scene.xml').write_text(scene_xml(env.cfg))
            model=make_model(env,device)
            if args.demo_episodes:
                obs,acts=demonstrations(model,env,args.demo_episodes,deadline=deadline-10)
                if len(obs)==0:
                    raise RuntimeError('Deadline expired before demonstrations')
                loss=behavior_clone(model,obs,acts,args.bc_updates,deadline=deadline-10)
                atomic_json(run/'demonstrations.json',{'transitions':len(obs),'bc_mse':loss})
                print('DEMONSTRATIONS',len(obs),'BC_MSE',loss,flush=True)
            model._last_obs=model.get_env().reset()
            model._last_episode_starts=np.ones((1,),dtype=bool)
            checkpoint=save_checkpoint(model,env,run,'initialized')
            from stable_baselines3 import SAC
            with isolated_rng():
                initialized=SAC.load(checkpoint/'model.zip',device=device)
                initial_validation=evaluate(initialized,range(10000,10010),deadline=deadline-10)
            atomic_json(run/'initial_validation.json',initial_validation)
            # Initialization is reported separately and cannot win the SAC score.
            atomic_json(run/'initializer.json',{'checkpoint':str(checkpoint.resolve())})
            print('INITIAL_VALIDATION',{k:v for k,v in initial_validation.items() if k!='rows'},flush=True)
        before=[p.detach().cpu().clone() for p in model.actor.parameters()]
        progress=Progress(env,run,manifest)
        while time.time()<manifest['deadline']-manifest['final_eval_reserve_seconds'] and not (run/'STOP').exists():
            # Checkpoint only after learn returns: transition and gradient update
            # are both committed. Each chunk limits stop latency to ~10 seconds.
            model.learn(total_timesteps=1000,callback=progress,reset_num_timesteps=False)
            progress.checkpoint_and_validate()
        final=save_checkpoint(model,env,run,'final')
        changed=any(not torch.equal(a,b.detach().cpu()) for a,b in zip(before,model.actor.parameters()))
        atomic_json(run/'training_finished.json',{'timesteps':model.num_timesteps,'updates':model._n_updates,'actor_changed_during_sac':changed,'finished_at':datetime.now().astimezone().isoformat(),'wall_seconds':time.time()-manifest['started_timestamp'],'checkpoint':str(final)})
        # Evaluate final and validation-selected best using separate output folders.
        # Best is fixed from validation BEFORE any final test result is observed.
        with isolated_rng():
            final_validation=evaluate(model,range(10000,10010),deadline=manifest['deadline'])
        atomic_json(run/'final_validation.json',final_validation)
        final_score=validation_score(final_validation)
        if not (run/'best.json').exists():
            atomic_json(run/'best.json',{'checkpoint':str(final.resolve()),'score':final_score or (-1,0),'validation_complete':final_score is not None})
        elif final_score is not None and final_score>tuple(json.loads((run/'best.json').read_text())['score']):
            atomic_json(run/'best.json',{'checkpoint':str(final.resolve()),'score':final_score,'validation_complete':True})
        selected=Path(json.loads((run/'best.json').read_text())['checkpoint'])
        atomic_json(run/'status.json',{'state':'evaluating','pid':os.getpid(),'timesteps':model.num_timesteps,'selected_checkpoint':str(selected),'updated_timestamp':time.time()})
        comparison(selected/'model.zip',run/'final_evaluation',100,20000,env.cfg,deadline=manifest['deadline'])
        atomic_json(run/'status.json',{'state':'complete','pid':os.getpid(),'timesteps':model.num_timesteps,'selected_checkpoint':str(selected),'updated_timestamp':time.time()})
        env.close()


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--run',required=True)
    p.add_argument('--hours',type=float,default=8)
    p.add_argument('--end-time',default='2026-12-06T22:00:00-08:00')
    p.add_argument('--device',choices=['cpu','cuda','auto'],default='auto')
    p.add_argument('--demo-episodes',type=int,default=20)
    p.add_argument('--bc-updates',type=int,default=5000)
    p.add_argument('--resume',action='store_true')
    args=p.parse_args()
    try:
        train(args)
    except Exception:
        run=Path(args.run)
        run.mkdir(parents=True,exist_ok=True)
        (run/f'failure-{os.getpid()}.txt').write_text(traceback.format_exc())
        raise


if __name__=='__main__':
    main()
