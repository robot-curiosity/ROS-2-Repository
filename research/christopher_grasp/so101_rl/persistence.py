import json,os,pickle,random,time
from datetime import datetime
from pathlib import Path
import numpy as np
import psutil
import torch
import mujoco
from contextlib import contextmanager


@contextmanager
def isolated_rng():
    state=(random.getstate(),np.random.get_state(),torch.get_rng_state(),torch.cuda.get_rng_state_all() if torch.cuda.is_available() else [])
    try:
        yield
    finally:
        random.setstate(state[0])
        np.random.set_state(state[1])
        torch.set_rng_state(state[2])
        if state[3]:
            torch.cuda.set_rng_state_all(state[3])


def atomic_json(path,value):
    path=Path(path)
    temporary=path.with_suffix(path.suffix+'.tmp')
    temporary.write_text(json.dumps(value,indent=2))
    os.replace(temporary,path)


def deadline_timestamp(start,hours,end_time):
    end=datetime.fromisoformat(end_time)
    if end.tzinfo is None:
        raise ValueError('end time must include UTC offset')
    if hours<=0:
        raise ValueError('hours must be positive')
    return min(start+hours*3600,end.timestamp())


class RunLock:
    def __init__(self,directory,name='run.lock'):
        self.path=Path(directory)/name
        self.owner={'pid':os.getpid(),'created':psutil.Process().create_time()}

    def __enter__(self):
        self.path.parent.mkdir(parents=True,exist_ok=True)
        if self.path.exists():
            owner=json.loads(self.path.read_text())
            try:
                live=psutil.Process(owner['pid']).create_time()==owner['created']
            except psutil.NoSuchProcess:
                live=False
            if live:
                raise RuntimeError(f"Already running: {owner}")
            self.path.unlink()
        try:
            fd=os.open(self.path,os.O_CREAT|os.O_EXCL|os.O_WRONLY)
        except FileExistsError as exc:
            raise RuntimeError('Already running (concurrent startup)') from exc
        with os.fdopen(fd,'w') as stream:
            json.dump(self.owner,stream)
        return self

    def __exit__(self,*args):
        if self.path.exists() and json.loads(self.path.read_text())==self.owner:
            self.path.unlink()


def save_checkpoint(model,env,run,tag,extra_json=None):
    run=Path(run)
    root=run/'checkpoints'
    root.mkdir(exist_ok=True)
    name=f'{tag}-{model.num_timesteps:09d}-{time.time_ns()}'
    temporary=root/(name+'.partial')
    temporary.mkdir()
    model.save(temporary/'model')
    model.save_replay_buffer(temporary/'replay.pkl')
    spec=mujoco.mjtState.mjSTATE_INTEGRATION
    state=np.empty(mujoco.mj_stateSize(env.model,spec))
    mujoco.mj_getState(env.model,env.data,state,spec)
    rng={'python':random.getstate(),'numpy':np.random.get_state(),'torch':torch.get_rng_state(),
         'cuda':torch.cuda.get_rng_state_all() if torch.cuda.is_available() else [],
         'env_rng':env.np_random.bit_generator.state,'physics':state,
         'action_rng':env.action_space.np_random.bit_generator.state,
         'task':{k:getattr(env,k) for k in ('steps','initial_height','target','last_distance')},
         'held_seconds':env.tracker.held_seconds,
         'monitor':{k:getattr(model.get_env().envs[0],k) for k in ('rewards','needs_reset','total_steps','episode_returns','episode_lengths','episode_times','current_reset_info')},
         'episode_starts':model._last_episode_starts}
    with (temporary/'state.pkl').open('wb') as stream:
        pickle.dump(rng,stream)
    atomic_json(temporary/'metadata.json',{'timesteps':model.num_timesteps,'updates':model._n_updates,'created_at':datetime.now().astimezone().isoformat(),'task':env.cfg.dict(),'normalization':{'type':'identity','observation_dim':29}})
    for extra_name,value in (extra_json or {}).items():
        if Path(extra_name).name!=extra_name or extra_name in ('metadata.json','model.zip','replay.pkl','state.pkl'):
            raise ValueError('Extra checkpoint metadata must use a distinct filename')
        atomic_json(temporary/extra_name,value)
    final=root/name
    temporary.rename(final)
    atomic_json(run/'latest.json',{'checkpoint':str(final.resolve())})
    return final


def restore_checkpoint(path,env,device):
    from .learner import DemonstrationSAC
    path=Path(path)
    model=DemonstrationSAC.load(path/'model.zip',env=env,device=device)
    model.load_replay_buffer(path/'replay.pkl')
    with (path/'state.pkl').open('rb') as stream:
        rng=pickle.load(stream)  # only local trusted checkpoints
    random.setstate(rng['python'])
    np.random.set_state(rng['numpy'])
    torch.set_rng_state(rng['torch'])
    if rng['cuda'] and torch.cuda.is_available():
        torch.cuda.set_rng_state_all(rng['cuda'])
    env.np_random.bit_generator.state=rng['env_rng']
    env.action_space.np_random.bit_generator.state=rng['action_rng']
    mujoco.mj_setState(env.model,env.data,rng['physics'],mujoco.mjtState.mjSTATE_INTEGRATION)
    mujoco.mj_forward(env.model,env.data)
    for key,value in rng['task'].items():
        setattr(env,key,value)
    env.tracker.held_seconds=rng['held_seconds']
    model._last_obs=env._obs()[None]
    model._last_episode_starts=rng['episode_starts']
    for key,value in rng['monitor'].items():
        setattr(model.get_env().envs[0],key,value)
    return model
