import copy
import numpy as np
import mujoco
from gymnasium import spaces
from so101_rl_v3.env import PickupEnvV3
from .contract import encode,CONTRACT_ID


class ControllerEnv(PickupEnvV3):
    contract_id=CONTRACT_ID

    def __init__(self):
        super().__init__()
        self.observation_space=spaces.Box(-np.inf,np.inf,(29,),dtype=np.float32)

    def _obs(self):
        return encode(self.data.qpos[:6],self._estimated_velocity,self._previous_action,
                      self.steps/self.cfg.horizon,self.target,self.data.ctrl[:6],self.ee)

    def reset(self,seed=None,options=None):
        obs,info=super().reset(seed=seed,options=options)
        if options and 'joint_offset_rad' in options:
            delta=np.asarray(options['joint_offset_rad'],dtype=float)
            if delta.shape!=(6,) or not np.isfinite(delta).all() or np.max(abs(delta))>.03:
                raise ValueError('Diagnostic joint offsets must be six finite values <=0.03rad')
            self.data.qpos[:6]+=delta
            self.data.ctrl[:6]=self.data.qpos[:6]
            before=self.data.qpos[:6].copy()
            for _ in range(self.cfg.frame_skip):mujoco.mj_step(self.model,self.data)
            mujoco.mj_forward(self.model,self.data)
            self._estimated_velocity=(self.data.qpos[:6]-before)/.02
            self.target=self.ee.copy()
            self.initial_height=float(self.obj[2])
            self._potential=self._state_potential()
            self.episode_start_time=float(self.data.time)
            obs=self._obs()
        return obs,info


def snapshot(env):
    spec=mujoco.mjtState.mjSTATE_INTEGRATION
    state=np.empty(mujoco.mj_stateSize(env.model,spec))
    mujoco.mj_getState(env.model,env.data,state,spec)
    names=('steps','initial_height','target','last_distance','_potential','_done',
           'episode_start_time','_estimated_velocity','_previous_action')
    return {'physics':state,'task':{n:copy.deepcopy(getattr(env,n)) for n in names},
            'held_seconds':env.tracker.held_seconds,'rng':copy.deepcopy(env.np_random.bit_generator.state)}


def restore(env,state):
    mujoco.mj_setState(env.model,env.data,state['physics'],mujoco.mjtState.mjSTATE_INTEGRATION)
    mujoco.mj_forward(env.model,env.data)
    for name,value in state['task'].items():setattr(env,name,copy.deepcopy(value))
    env.tracker.held_seconds=state['held_seconds']
    env.np_random.bit_generator.state=copy.deepcopy(state['rng'])
    return env._obs()
