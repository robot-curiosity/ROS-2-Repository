"""Proprioceptive actor, V2 physical reward/evaluation, fixed initial object location."""
import numpy as np
import mujoco
from gymnasium import spaces
from so101_rl.config import TaskConfig
from so101_rl_v2.env import PickupEnvV2
from .contract import encode,CONTRACT_ID


class PickupEnvV3(PickupEnvV2):
    contract_id=CONTRACT_ID

    def __init__(self):
        self._estimated_velocity=np.zeros(6)
        self._previous_action=np.zeros(4)
        super().__init__(TaskConfig(position_jitter=0))
        self.observation_space=spaces.Box(-np.inf,np.inf,(17,),dtype=np.float32)

    def _obs(self):
        # Deliberately no object state, contact, support, hold, FK or reward access.
        return encode(self.data.qpos[:6],self._estimated_velocity,
                      self._previous_action,self.steps/self.cfg.horizon)

    def reset(self,seed=None,options=None):
        self._previous_action=np.zeros(4)
        self._estimated_velocity=np.zeros(6)
        _,info=super().reset(seed=seed,options=options)
        # Two post-settle encoder samples 20ms apart, matching hardware history.
        before=self.data.qpos[:6].copy()
        for _ in range(self.cfg.frame_skip):
            mujoco.mj_step(self.model,self.data)
        mujoco.mj_forward(self.model,self.data)
        self._estimated_velocity=(self.data.qpos[:6]-before)/(self.cfg.timestep*self.cfg.frame_skip)
        self.initial_height=float(self.obj[2])
        self.target=self.ee.copy()
        self._potential=self._state_potential()
        self.episode_start_time=float(self.data.time)
        return self._obs(),dict(info,actor_contract_id=self.contract_id)

    def step(self,action):
        before=self.data.qpos[:6].copy()
        _,reward,done,trunc,info=super().step(action)
        self._estimated_velocity=(self.data.qpos[:6]-before)/info['physics_dt_s']
        self._previous_action=np.clip(np.asarray(action,dtype=float),-1,1).copy()
        return self._obs(),reward,done,trunc,dict(info,actor_contract_id=self.contract_id)
