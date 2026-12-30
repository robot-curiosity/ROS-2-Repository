import numpy as np
import mujoco
from so101_rl.env import PickupEnv
from .objective import Objective,potential,transition_reward,run_physics
from . import OBJECTIVE_ID


class PickupEnvV2(PickupEnv):
    objective_id=OBJECTIVE_ID

    def __init__(self,config=None,render_mode=None,objective=None):
        self.objective=objective or Objective()
        super().__init__(config,render_mode)

    def _state_potential(self):
        supported,grasp,_=self.contacts()
        return potential(float(np.linalg.norm(self.obj-self.ee)),
                         float(self.obj[2]-self.initial_height),grasp,supported,self.tracker.held_seconds)

    def reset(self,seed=None,options=None):
        obs,info=super().reset(seed=seed,options=options)
        self._done=False
        self._potential=self._state_potential()
        self.episode_start_time=float(self.data.time)
        return obs,dict(info,objective_id=self.objective_id)

    def step(self,action):
        if self._done:
            raise RuntimeError('Episode ended; reset before stepping again')
        action=np.asarray(action,dtype=float)
        if action.shape!=(4,) or not np.isfinite(action).all():
            raise ValueError('Action must have four finite entries')
        action=np.clip(action,-1,1)
        self.target=np.clip(self.target+action[:3]*self.cfg.cartesian_step,[.13,-.10,.01],[.34,.10,.23])
        q,self.ik_error=self.ik.solve(self.target,self.data.qpos[:5])
        self.data.ctrl[:5]=np.clip(q,self.data.ctrl[:5]-.05,self.data.ctrl[:5]+.05)
        self.data.ctrl[5]=-.15+(action[3]+1)*.525
        def advance():
            mujoco.mj_step(self.model,self.data)
            mujoco.mj_forward(self.model,self.data)
        def sample():
            supported,grasp,_=self.contacts()
            return float(self.obj[2]),self.initial_height,supported,grasp
        success,samples=run_physics(advance,sample,self.tracker,self.cfg.frame_skip,self.cfg.timestep)
        self.steps+=1
        dt=samples*self.cfg.timestep
        elapsed=float(self.data.time-self.episode_start_time)
        supported,grasp,fingers=self.contacts()
        dropped=bool(self.obj[2]<self.cfg.table_z-.03 or np.linalg.norm(self.obj[:2])>.65)
        timeout=self.steps>=self.cfg.horizon
        terminal=bool(success or dropped or timeout)
        phi_next=self._state_potential()
        reward,terms=transition_reward(self._potential,phi_next,success,terminal,dt,self.objective,
                                      max(0,self.cfg.horizon*self.cfg.frame_skip*self.cfg.timestep-elapsed))
        self._potential=terms['potential_next']
        self._done=terminal
        info={'is_success':bool(success),'table_support':supported,'grasp_contact':grasp,
              'lift_m':max(0,float(self.obj[2]-self.initial_height)),'held_seconds':self.tracker.held_seconds,
              'ik_error':self.ik_error,'finger_contacts':len(fingers),'physics_dt_s':dt,
              'episode_time_s':elapsed,'objective_id':self.objective_id,'reward_components':terms,
              'termination_reason':'success' if success else ('dropped' if dropped else ('timeout' if timeout else 'continuing')),
              'failure':'dropped' if dropped else ('timeout' if timeout and not success else '')}
        # The 6 s finite-horizon objective is an absorbing terminal state, not a
        # continuing-MDP time-limit bootstrap. Terminal potential is always zero.
        return self._obs(),float(reward),terminal,False,info
