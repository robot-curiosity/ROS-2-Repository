"""Versioned plant uncertainty, never a hardware interface or privileged actor input.

Delay is low-level position-setpoint transport delay. Host target/last sent
setpoints remain current; measured encoders reveal the lag. Queue initializes
to reset hold commands. Sensor latency is NOT simulated by this adapter.
"""
from collections import deque
import numpy as np
import mujoco
import gymnasium as gym
from gymnasium import spaces
from so101_rl_v31.env import ControllerEnv
from so101_rl_v2.objective import run_physics,transition_reward
from .controller import FixedPlacement,FixedController,BoundedResidual
from .simulation import ResidualEnv,FKBridge,CALIBRATION_ID

UNCERTAINTY_ID='so101-feedback-plant-uncertainty-v1.0'


class UncertainEnv(ControllerEnv):
    def __init__(self,condition):
        self.condition=dict(condition); self.original=None
        super().__init__()

    def reset(self,seed=None,options=None):
        m=self.model; c=self.condition
        if self.original is None:
            self.original={n:getattr(m,n).copy() for n in
                           ('actuator_gainprm','actuator_biasprm','body_mass','body_inertia','geom_friction')}
        for n,v in self.original.items():getattr(m,n)[:]=v
        for sl,key in ((slice(0,5),'arm_gain'),(slice(5,6),'gripper_gain')):
            gain=c.get(key,1.)
            m.actuator_gainprm[sl,0]*=gain
            m.actuator_biasprm[sl,1]*=gain
            m.actuator_biasprm[sl,2]*=np.sqrt(gain)
        if 'tracking_bias_rad' in c:
            joint=c['tracking_joint']
            m.actuator_biasprm[joint,0]+=self.original['actuator_gainprm'][joint,0]*c['tracking_bias_rad']
        mass=c.get('mass_scale',1.)
        body=m.body('object').id
        m.body_mass[body]*=mass; m.body_inertia[body]*=mass
        if 'friction' in c:
            # Set BOTH sides: changing only object friction can be masked by
            # MuJoCo's default maximum contact-friction combination rule.
            for name in ('object_geom','fixed_pad','moving_pad'):
                m.geom_friction[m.geom(name).id,0]=c['friction']
        mujoco.mj_setConst(m,mujoco.MjData(m))
        obs,info=super().reset(seed=seed,options=options)
        self.command_queue=deque([self.data.ctrl.copy() for _ in range(c.get('delay_ticks',0))])
        self.last_applied_ctrl=self.data.ctrl.copy()
        return obs,info


    def step(self,action):
        before=self.data.qpos[:6].copy()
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
        desired=self.data.ctrl.copy()
        self.command_queue.append(desired.copy())
        self.last_applied_ctrl=self.command_queue.popleft()
        self.data.ctrl[:]=self.last_applied_ctrl
        def advance():
            mujoco.mj_step(self.model,self.data)
            mujoco.mj_forward(self.model,self.data)
        def sample():
            supported,grasp,_=self.contacts()
            return float(self.obj[2]),self.initial_height,supported,grasp
        success,samples=run_physics(advance,sample,self.tracker,self.cfg.frame_skip,self.cfg.timestep)
        self.data.ctrl[:]=desired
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
        self._estimated_velocity=(self.data.qpos[:6]-before)/dt
        self._previous_action=action.copy()
        info['actor_contract_id']=self.contract_id
        return self._obs(),float(reward),terminal,False,info


class UncertainResidualEnv(ResidualEnv):
    def __init__(self,condition):
        gym.Wrapper.__init__(self,UncertainEnv(condition))
        self.placement=FixedPlacement(); self.bridge=FKBridge(self.env.model)
        self.baseline=FixedController(self.placement,calibration_id=CALIBRATION_ID)
        self.residual=BoundedResidual(self.baseline)
        self.action_space=spaces.Box(-1,1,(3,),dtype=np.float32)
        self.observation_space=spaces.Box(-np.inf,np.inf,(35,),dtype=np.float32)
