"""Simulation adapter: encoders+FK only for control, privileged state only for scoring."""
import numpy as np
import mujoco
import gymnasium as gym
from gymnasium import spaces
from so101_rl_v31.env import ControllerEnv
from .controller import Packet,FixedPlacement,FixedController,BoundedResidual,BASELINE_ID,RESIDUAL_ID

CALIBRATION_ID='simulation-pinned-model-141aea7'


class FKBridge:
    def __init__(self,model):
        self.model=model;self.scratch=mujoco.MjData(model);self.site=model.site('pinch').id

    def forward(self,measured_joint_rad):
        self.scratch.qpos[:6]=np.asarray(measured_joint_rad,float)
        mujoco.mj_kinematics(self.model,self.scratch)
        return self.scratch.site_xpos[self.site].copy()

    def read(self,env):
        # No object pose, initial object height, contacts, hold tracker or rewards.
        q=env.data.qpos[:6].copy()
        command=np.clip(env.data.ctrl[:6],self.model.actuator_ctrlrange[:6,0],self.model.actuator_ctrlrange[:6,1])
        return Packet(float(env.data.time),q,command,env.target.copy(),self.forward(q),CALIBRATION_ID)


class ResidualEnv(gym.Wrapper):
    """Prepared35-input/3-action residual contract; no learner is launched here."""
    contract_id=RESIDUAL_ID

    def __init__(self,placement=None):
        super().__init__(ControllerEnv())
        self.placement=placement or FixedPlacement();self.bridge=FKBridge(self.env.model)
        self.baseline=FixedController(self.placement,calibration_id=CALIBRATION_ID)
        self.residual=BoundedResidual(self.baseline)
        self.action_space=spaces.Box(-1,1,(3,),dtype=np.float32)
        self.observation_space=spaces.Box(-np.inf,np.inf,(35,),dtype=np.float32)

    def _obs(self,base):
        elapsed=float(self.env.data.time-self.baseline.start)
        goal,_,_=self.placement.reference(elapsed)
        base=base.copy()
        # New residual contract uses effective post-bound setpoints. Some legacy
        # perturbation resets leave raw ctrl just beyond its actuator limit.
        base[20:26]=self.bridge.read(self.env).commanded_joint_rad
        return np.r_[base,(goal-[.25,0,.06])/.1,self.residual.offset/.0005].astype(np.float32)

    def reset(self,seed=None,options=None):
        obs,info=self.env.reset(seed=seed,options=options)
        self.baseline.reset(self.bridge.read(self.env),now=self.env.data.time);self.residual.reset()
        return self._obs(obs),dict(info,actor_contract_id=RESIDUAL_ID,baseline_id=BASELINE_ID)

    def step(self,action):
        executed,meta=self.residual.action(self.bridge.read(self.env),now=self.env.data.time,residual=action)
        obs,reward,done,trunc,info=self.env.step(executed)
        return self._obs(obs),reward,done,trunc,dict(info,controller=meta,executed_action=executed.tolist(),actor_contract_id=RESIDUAL_ID)
