import numpy as np
import gymnasium as gym
from gymnasium import spaces
import mujoco
from .config import TaskConfig, JOINTS
from .scene import scene_xml
from .control import CartesianIK
from .success import PickupTracker


class PickupEnv(gym.Env):
    metadata = {'render_modes':['rgb_array'], 'render_fps':50}

    def __init__(self, config=None, render_mode=None):
        self.cfg = config or TaskConfig()
        self.model = mujoco.MjModel.from_xml_string(scene_xml(self.cfg))
        self.data = mujoco.MjData(self.model)
        assert tuple(self.model.actuator(i).name for i in range(6)) == JOINTS
        self.ik = CartesianIK(self.model)
        self.action_space = spaces.Box(-1,1,(4,),dtype=np.float32)
        self.observation_space = spaces.Box(-np.inf,np.inf,(29,),dtype=np.float32)
        self.render_mode=render_mode
        self.renderer=None
        self.reset()

    @property
    def ee(self):
        return self.data.site('pinch').xpos.copy()

    @property
    def obj(self):
        return self.data.body('object').xpos.copy()

    def contacts(self):
        supported=False
        fingers=set()
        for index,c in enumerate(self.data.contact):
            a,b = c.geom1,c.geom2
            if self.model.geom('object_geom').id not in (a,b):
                continue
            other = b if a == self.model.geom('object_geom').id else a
            force=np.zeros(6)
            mujoco.mj_contactForce(self.model,self.data,index,force)
            if force[0] <= 1e-6:
                continue
            name=self.model.geom(other).name
            if name in ('fixed_pad','moving_pad'):
                fingers.add(name)
            else:
                supported=True
        return supported, len(fingers)==2, fingers

    def _obs(self):
        # All object, object velocity, exact contact and FK states are privileged.
        supported, grasp, _ = self.contacts()
        return np.r_[self.data.qpos[:6],self.data.qvel[:6],self.obj-self.ee,
                     self.ee,self.obj[2]-self.initial_height,self.tracker.held_seconds,
                     float(supported),float(grasp),self.steps/self.cfg.horizon,
                     self.data.qvel[6:9],self.target-self.ee].astype(np.float32)

    def reset(self,seed=None,options=None):
        super().reset(seed=seed)
        mujoco.mj_resetData(self.model,self.data)
        self.steps=0
        self.tracker=PickupTracker()
        self.initial_height=self.cfg.table_z+self.cfg.object_halfsize
        self.data.qpos[6:9]=[self.cfg.object_x,self.cfg.object_y,self.initial_height+.0002]
        self.data.qpos[6:8]+=self.np_random.uniform(-self.cfg.position_jitter,self.cfg.position_jitter,2)
        self.data.qpos[9]=1
        self.target=np.array([self.cfg.object_x,self.cfg.object_y,self.cfg.table_z+.10])
        q,error=self.ik.solve(self.target,[0,-.5,.8,1.2,0])
        self.data.qpos[:5]=q
        self.data.qpos[5]=.8
        self.data.ctrl[:]=self.data.qpos[:6]
        mujoco.mj_forward(self.model,self.data)
        for _ in range(100):
            mujoco.mj_step(self.model,self.data)
        self.initial_height=float(self.obj[2])
        self.target=self.ee.copy()
        self.last_distance=float(np.linalg.norm(self.obj-self.ee))
        return self._obs(),{}

    def step(self,action):
        action=np.asarray(action,dtype=float)
        if action.shape != (4,) or not np.isfinite(action).all():
            raise ValueError('Action must have four finite entries')
        action=np.clip(action,-1,1)
        self.target=np.clip(self.target+action[:3]*self.cfg.cartesian_step,[.13,-.10,.01],[.34,.10,.23])
        q,self.ik_error=self.ik.solve(self.target,self.data.qpos[:5])
        # Bound angular command increments even when IK branch changes.
        self.data.ctrl[:5]=np.clip(q,self.data.ctrl[:5]-.05,self.data.ctrl[:5]+.05)
        self.data.ctrl[5]=-.15+(action[3]+1)*.5*1.05
        success=False
        for _ in range(self.cfg.frame_skip):
            mujoco.mj_step(self.model,self.data)
            mujoco.mj_forward(self.model,self.data)
            supported,grasp,_=self.contacts()
            success=self.tracker.update(self.obj[2],self.initial_height,supported,grasp,self.cfg.timestep)
        self.steps+=1
        supported,grasp,fingers=self.contacts()
        distance=float(np.linalg.norm(self.obj-self.ee))
        lift=max(0,float(self.obj[2]-self.initial_height))
        reward=10*(self.last_distance-distance) + .02*np.exp(-30*distance)
        reward+= (.1*grasp+3*min(lift,.08)*grasp*(not supported))
        reward+=10*success-.001*float(np.square(action[:3]).sum())
        self.last_distance=distance
        dropped=bool(self.obj[2]<self.cfg.table_z-.03 or np.linalg.norm(self.obj[:2])>.65)
        info={'is_success':bool(success),'table_support':supported,'grasp_contact':grasp,
              'lift_m':lift,'held_seconds':self.tracker.held_seconds,'ik_error':self.ik_error,
              'failure':'dropped' if dropped else ('timeout' if self.steps>=self.cfg.horizon else ''),
              'finger_contacts':len(fingers)}
        return self._obs(),float(reward),bool(success or dropped),self.steps>=self.cfg.horizon,info

    def render(self):
        if self.renderer is None:
            self.renderer=mujoco.Renderer(self.model,480,640)
        self.renderer.update_scene(self.data,camera='overview')
        return self.renderer.render()

    def close(self):
        if self.renderer:
            self.renderer.close()
