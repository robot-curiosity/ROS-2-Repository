import numpy as np


def action(env):
    """Approach, descend, close and lift. Commands actuators only."""
    t=env.steps*env.cfg.frame_skip*env.cfg.timestep
    obj=env.obj
    if t<.5:
        target=np.r_[obj[:2],env.initial_height+.07]
        grip=1.
    elif t<1.8:
        target=np.r_[obj[:2],env.initial_height+.010]
        grip=1.
    elif t<3.8:
        target=np.r_[obj[:2],env.initial_height+.010]
        grip=-1.
    else:
        target=np.r_[env.cfg.object_x,env.cfg.object_y,env.initial_height+.09]
        grip=-1.
    return np.r_[np.clip((target-env.target)/env.cfg.cartesian_step,-1,1),grip].astype(np.float32)
