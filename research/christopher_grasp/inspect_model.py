"""Temporary diagnostic: read-only kinematics and render of official model."""
import mujoco
import numpy as np
from pathlib import Path

path = Path('vendor/SO-ARM100/Simulation/SO101/so101_new_calib.xml')
m = mujoco.MjModel.from_xml_path(str(path))
d = mujoco.MjData(m)
for q in ([0]*6, [0,-0.7,0.7,0.8,0,0], [0,0,0,0,0,1]):
    d.qpos[:] = q
    mujoco.mj_forward(m,d)
    print('q',q,'site',d.site('gripperframe').xpos,'rotation',d.site('gripperframe').xmat.reshape(3,3),flush=True)
    for name in ('gripper','moving_jaw_so101_v1'):
        print(name,d.body(name).xpos,d.body(name).xmat.reshape(3,3),flush=True)
r=mujoco.Renderer(m,480,640)
r.update_scene(d,camera=mujoco.MjvCamera())
import imageio.v3 as iio
iio.imwrite('model.png',r.render())
r.close()
