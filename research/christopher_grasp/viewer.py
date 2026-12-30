import argparse,time
import mujoco.viewer
from so101_rl.env import PickupEnv
from so101_rl.procedural import action

parser=argparse.ArgumentParser()
parser.add_argument('--seconds',type=float,default=10)
args=parser.parse_args()
env=PickupEnv()
with mujoco.viewer.launch_passive(env.model,env.data) as viewer:
    viewer.cam.lookat[:]=[.18,0,.12]
    viewer.cam.distance=.65
    viewer.cam.azimuth=135
    viewer.cam.elevation=-25
    start=time.monotonic()
    frames=0
    while viewer.is_running() and time.monotonic()-start<args.seconds:
        _,_,term,trunc,_=env.step(action(env))
        viewer.sync()
        frames+=1
        if term or trunc:
            env.reset()
        time.sleep(.02)
    print('VIEWER_SYNCED_FRAMES',frames,flush=True)
env.close()
