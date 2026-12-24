import json
import imageio.v3 as iio
from so101_rl.env import PickupEnv
from so101_rl.procedural import action

env=PickupEnv()
obs,_=env.reset(seed=1)
iio.imwrite('scene.png',env.render())
print('RESET',env.ee,env.obj,env.data.qpos[:6],flush=True)
for i in range(300):
    obs,r,term,trunc,info=env.step(action(env))
    if i%20==0 or term:
        print(i,'ee',env.ee.round(4),'obj',env.obj.round(4),'jaw',round(env.data.qpos[5],3),info,flush=True)
        iio.imwrite(f'diagnostic-{i:03}.png',env.render())
        if i==120:
            for c in env.data.contact:
                print('CONTACT',env.model.geom(c.geom1).name,env.model.body(env.model.geom_bodyid[c.geom1]).name,env.model.geom(c.geom2).name,env.model.body(env.model.geom_bodyid[c.geom2]).name,'dist',c.dist,'pos',c.pos,flush=True)
            for name in ['fixed_pad','moving_pad','object_geom']:
                print('GEOM',name,env.data.geom(name).xpos,'R',env.data.geom(name).xmat,flush=True)
            print('command',env.data.ctrl,'target',env.target,'qpos',env.data.qpos[:6],flush=True)
    if term or trunc:
        break
env.close()
