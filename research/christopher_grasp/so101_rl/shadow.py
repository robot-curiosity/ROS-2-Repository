"""Offline JSONL shadow interface. Intentionally has no robot transport."""
import argparse,json,time
from pathlib import Path
import numpy as np
from .config import JOINTS
from .env import PickupEnv

FIELDS=('joint_positions_rad','joint_velocities_rad_s','object_position_base_m',
        'pinch_position_base_m','target_position_base_m','initial_object_z_m',
        'held_seconds','supported','bilateral_contact','episode_fraction',
        'object_velocity_base_m_s')


def shadow_observation(packet,now=None,max_age=.1):
    missing=[key for key in (*FIELDS,'timestamp_unix_s') if key not in packet]
    if missing or not packet.get('calibration_verified',False):
        return None,{'state':'insufficient_observation','missing':missing,
                     'calibration_verified':packet.get('calibration_verified',False)}
    now=time.time() if now is None else now
    timestamp=float(packet['timestamp_unix_s'])
    if not np.isfinite(timestamp):
        raise ValueError('Nonfinite observation timestamp')
    age=now-timestamp
    if age>max_age or age<-.02:
        return None,{'state':'stale_or_future_observation','age_seconds':age,'transmitted':False}
    q=np.asarray(packet['joint_positions_rad'],float)
    qv=np.asarray(packet['joint_velocities_rad_s'],float)
    obj=np.asarray(packet['object_position_base_m'],float)
    ee=np.asarray(packet['pinch_position_base_m'],float)
    target=np.asarray(packet['target_position_base_m'],float)
    velocity=np.asarray(packet['object_velocity_base_m_s'],float)
    if q.shape!=(6,) or qv.shape!=(6,) or any(v.shape!=(3,) for v in (obj,ee,target,velocity)):
        raise ValueError('Expected six joint entries and three Cartesian entries')
    obs=np.r_[q,qv,obj-ee,ee,obj[2]-packet['initial_object_z_m'],packet['held_seconds'],
              float(packet['supported']),float(packet['bilateral_contact']),
              packet['episode_fraction'],velocity,target-ee].astype(np.float32)
    if not np.isfinite(obs).all():
        raise ValueError('Observation contains nonfinite values')
    if packet['held_seconds']<0 or not 0<=packet['episode_fraction']<=1:
        raise ValueError('Invalid task timing state')
    return obs,{'state':'shadow_only','normalization':'identity','age_seconds':age,'transmitted':False}


def checked_action(value):
    value=np.asarray(value,dtype=float)
    if value.shape!=(4,) or not np.isfinite(value).all() or (np.abs(value)>1+1e-6).any():
        raise ValueError('Policy action must be four finite bounded values')
    return np.clip(value,-1,1)


def main():
    from stable_baselines3 import SAC
    p=argparse.ArgumentParser()
    p.add_argument('--checkpoint',required=True)
    p.add_argument('--input',required=True)
    p.add_argument('--output',required=True)
    args=p.parse_args()
    if Path(args.input).resolve()==Path(args.output).resolve():
        raise ValueError('Input and output must differ')
    model=SAC.load(args.checkpoint,device='cpu')
    env=PickupEnv()
    with Path(args.input).open() as source,Path(args.output).open('x') as output:
        for line in source:
            packet=json.loads(line)
            obs,result=shadow_observation(packet)
            if obs is not None:
                q=np.asarray(packet['joint_positions_rad'])
                if (q<env.model.jnt_range[:6,0]).any() or (q>env.model.jnt_range[:6,1]).any():
                    raise ValueError('Measured model joint angles are outside model limits')
                inference_start=time.perf_counter()
                action=checked_action(model.predict(obs,deterministic=True)[0])
                inference_ms=(time.perf_counter()-inference_start)*1000
                target=np.clip(np.asarray(packet['target_position_base_m'])+action[:3]*env.cfg.cartesian_step,[.13,-.10,.01],[.34,.10,.23])
                ik_start=time.perf_counter()
                joints,error=env.ik.solve(target,q)
                joints=np.clip(joints,q[:5]-.05,q[:5]+.05)
                if time.time()-packet['timestamp_unix_s']>.1:
                    result={'state':'stale_after_inference','transmitted':False}
                else:
                    result.update(action=action.tolist(),joint_names=JOINTS,model_joint_targets_rad=np.r_[joints,-.15+(action[3]+1)*.525].tolist(),ik_error_m=error,
                                  inference_ms=inference_ms,ik_ms=(time.perf_counter()-ik_start)*1000,
                                  limit_checks='model joint limits only; hardware mapping unverified',transmitted=False)
            output.write(json.dumps(result)+'\n')
    env.close()


if __name__=='__main__':
    main()
