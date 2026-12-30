import argparse
import json,time
from pathlib import Path
from collections import Counter
import numpy as np
import imageio.v2 as imageio
from .env import PickupEnv
from .procedural import action as procedural_action
from .config import ROOT


def ensure_seed_access(seeds,hold_path=None):
    hold=hold_path or ROOT/'runs/overnight/REWARD_AUDIT_HOLD'
    if hold.exists() and any(20000<=seed<=20099 for seed in seeds):
        raise RuntimeError('Reserved final seeds are on reward audit hold; no environment evaluation permitted')


def matched_results(raw):
    """Compare only seeds completed by every policy; retain raw data separately."""
    common=sorted(set.intersection(*(set(row['seed'] for row in value['rows']) for value in raw.values())))
    result={}
    for name,value in raw.items():
        rows=[row for row in value['rows'] if row['seed'] in common]
        result[name]={'successes':sum(row['success'] for row in rows),'episodes':len(rows),
                      'mean_return':float(np.mean([row['return'] for row in rows])) if rows else 0.,
                      'reached_episodes':sum(row['reached'] for row in rows),
                      'requested_episodes':value['requested_episodes'],
                      'deadline_interrupted':len(rows)<value['requested_episodes'],
                      'failure_types':dict(Counter(row['failure_type'] for row in rows)),'rows':rows}
    return result,common


def evaluate(policy, seeds, video_path=None,config=None,deadline=float('inf')):
    ensure_seed_access(seeds)
    env=PickupEnv(config)
    rows=[]
    writer=imageio.get_writer(str(video_path),fps=25,codec='libx264') if video_path else None
    try:
        for episode,seed in enumerate(seeds):
            if time.time()>=deadline:
                break
            obs,_=env.reset(seed=seed)
            env.action_space.seed(seed+900000)
            total=0.
            reached=False
            touched=False
            max_lift=0.
            term=False
            trunc=False
            for step in range(env.cfg.horizon):
                if time.time()>=deadline:
                    break
                if policy=='procedural':
                    act=procedural_action(env)
                elif policy=='random':
                    act=env.action_space.sample()
                else:
                    act=policy.predict(obs,deterministic=True)[0]
                obs,reward,term,trunc,info=env.step(act)
                total+=reward
                reached |= np.linalg.norm(env.obj-env.ee)<.025
                touched |= info['finger_contacts']>0
                max_lift=max(max_lift,info['lift_m'])
                if writer and episode==0 and step%2==0:
                    writer.append_data(env.render())
                if term or trunc:
                    break
            if not (term or trunc):
                break  # never count an interrupted episode as a completed test
            reason='success' if info['is_success'] else (info['failure'] if info['failure']=='dropped' else ('lost_or_insufficient_hold' if max_lift>=.03 else ('contact_no_lift' if touched else ('reached_no_grasp' if reached else 'not_reached'))))
            rows.append({'seed':seed,'success':info['is_success'],'return':total,'steps':step+1,'failure_type':reason,'reached':bool(reached),'max_lift_m':max_lift,'held_seconds':info['held_seconds']})
    finally:
        if writer:
            writer.close()
        env.close()
    return {'successes':sum(x['success'] for x in rows),'episodes':len(rows),
            'mean_return':float(np.mean([x['return'] for x in rows])) if rows else 0.,
            'requested_episodes':len(seeds),'deadline_interrupted':len(rows)<len(seeds),
            'reached_episodes':sum(x['reached'] for x in rows),
            'failure_types':dict(Counter(x['failure_type'] for x in rows)), 'rows':rows}


def comparison(checkpoint,out,episodes=100,start_seed=20000,config=None,deadline=float('inf')):
    ensure_seed_access(range(start_seed,start_seed+episodes))
    from stable_baselines3 import SAC
    out=Path(out)
    out.mkdir(parents=True,exist_ok=True)
    saved=SAC.load(checkpoint,device='cpu')
    from .config import TaskConfig
    result={'checkpoint':str(checkpoint),'seed_start':start_seed,'distribution':(config or TaskConfig()).dict(),'policies':{}}
    for name,policy in [('procedural','procedural'),('random','random'),('trained',saved)]:
        result['policies'][name]=evaluate(policy,range(start_seed,start_seed+episodes),out/f'{name}.mp4',config,deadline)
        (out/'results.json').write_text(json.dumps(result,indent=2))
        print(name,{k:v for k,v in result['policies'][name].items() if k!='rows'},flush=True)
    result['raw_policies']=result['policies']
    result['policies'],result['common_test_seeds']=matched_results(result['raw_policies'])
    (out/'results.json').write_text(json.dumps(result,indent=2))
    lines=['# SO101 simulation results','',f'Saved policy: `{checkpoint}`. Seeds {start_seed}-{start_seed+episodes-1}.','', '| Policy | Pickups / episodes | Mean return | Reached |', '|---|---:|---:|---:|']
    for name,summary in result['policies'].items():
        lines.append(f"| {name} | {summary['successes']} / {summary['episodes']} | {summary['mean_return']:.3f} | {summary['reached_episodes']} |")
    lines+=['','Trained = compact SAC state policy with demonstration initialization and actor imitation penalty, as recorded in run metadata. The procedural policy is evaluated separately. Reaching is not pickup. All observations of object pose/contact are simulation privileged. This does not validate hardware transfer.','', 'Failure details and per-seed returns are in results.json. MP4 files show the first episode for each policy. Fewer than requested episodes indicates interruption at the configured deadline.']
    (out/'REPORT.md').write_text('\n'.join(lines))
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--checkpoint',required=True)
    parser.add_argument('--out',required=True)
    parser.add_argument('--episodes',type=int,default=100)
    parser.add_argument('--start-seed',type=int,default=20000)
    args=parser.parse_args()
    comparison(args.checkpoint,args.out,args.episodes,args.start_seed)
