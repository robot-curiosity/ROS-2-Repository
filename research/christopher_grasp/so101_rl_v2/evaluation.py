"""V2-only reward accounting and common-criterion frozen-policy comparisons."""
import json,time,hashlib
from pathlib import Path
from collections import Counter
import numpy as np
from so101_rl.persistence import atomic_json
from .env import PickupEnvV2

COMPONENTS=('potential_delta','time_cost','success_bonus','failure_penalty')


def verify_final_evidence(selection,prior):
    if prior is not None and prior['selection']!=selection:
        raise RuntimeError('Existing final results use a different frozen selection')
    for name,value in selection['policies'].items():
        if value not in ('procedural','random'):
            if hashlib.sha256(Path(value).read_bytes()).hexdigest()!=selection['model_sha256'][name]:
                raise RuntimeError('Frozen final policy hash mismatch: '+name)


def final_seed_permission(seeds,run=None):
    if not any(20000<=seed<=20099 for seed in seeds):
        return
    if run is None or not (Path(run)/'final_selection.json').exists():
        raise RuntimeError('Reserved final seeds require frozen V2 final-stage selection')
    selection=json.loads((Path(run)/'final_selection.json').read_text())
    if selection['phase']!='final_evaluation' or selection['final_seeds']!=[20000,20099]:
        raise RuntimeError('Reserved final seed permission mismatch')


def episode(env,policy,seed,deadline=float('inf'),video=None,trace=None):
    if time.time()>=deadline:
        return None
    import imageio.v2 as imageio
    obs,_=env.reset(seed=seed)
    initial_position=env.obj.tolist()
    env.action_space.seed(seed+900000)
    writer=imageio.get_writer(str(video),fps=25,codec='libx264') if video else None
    stream=Path(trace).open('w') if trace else None
    total=0.
    components={name:0. for name in COMPONENTS}
    max_hold=0.
    max_lift=0.
    try:
        for step in range(env.cfg.horizon):
            if time.time()>=deadline:
                return None
            if isinstance(policy,str):
                if policy=='procedural':
                    from so101_rl.procedural import action
                    act=action(env)
                else:
                    act=env.action_space.sample()
            else:
                act=policy.predict(obs,deterministic=True)[0]
            obs,reward,term,trunc,info=env.step(act)
            assert abs(sum(info['reward_components'][name] for name in COMPONENTS)-reward)<1e-9
            total+=reward
            for name in COMPONENTS:
                components[name]+=info['reward_components'][name]
            max_hold=max(max_hold,info['held_seconds'])
            max_lift=max(max_lift,info['lift_m'])
            if stream:
                stream.write(json.dumps({'step':step+1,'reward':reward,'return':total,'action':np.asarray(act).tolist(),**info})+'\n')
            if writer and step%2==0:
                writer.append_data(env.render())
            if term or trunc:
                break
        from .training import objective_violation
        violation=objective_violation(info,True,total)
        if violation:
            raise RuntimeError('V2 objective violation during evaluation: '+violation)
        return {'seed':seed,'success':info['is_success'],'return_v2':total,'components':components,
                'steps':step+1,'duration_s':info['episode_time_s'],'initial_object_xyz_m':initial_position,
                'max_hold_s':max_hold,'max_lift_m':max_lift,'termination':info['termination_reason'],
                'video':str(video) if video else None,'trace':str(trace) if trace else None}
    finally:
        if stream:
            stream.close()
        if writer:
            writer.close()


def summary(rows,requested):
    return {'episodes':len(rows),'requested_episodes':requested,'successes':sum(row['success'] for row in rows),
            'mean_return_v2':float(np.mean([row['return_v2'] for row in rows])) if rows else None,
            'mean_components':{name:float(np.mean([row['components'][name] for row in rows])) if rows else None for name in COMPONENTS},
            'failure_types':dict(Counter(row['termination'] for row in rows if not row['success'])),'rows':rows}


def validation(policy,deadline=float('inf'),video=None,trace=None):
    env=PickupEnvV2()
    rows=[]
    try:
        for index,seed in enumerate(range(10000,10010)):
            row=episode(env,policy,seed,deadline,video if index==0 else None,trace if index==0 else None)
            if row is None:
                break
            rows.append(row)
    finally:
        env.close()
    return summary(rows,10)


def matched(raw):
    seeds=sorted(set.intersection(*(set(row['seed'] for row in rows) for rows in raw.values())))
    return {name:summary([row for row in rows if row['seed'] in seeds],len(seeds)) for name,rows in raw.items()},seeds


def final_comparison(run,manifest):
    from stable_baselines3 import SAC
    run=Path(run)
    selection=json.loads((run/'final_selection.json').read_text())
    start,count=selection['seed_start'],selection['episodes_per_policy']
    final_seed_permission(range(start,start+count),run)
    output=run/'final_evaluation'
    output.mkdir(exist_ok=True)
    path=output/'results.json'
    prior=json.loads(path.read_text()) if path.exists() else None
    verify_final_evidence(selection,prior)
    policies={name:(value if value in ('procedural','random') else SAC.load(value,device='cpu'))
              for name,value in selection['policies'].items()}
    result=prior if prior is not None else {'selection':selection,'reward_version':'V2 for every policy; historical V1 returns not comparable','raw':{name:[] for name in policies}}
    env=PickupEnvV2()
    try:
        for seed in range(start,start+count):
            for name,policy in policies.items():
                if any(row['seed']==seed for row in result['raw'][name]):
                    continue
                first=seed==start
                stamp=time.time_ns()
                video=output/f'{name}-seed{seed}-{stamp}.mp4' if first else None
                trace=output/f'{name}-seed{seed}-{stamp}.jsonl' if first else None
                row=episode(env,policy,seed,manifest['deadline'],video,trace)
                if row is None:
                    break
                result['raw'][name].append(row)
                atomic_json(path,result)
            if time.time()>=manifest['deadline']:
                break
            result['policies'],result['common_seeds']=matched(result['raw'])
            atomic_json(path,result)
            if (seed-start+1)%10==0:
                print('FINAL_PROGRESS',seed-start+1,flush=True)
    finally:
        env.close()
    result['policies'],result['common_seeds']=matched(result['raw'])
    result['complete']=len(result['common_seeds'])==count
    initial={row['seed']:row for row in result['policies']['initial_v2']['rows']}
    trained=result['policies']['trained_v2']['rows']
    result['paired_trained_vs_initial']={'trained_only_success':sum(row['success'] and not initial[row['seed']]['success'] for row in trained),
                                         'initial_only_success':sum(not row['success'] and initial[row['seed']]['success'] for row in trained)}
    atomic_json(path,result)
    write_report(run,manifest,result)
    return result


def write_report(run,manifest,result):
    initialized=json.loads((run/'initial_validation.json').read_text())
    status=json.loads((run/'training_finished.json').read_text())
    lines=['# Bounded V2 pickup experiment results','',
           f"Source: `{manifest['source_sha']}`; objective `{manifest['objective_id']}`.",
           f"Started {manifest['started_at']}. Deadline {manifest['end_time']}. Training steps {status['timesteps']:,}, SAC updates {status['updates']:,}; elapsed before final evaluation {status['elapsed_seconds']/3600:.3f} hours.",'',
           f"Initial saved V2 policy, BEFORE SAC updates: {initialized['successes']}/{initialized['episodes']} validation pickups. See initialization.json for actor, demonstrations, critics, optimizer and normalization provenance.",'',
           'All final policies use the same corrected physical criterion: >=3 cm lift, continuous >=0.5 s bilateral positive-force finger contact, no environmental support. Same object reset seeds for every policy.','',
           '| Policy | Pickups / matched episodes | Mean return under V2 | Failures |', '|---|---:|---:|---|']
    for name,value in result['policies'].items():
        lines.append(f"| {name} | {value['successes']}/{value['episodes']} | {value['mean_return_v2']} | {value['failure_types']} |")
    lines+=['','Returns in this table are all computed with V2. Historical V1 reward returns are not directly comparable and are not reused. V1_300k refers only to its frozen actor acting in the common V2 environment.',
            '',f"Paired trained-vs-initial outcomes: {result['paired_trained_vs_initial']}. Equal or worse counts do not establish improvement from V2 SAC updates.",
            '',f"Final selection (frozen before final seeds): {result['selection']['policies']}",
            '', 'Task distribution: object center X uniform [0.246,0.254) m and Y uniform [-0.004,0.004) m: an 8 mm x 8 mm square. Fixed 24 mm cube, 25 g, axis-aligned reset; no mass/shape/friction/noise/domain randomization. This establishes only narrow in-distribution simulation performance. No broad grasping or sim-to-real claim.',
            '', 'Full rows, reward components, initial object positions, checkpoint paths and video/trace paths are in final_evaluation/results.json. Raw unmatched/incomplete episodes are excluded from matched counts. Hardware deployment and broader curriculum stayed disabled.']
    if not result['complete']:
        lines+=['','Final evaluation is INCOMPLETE: report only the actual matched count; unrun episodes are neither successes nor failures.']
    text='\n'.join(lines)
    (run/'RESULTS.md').write_text(text)
    (run/'final_evaluation/REPORT.md').write_text(text)
