"""Separate offset tests. Never imported by the existing training worker."""
import argparse,json,time
from collections import Counter
from datetime import datetime
from pathlib import Path
import numpy as np
import gymnasium as gym
import mujoco
import psutil
from .config import TaskConfig
from .env import PickupEnv
from .success import PickupTracker
from .procedural import action as teacher_action
from .evaluation_protocol import evaluation_deadline,read_json_ready

BANDS=((.004,.01),(.01,.02),(.02,.04))


def assert_safe_seeds(seeds):
    if any(20000<=seed<=20099 or 10000<=seed<=10009 or 30000<=seed<=30099 for seed in seeds):
        raise ValueError('Generalization seeds overlap reserved or inspected original-task sets')


def candidates(count=100):
    rows=[]
    for band,(inner,outer) in enumerate(BANDS):
        for index in range(count):
            seed=70000+band*1000+index
            assert_safe_seeds([seed])
            rng=np.random.default_rng(seed)
            while True:
                offset=rng.uniform(-outer,outer,2)
                if max(abs(offset))>inner:
                    break
            rows.append({'band':band,'seed':seed,'inner_m':inner,'outer_m':outer,'offset_m':offset.tolist()})
    return rows


class OffsetEnv(PickupEnv):
    """Change object reset XY only; retain nominal arm start and every task rule.

    Explicit reset mirrors the frozen task's reset. A regression test compares
    zero/offset resets against the original to catch arm-start confounding.
    """
    def __init__(self,positions):
        assert_safe_seeds(positions)
        self.positions=positions
        super().__init__(TaskConfig(position_jitter=0))

    def reset(self,seed=None,options=None):
        gym.Env.reset(self,seed=seed)
        if seed is not None and seed not in self.positions:
            raise ValueError('Offset seed was not declared in this evaluation')
        offset=self.positions.get(seed,(0,0))
        mujoco.mj_resetData(self.model,self.data)
        self.steps=0
        self.tracker=PickupTracker()
        self.initial_height=self.cfg.table_z+self.cfg.object_halfsize
        self.data.qpos[6:9]=[self.cfg.object_x+offset[0],self.cfg.object_y+offset[1],self.initial_height+.0002]
        self.data.qpos[9]=1
        self.target=np.array([self.cfg.object_x,self.cfg.object_y,self.cfg.table_z+.10])
        q,_=self.ik.solve(self.target,[0,-.5,.8,1.2,0])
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


def rollout(env,policy,seed,deadline=float('inf')):
    obs,_=env.reset(seed=seed)
    env.action_space.seed(seed+900000)
    total=0.
    max_lift=0.
    touched=False
    for step in range(env.cfg.horizon):
        if time.time()>=deadline:
            return None
        if isinstance(policy,str):
            action=teacher_action(env) if policy=='procedural' else env.action_space.sample()
        else:
            action=policy.predict(obs,deterministic=True)[0]
        obs,reward,term,trunc,info=env.step(action)
        total+=reward
        max_lift=max(max_lift,info['lift_m'])
        touched |= info['finger_contacts']>0
        if term or trunc:
            break
    failure='success' if info['is_success'] else ('lost_or_insufficient_hold' if max_lift>=.03 else ('contact_no_lift' if touched else 'not_reached'))
    return {'seed':seed,'success':info['is_success'],'return':total,'steps':step+1,
            'max_lift_m':max_lift,'held_seconds':info['held_seconds'],'failure_type':failure}


def summarize(rows):
    return {'episodes':len(rows),'successes':sum(row['success'] for row in rows),
            'mean_return':float(np.mean([row['return'] for row in rows])) if rows else None,
            'failure_types':dict(Counter(row['failure_type'] for row in rows)),'rows':rows}


def write_json(path,value):
    temporary=path.with_suffix('.tmp')
    temporary.write_text(json.dumps(value,indent=2))
    temporary.replace(path)


def prepare(out):
    out.mkdir(parents=True,exist_ok=False)
    rows=candidates()
    boundaries=[]
    for band,(_,outer) in enumerate(BANDS):
        for x in (-outer,0.,outer):
            for y in (-outer,0.,outer):
                if x or y:
                    boundaries.append({'band':band,'seed':80000+len(boundaries),'offset_m':[x,y]})
    env=OffsetEnv({row['seed']:row['offset_m'] for row in boundaries})
    try:
        for row in boundaries:
            row['procedural_probe']=rollout(env,'procedural',row['seed'])
            print('BOUNDARY',row,flush=True)
    finally:
        env.close()
    plan={'prepared_at':datetime.now().astimezone().isoformat(),'training_modified':False,
          'hardware_deployment_enabled':False,'bands_m':BANDS,'sampling':'uniform area in square annuli; max(abs(dx),abs(dy)) is within (inner,outer]',
          'nominal_task':TaskConfig().dict(),'generalization_changes':['object reset XY offset only; no added position jitter'],
          'candidates':rows,'boundary_probes':boundaries,'arm_start':'unchanged nominal [0.25,0,0.10] IK; gripper 0.8 rad',
          'eligibility':'Each sampled point must first pass a full procedural physical pickup. Failed probes are excluded and counted separately; failure is not proof of kinematic unreachability.',
          'checkpoint_rule':'Use the exact saved checkpoint already frozen and evaluated in original final_evaluation/results.json. No checkpoint selection on offset results.',
          'limitations':'Reachability-screened sample, not the whole square. Procedural success is conditioned on eligibility; no workspace-wide or hardware-transfer claim.'}
    write_json(out/'plan.json',plan)
    print('PREPARED',out,flush=True)


def evaluate_after_original(run,plan_path,out,shared_deadline=float('inf')):
    if (run/'REWARD_AUDIT_HOLD').exists():
        raise RuntimeError('Reward audit hold: no generalization until the objective is understood')
    status=json.loads((run/'status.json').read_text())
    if status['state']!='complete':
        raise RuntimeError('Original run is not complete; refuse policy evaluation during training')
    lock=run/'supervisor.lock'
    if lock.exists():
        owner=json.loads(lock.read_text())
        try:
            if psutil.Process(owner['pid']).create_time()==owner['created']:
                raise RuntimeError('Original supervisor is still live; wait for completion')
        except psutil.NoSuchProcess:
            pass
    original=read_json_ready(run/'final_evaluation/results.json')
    if any(summary['episodes']!=100 for summary in original['policies'].values()):
        raise RuntimeError('Original final comparison is incomplete; do not recommend curriculum yet')
    plan=json.loads(plan_path.read_text())
    out.mkdir(parents=True,exist_ok=False)
    manifest=json.loads((run/'manifest.json').read_text())
    deadline=min(shared_deadline,evaluation_deadline(time.time(),datetime.fromisoformat(manifest['end_time']).timestamp()))
    if time.time()>=deadline:
        raise RuntimeError('Offset evaluation deadline already expired')
    from stable_baselines3 import SAC
    import torch
    torch.set_num_threads(1)
    model=SAC.load(original['checkpoint'],device='cpu')
    rows=plan['candidates']
    assert_safe_seeds([row['seed'] for row in rows])
    env=OffsetEnv({row['seed']:row['offset_m'] for row in rows})
    result={'checkpoint':original['checkpoint'],'original_final_results':str(run/'final_evaluation/results.json'),
            'plan':str(plan_path.resolve()),'original_task':manifest['task'],
            'hardware_deployment_enabled':False,'bands':[],'deadline':deadline,
            'selection':'Same checkpoint as original final comparison; no training, selection or reward changes',
            'eligibility':'procedural contact pickup screening; excluded probes are reported, not labeled unreachable'}
    try:
        for band,(inner,outer) in enumerate(BANDS):
            record={'inner_m':inner,'outer_m':outer,'candidates':0,'excluded_probes':[],
                    'procedural_rows':[],'random_rows':[],'trained_rows':[]}
            for row in [entry for entry in rows if entry['band']==band]:
                probe=rollout(env,'procedural',row['seed'],deadline)
                if probe is None:
                    break
                record['candidates']+=1
                probe['offset_m']=row['offset_m']
                if not probe['success']:
                    record['excluded_probes'].append(dict(row,probe=probe))
                    continue
                # Same exact object reset and fixed arm start for all policies.
                random=rollout(env,'random',row['seed'],deadline)
                trained=rollout(env,model,row['seed'],deadline)
                if random is None or trained is None:
                    break
                random['offset_m']=row['offset_m']
                trained['offset_m']=row['offset_m']
                record['procedural_rows'].append(probe)
                record['random_rows'].append(random)
                record['trained_rows'].append(trained)
            record['policies']={name:summarize(record[name+'_rows']) for name in ('procedural','random','trained')}
            result['bands'].append(record)
            write_json(out/'results.json',result)
            print('BAND',outer,'eligible completed',len(record['trained_rows']),'trained successes',record['policies']['trained']['successes'],'excluded',len(record['excluded_probes']),flush=True)
    finally:
        env.close()
    narrow=original['policies']['trained']
    narrow_rate=narrow['successes']/narrow['episodes']
    if narrow_rate<.8:
        recommendation='Stabilize the original narrow task before broadening. Final original-task pickup is below the predeclared 80% gate.'
    elif not result['bands'] or len(result['bands'][0]['trained_rows'])<50:
        recommendation='Insufficient matched generalization episodes for a curriculum decision; finish reachability/control diagnosis and evaluation first.'
    elif any(len(record['trained_rows'])<50 for record in result['bands']) or len(result['bands'])<3:
        recommendation='Generalization coverage is incomplete or too few sampled positions passed the procedural reachability screen. Complete evaluation and control diagnosis before choosing a broader curriculum stage.'
    else:
        first=result['bands'][0]['policies']['trained']
        first_rate=first['successes']/first['episodes']
        if first_rate<narrow_rate-.2:
            recommendation='Recommend a future separate broader-position curriculum starting at +/-1 cm, mixed with original-task replay and refreshed demonstrations. Do not resume automatically; preserve this frozen run and use new training/validation/test seed sets.'
        else:
            recommendation='A future separate broader-position curriculum is reasonable if wider bands show a drop. Choose its first stage from these band results, retain original-task replay and verify control at every new position. These samples do not establish broad grasping ability.'
    result['recommendation']=recommendation
    validations=[json.loads(line) for line in (run/'validation.jsonl').read_text().splitlines() if line.strip()]
    successful=[row['summary']['mean_return'] for row in validations if row['summary']['successes']==10 and row['summary']['episodes']==10]
    zero=[row['summary']['mean_return'] for row in validations if row['summary']['successes']==0 and row['summary']['episodes']==10]
    if successful and zero and max(zero)>min(successful):
        warning='Before any resumed training, audit reward/continuous-hold alignment: zero-pickup validation checkpoints earned higher return than successful ones. Do not simply extend the unchanged reward into a wider curriculum.'
        result['reward_alignment_warning']=warning
        recommendation=warning+' '+recommendation
        result['recommendation']=recommendation
    write_json(out/'results.json',result)
    lines=['# Separate offset generalization evaluation','',f"Frozen policy: `{result['checkpoint']}`.",'Original final seeds 20000-20099 remain a separate report; generalization uses 70000/71000/72000-series seeds.','',
           '| Offset square annulus | Matched reachable episodes | Learned pickups | Mean return | Excluded procedural probes |', '|---|---:|---:|---:|---:|']
    for record in result['bands']:
        summary=record['policies']['trained']
        lines.append(f"| {record['inner_m']*100:g} to {record['outer_m']*100:g} cm | {summary['episodes']} | {summary['successes']} | {summary['mean_return']} | {len(record['excluded_probes'])} |")
    lines+=['','Eligibility requires procedural physical pickup at each exact sampled position. Excluded probes are not proof of unreachability; this screening conditions the reported rates and makes procedural success 100% by construction. Full candidates, exclusions, all three policies and failure types are in results.json.','',recommendation,'','No training or hardware deployment was performed. Object size/mass/orientation and physics remain fixed; broad grasping ability is unverified.']
    (out/'REPORT.md').write_text('\n'.join(lines))


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--prepare',action='store_true')
    parser.add_argument('--run',default='runs/overnight')
    parser.add_argument('--plan',default='runs/generalization-plan/plan.json')
    parser.add_argument('--out',required=True)
    parser.add_argument('--deadline',type=float,default=float('inf'))
    args=parser.parse_args()
    if args.prepare:
        prepare(Path(args.out))
    else:
        evaluate_after_original(Path(args.run),Path(args.plan),Path(args.out),args.deadline)
