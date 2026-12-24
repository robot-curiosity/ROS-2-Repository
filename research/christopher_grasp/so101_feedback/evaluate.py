"""Baseline-only evaluation, fresh development protocol and zero-residual checks."""
import argparse,hashlib,json,time
from pathlib import Path
import numpy as np
import torch
from stable_baselines3 import SAC
from so101_rl.persistence import RunLock,atomic_json
from so101_rl_v31.env import ControllerEnv
from so101_rl_v31.rl_compare import development_cases
from .controller import Packet,FixedController,FixedPlacement,BoundedResidual,BASELINE_ID,RESIDUAL_ID
from .simulation import FKBridge,ResidualEnv,CALIBRATION_ID


def fresh_cases():
    env=ControllerEnv();env.reset(seed=10000)
    q=env.data.qpos[:6].copy();limits=env.model.jnt_range[:6].copy();env.close()
    rng=np.random.default_rng(2026121001);cases=[]
    while len(cases)<24:
        delta=rng.uniform(-.02,.02,6)
        if np.any(q+delta<limits[:,0]+1e-5) or np.any(q+delta>limits[:,1]-1e-5):continue
        cases.append({'id':f'fresh-{len(cases):02d}','group':'fresh_development',
                      'options':{'joint_offset_rad':delta.tolist()}})
    return {'seed':2026121001,'nominal_q_rad':q.tolist(),'model_limits_rad':limits.tolist(),
            'sampling':'24 fresh coupled6-joint offsets uniform+/-0.02rad; reject requested positions outside model limits+10urad margin',
            'qualification':'Newly evaluated DEVELOPMENT starts, fixed object. Not held-out final evidence or real-arm validation.',
            'cases':cases}


def verify_logged_controller_actions(result):
    controller=FixedController(FixedPlacement(),calibration_id=CALIBRATION_ID)
    for i,row in enumerate(result['rows']):
        now=row['time_s']
        packet=Packet(now,np.asarray(row['q']),np.asarray(row['commanded_q']),
                      np.asarray(row['target']),np.asarray(row['FK_TCP']),CALIBRATION_ID)
        if i==0:controller.reset(packet,now=now)
        act,_=controller.action(packet,now=now)
        np.testing.assert_array_equal(act,np.asarray(row['baseline_action'],np.float32))
    return len(result['rows'])


def run_case(case,deadline,*,mode='baseline',policy=None,disturbance=None):
    base=ControllerEnv();bridge=FKBridge(base.model)
    base.reset(seed=10000,options=case['options'])
    controller=FixedController(FixedPlacement(),calibration_id=CALIBRATION_ID)
    controller.reset(bridge.read(base),now=base.data.time)
    other=ResidualEnv();obs,_=other.reset(seed=10000,options=case['options'])
    rows=[];matched=True;max_offset=0.;max_offset_slew=0.;previous_offset=np.zeros(3)
    max_hold=0.;max_lift=0.;guard=None;info={'is_success':False,'termination_reason':'budget'}
    rng=np.random.default_rng(2026121002)
    try:
        for k in range(300):
            if time.time()>=deadline:break
            if disturbance is not None and k==10:
                base.target+=np.asarray(disturbance)
                other.env.target+=np.asarray(disturbance)
                obs=other._obs(other.env._obs())
            packet=bridge.read(base)
            try:act,meta=controller.action(packet,now=base.data.time)
            except ValueError as exc:guard=str(exc);info={'is_success':False,'termination_reason':'controller_guard'};break
            row={'step':k,'time_s':float(base.data.time-controller.start),'q':packet.joint_position_rad.tolist(),
                 'target':packet.cartesian_target_m.tolist(),'FK_TCP':packet.fk_tcp_m.tolist(),
                 'commanded_q':packet.commanded_joint_rad.tolist(),'baseline_action':act.tolist(),'controller':meta}
            base_obs,reward,done,trunc,info=base.step(act)
            residual=np.zeros(3) if mode=='baseline' else (policy(obs,k) if callable(policy) else np.asarray(policy))
            try:obs,rr,rd,rt,ri=other.step(residual)
            except ValueError as exc:
                row['residual_guard']=str(exc);rows.append(row)
                info={'is_success':False,'termination_reason':'residual_guard'};break
            offset=other.residual.offset.copy();max_offset=max(max_offset,float(np.max(abs(offset))))
            max_offset_slew=max(max_offset_slew,float(np.max(abs(offset-previous_offset))));previous_offset=offset
            if mode=='baseline':
                equal=np.array_equal(np.asarray(ri['executed_action'],np.float32),act) and np.array_equal(base.data.qpos,other.env.data.qpos) and reward==rr and done==rd
                matched=matched and equal
                if not equal:raise RuntimeError('Zero residual did not reproduce baseline exactly')
            max_hold=max(max_hold,info.get('held_seconds',0));max_lift=max(max_lift,info.get('lift_m',0))
            row['post']={'FK_TCP':bridge.read(base).fk_tcp_m.tolist(),'reward':reward,'info':info,
                         'residual_executed_action':ri['executed_action'],'residual_info':ri}
            rows.append(row)
            # Nonzero residual tests score their OWN task outcome, not baseline outcome.
            if mode!='baseline' and rd:
                info=ri;max_hold=max(max_hold,ri['held_seconds']);max_lift=max(max_lift,ri['lift_m']);break
            if mode=='baseline' and done:break
            if mode!='baseline' and done and not rd:
                # Continue only residual environment after baseline success.
                for j in range(k+1,300):
                    if time.time()>=deadline:break
                    residual=policy(obs,j) if callable(policy) else np.asarray(policy)
                    obs,rr,rd,rt,ri=other.step(residual)
                    max_offset=max(max_offset,float(np.max(abs(other.residual.offset))))
                    if rd:break
                info=ri;break
        return {'case':case['id'],'group':case['group'],'options':case['options'],
                'baseline_success':bool(info['is_success']) if mode=='baseline' else None,
                'success':bool(info['is_success']),'termination':info.get('termination_reason'),
                'zero_residual_exact':matched if mode=='baseline' else None,'guard':guard,
                'max_offset_m':max_offset,'max_offset_change_m':max_offset_slew,
                'max_hold_s':max_hold,'max_lift_m':max_lift,'rows':rows}
    finally:base.close();other.close()


def run_residual_case(case,deadline,policy):
    """Score only the residual-controlled environment, never a parallel baseline."""
    env=ResidualEnv();obs,_=env.reset(seed=10000,options=case['options'])
    rows=[];offset=np.zeros(3);maximum=change=hold=lift=0.;info={'is_success':False,'termination_reason':'budget'}
    try:
        for k in range(300):
            if time.time()>=deadline:break
            residual=policy(obs,k) if callable(policy) else np.asarray(policy)
            packet=env.bridge.read(env.env)
            row={'step':k,'time_s':float(env.env.data.time-env.baseline.start),'FK_TCP':packet.fk_tcp_m.tolist(),
                 'target':packet.cartesian_target_m.tolist(),'residual':np.asarray(residual).tolist()}
            try:obs,reward,done,trunc,info=env.step(residual)
            except ValueError as exc:
                info={'is_success':False,'termination_reason':'residual_guard','error':str(exc)};break
            maximum=max(maximum,float(np.linalg.norm(env.residual.offset)))
            change=max(change,float(np.linalg.norm(env.residual.offset-offset)));offset=env.residual.offset.copy()
            hold=max(hold,info['held_seconds']);lift=max(lift,info['lift_m'])
            row['post']={'reward':reward,'info':info};rows.append(row)
            if done or trunc:break
        return {'case':case['id'],'group':case['group'],'success':info['is_success'],
                'termination':info['termination_reason'],'max_offset_norm_m':maximum,'max_offset_change_norm_m':change,
                'max_hold_s':hold,'max_lift_m':lift,'rows':rows,'baseline_metrics_mixed':False}
    finally:env.close()


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',default='runs/fixed-feedback-baseline-20261210')
    parser.add_argument('--resume-checks',action='store_true')
    args=parser.parse_args()
    with RunLock(Path('runs'),'fixed-feedback-evaluation.lock'):
        out=Path(args.run);deadline=time.time()+600;torch.set_num_threads(1)
        if args.resume_checks:
            manifest=json.loads((out/'manifest.json').read_text())
            if manifest['baseline_id']!=BASELINE_ID:raise RuntimeError('Wrong baseline contract')
            fresh=json.loads((out/'fresh-development-protocol.json').read_text())
            (out/'evaluator-resume.py').write_bytes(Path(__file__).read_bytes())
        else:
            out.mkdir(parents=True,exist_ok=False);fresh=fresh_cases()
            atomic_json(out/'fresh-development-protocol.json',fresh) # Freeze BEFORE outcomes.
        cases=development_cases()+fresh['cases']
        if not args.resume_checks:atomic_json(out/'manifest.json',{'baseline_id':BASELINE_ID,'residual_id':RESIDUAL_ID,
                 'deadline':deadline,'hardware_access':False,'training_updates':0,
                 'placement_reference_m':[.25,0,.012],'reference_status':'declared simulation setup geometry, not measured hardware data',
                 'existing_cases':development_cases(),'fresh_cases_frozen_before_evaluation':True})
        if not args.resume_checks:
            (out/'source').mkdir()
            for p in Path('so101_feedback').glob('*.py'):(out/'source'/p.name).write_bytes(p.read_bytes())
        results=[];verified_resume_actions=0
        for case in cases:
            saved=out/f'{case["id"]}.json'
            if args.resume_checks and saved.exists():
                r=json.loads(saved.read_text());verified_resume_actions+=verify_logged_controller_actions(r)
            else:r=run_case(case,deadline);atomic_json(saved,r)
            results.append({k:v for k,v in r.items() if k!='rows'})
            print('BASELINE',case['id'],r['success'],'ZERO_EXACT',r['zero_residual_exact'],flush=True)
        if args.resume_checks:atomic_json(out/'resume-verification.json',{'completed_controller_actions_recomputed_exact':verified_resume_actions,
                      'completed_physics_cases_not_rerun':True,'fresh_protocol_not_regenerated':True})
        disturbances=[]
        for axis in range(3):
            for sign in (-1,1):
                change=np.zeros(3);change[axis]=sign*.002
                case={'id':f'command-disturbance-{axis}-{sign}','group':'command_recovery','options':None}
                r=run_case(case,deadline,disturbance=change)
                atomic_json(out/f'{case["id"]}.json',r);disturbances.append({k:v for k,v in r.items() if k!='rows'})
        stress=[]
        if all(r['success'] and r['zero_residual_exact'] for r in results):
            env=ResidualEnv();model=SAC('MlpPolicy',env,device='cpu',seed=20261215,
                        policy_kwargs={'net_arch':[64,64]},buffer_size=10000,learning_rate=3e-4,ent_coef='auto_0.01',verbose=0)
            with torch.no_grad():
                model.actor.mu.weight.zero_();model.actor.mu.bias.zero_();model.actor.log_std.weight.zero_();model.actor.log_std.bias.fill_(-3.)
            model.save(out/'untrained-zero-residual-model')
            assert model._n_updates==model.num_timesteps==0
            obs,_=env.reset(seed=10000)
            for _ in range(300):
                a=model.predict(obs,deterministic=True)[0]
                np.testing.assert_array_equal(a,np.zeros(3))
                obs,_,done,_,info=env.step(a)
                if done:break
            atomic_json(out/'untrained-zero-actor-check.json',{'success':info['is_success'],'RL_updates':model._n_updates,
                        'every_action_exactly_zero':True,'contract_id':RESIDUAL_ID,'observation_dim':35,'action_dim':3})
            env.close()
            for axis in range(3):
                for sign in (-1,1):
                    a=np.zeros(3);a[axis]=sign
                    case={'id':f'constant-residual-{axis}-{sign}','group':'residual_stress','options':None}
                    r=run_residual_case(case,deadline,a);atomic_json(out/f'{case["id"]}.json',r)
                    stress.append({k:v for k,v in r.items() if k!='rows'})
            for seed in range(8):
                rng=np.random.default_rng(2026121500+seed)
                case={'id':f'random-residual-{seed}','group':'residual_noise','options':None}
                r=run_residual_case(case,deadline,lambda obs,k:rng.uniform(-1,1,3))
                atomic_json(out/f'{case["id"]}.json',r);stress.append({k:v for k,v in r.items() if k!='rows'})
        summary={'groups':{},'baseline_cases':results,'command_recovery':disturbances,'residual_stress':stress,
                 'training_updates':0,'hardware_access':False,'original_BC_preserved':True}
        for group in ('nominal','perturbed','fresh_development'):
            subset=[r for r in results if r['group']==group]
            complete=[r for r in subset if r['termination']!='budget']
            summary['groups'][group]={'successes':sum(r['success'] for r in complete),'episodes':len(complete),
                                      'unscored_episodes':len(subset)-len(complete),
                                      'zero_residual_exact_cases':sum(r['zero_residual_exact'] for r in subset)}
        atomic_json(out/'results.json',summary);atomic_json(out/'status.json',{'state':'complete','training_updates':0})
        print('COMPLETE',json.dumps(summary['groups']),flush=True)


if __name__=='__main__':main()
