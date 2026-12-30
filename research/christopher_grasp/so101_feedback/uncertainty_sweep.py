"""Predeclared fixed-placement development screen. Never launches learning."""
import hashlib,json,time,argparse,shutil
from pathlib import Path
from datetime import datetime,timezone,timedelta
import numpy as np
from .uncertainty import UncertainResidualEnv,UNCERTAINTY_ID


def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def save(p,v):p.write_text(json.dumps(v,indent=2)+'\n')


def protocol():
    conditions=[{'id':'nominal','params':{}}]
    for n in (1,2,3):conditions.append({'id':f'delay-{n*20}ms','params':{'delay_ticks':n}})
    for v in (.8,.6,1.2):conditions.append({'id':f'arm-gain-{v}','params':{'arm_gain':v}})
    for v in (.8,1.2):conditions.append({'id':f'gripper-gain-{v}','params':{'gripper_gain':v}})
    for v in (.8,1.2,1.4):conditions.append({'id':f'mass-{25*v:g}g','params':{'mass_scale':v}})
    for v in (1.,.8,.6):conditions.append({'id':f'friction-{v}','params':{'friction':v}})
    # Equivalent equilibrium offset under unsaturated kp, not encoder bias.
    # 1mrad (~0.057deg) at nominal kp corresponds to ~1Nm applied load.
    for j in (1,2):
        for v in (-.001,.001):conditions.append({'id':f'load-j{j}-{v:+g}rad','params':{'tracking_joint':j,'tracking_bias_rad':v}})
    conditions.append({'id':'mild-combination','params':{'delay_ticks':2,'arm_gain':.8,'mass_scale':1.2,'friction':1.}})
    cases=[{'id':'nominal','options':{}}]
    for j in (0,1):
        for sign in (-1,1):
            d=np.zeros(6);d[j]=sign*.01
            cases.append({'id':f'j{j}-{sign:+d}','options':{'joint_offset_rad':d.tolist()}})
    # Seeds do not randomize fixed scene. These are explicit reserved parameter/
    # start identities, not merely different RNG labels on the same reset.
    reserved={'validation':[{'arm_gain':.7,'delay_ticks':1,'joint_offset_rad':[.005,-.005,0,0,0,0]},
                            {'mass_scale':1.3,'friction':.9,'joint_offset_rad':[-.005,.005,0,0,0,0]}],
              'fresh_test':[{'arm_gain':.9,'delay_ticks':2,'joint_offset_rad':[.007,-.003,.004,0,0,0]},
                            {'mass_scale':1.1,'friction':.7,'joint_offset_rad':[-.007,.003,-.004,0,0,0]}]}
    return {'id':UNCERTAINTY_ID,'conditions':conditions,'development_starts':cases,'reserved_unexecuted':reserved,
            'geometry':{'declared_center_m':[.25,0,.012],'cube_side_m':.024,'table_z_m':0,'placement_jitter_m':0},
            'residual':{'absolute_euclidean_bound_m':.0005,'slew_euclidean_m_per_tick':.0001,'period_s':.02,'gripper_control':False},
            'decision_rule':'Screen all conditions. A gap requires >=2 failures in a condition. Test all six constant axial residual extremes on ALL five starts of qualifying conditions (not only failures). Pilot eligible only if one bounded strategy improves >=2 pickups versus zero on same five starts without nominal-condition loss. No guarantee constant probes exhaust possible policies; otherwise stop without RL.',
            'pilot_cap_minutes':30,'screen_cap_minutes':20,
            'task':'unchanged >=3cm lift, >=0.5s continuous bilateral force, no support',
            'delay':'position-setpoint transport only; 0/20/40/60ms; reset queue holds initial commands; encoder packets and host setpoints current',
            'gain':'kp factor; kv sqrt(factor); force limits unchanged',
            'load':'actuator constant force bias kp_nominal * tracking_bias_rad, no encoder/calibration bias',
            'friction':'sliding coefficient on BOTH object and both pads; other friction components unchanged'}


def run(condition,case,deadline,residual=None):
    e=UncertainResidualEnv(condition['params']); rows=[]; info={};guard=None
    peaks={s:np.zeros(3) for s in ('approach','descent','closure','lift')}
    try:
        obs,_=e.reset(seed=10000,options=case['options'])
        initial=e.env.obj.copy().tolist()
        effective={'kp':e.env.model.actuator_gainprm[:6,0].tolist(),
                   'kv':(-e.env.model.actuator_biasprm[:6,2]).tolist(),
                   'bias_force':e.env.model.actuator_biasprm[:6,0].tolist(),
                   'object_mass_kg':float(e.env.model.body('object').mass[0])}
        for k in range(300):
            if time.monotonic()>deadline:raise TimeoutError('Screen wall-clock cap reached')
            p=e.bridge.read(e.env); elapsed=float(e.env.data.time-e.baseline.start)
            goal,_,stage=e.placement.reference(elapsed)
            error=p.cartesian_target_m-p.fk_tcp_m; peaks[stage]=np.maximum(peaks[stage],abs(error))
            row={'step':k,'time_s':elapsed,'stage':stage,'q':p.joint_position_rad.tolist(),
                 'host_command_rad':p.commanded_joint_rad.tolist(),'target_m':p.cartesian_target_m.tolist(),
                 'tcp_m':p.fk_tcp_m.tolist(),'tracking_error_m':error.tolist(),'reference_error_m':(goal-p.fk_tcp_m).tolist()}
            try:obs,r,done,trunc,info=e.step(np.zeros(3) if residual is None else residual)
            except ValueError as exc:guard=str(exc);break
            row.update(reward=r,info=info,offset_m=e.residual.offset.tolist(),
                       applied_command_rad=e.env.last_applied_ctrl.tolist(),object_position_m=e.env.obj.tolist())
            rows.append(row)
            if done:break
        return {'condition':condition['id'],'case':case['id'],'residual':None if residual is None else np.asarray(residual).tolist(),
                'success':bool(info.get('is_success',False)),'termination':'guard' if guard else info.get('termination_reason','budget'),
                'guard':guard,'initial_object_m':initial,'effective_parameters':effective,
                'peak_axis_tracking_m':{k:v.tolist() for k,v in peaks.items()},'rows':rows}
    finally:e.close()


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--out',required=True);args=ap.parse_args()
    out=Path(args.out);out.mkdir(parents=True,exist_ok=False)
    baseline=Path('runs/fixed-feedback-baseline-20261210')
    index={str(p.relative_to(baseline)):sha(p) for p in baseline.rglob('*') if p.is_file()}
    save(out/'baseline-frozen-index.json',index)
    frozen=out/'frozen';frozen.mkdir()
    for name in ('controller.py','simulation.py'):
        shutil.copy2(Path('so101_feedback')/name,frozen/name)
    for name in ('results.json','baseline-controller.json','residual-contract.json','final-integrity.json'):
        shutil.copy2(baseline/name,frozen/name)
    checkpoint=Path('runs/v31-controller-repair-20261209/checkpoints/bc-016000/model.zip')
    assert sha(checkpoint)=='b63ce06066423e4c92586f012d051e82e3c3eb4024949c3c5a0eaba83cf04591'
    plan=protocol();now=datetime.now(timezone.utc)
    plan.update(start_utc=now.isoformat(),screen_deadline_utc=(now+timedelta(minutes=20)).isoformat(),
                original_bc_sha256=sha(checkpoint),source_sha256={str(p):sha(p) for p in Path('so101_feedback').glob('*.py')})
    save(out/'protocol.json',plan)
    deadline=time.monotonic()+20*60;results=[];summaries=[]
    for condition in plan['conditions']:
        batch=[]
        for case in plan['development_starts']:
            r=run(condition,case,deadline);save(out/f"{condition['id']}__{case['id']}.json",r)
            results.append(r);batch.append(r)
        s={'condition':condition['id'],'success':sum(r['success'] for r in batch),'n':len(batch),
           'terminations':[r['termination'] for r in batch],
           'peak_approach_axis_mm':(1000*np.max([r['peak_axis_tracking_m']['approach'] for r in batch],axis=0)).tolist(),
           'peak_descent_axis_mm':(1000*np.max([r['peak_axis_tracking_m']['descent'] for r in batch],axis=0)).tolist()}
        summaries.append(s);save(out/'screen-summary.json',summaries);print(json.dumps(s),flush=True)
    assert all(sha(baseline/k)==v for k,v in index.items()),'Frozen baseline mutated'
    eligible=[s['condition'] for s in summaries if s['success']<=3]
    save(out/'screen-complete.json',{'completed_utc':datetime.now(timezone.utc).isoformat(),'episodes':len(results),
         'eligible_bound_probe_conditions':eligible,'baseline_all_hashes_unchanged':True,'training_updates':0,
         'reserved_validation_and_tests_executed':False})


if __name__=='__main__':main()
