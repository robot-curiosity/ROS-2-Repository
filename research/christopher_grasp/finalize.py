"""Write a concise, matched-seed report after a detached run finishes.

This observer never restarts or controls the learner. It also handles older live
workers whose partial evaluation report did not yet intersect completed seeds.
"""
import argparse,json,statistics,time
from datetime import datetime,timezone,timedelta
from pathlib import Path
from collections import Counter
import psutil

p=argparse.ArgumentParser()
p.add_argument('--run',default='runs/overnight')
p.add_argument('--watch',action='store_true')
args=p.parse_args()
run=Path(args.run).resolve()
manifest=json.loads((run/'manifest.json').read_text())
if args.watch:
    while time.time()<manifest['deadline']+30:
        lock_path=run/'supervisor.lock'
        live=False
        if lock_path.exists():
            owner=json.loads(lock_path.read_text())
            try:
                live=psutil.Process(owner['pid']).create_time()==owner['created']
            except psutil.NoSuchProcess:
                pass
        if not live:
            break
        time.sleep(10)

lines=['# SO101 unattended experiment results','',
       f"Source commit: `{manifest['source_sha']}`. Model revision: `{manifest['model_revision']}`.",
       f"Started {manifest['started_at']}; original deadline {datetime.fromtimestamp(manifest['deadline'],timezone(timedelta(hours=-8))).isoformat()}.",'']
finished_path=run/'training_finished.json'
if finished_path.exists():
    finished=json.loads(finished_path.read_text())
    lines += [f"Training phase wall time (including initialization/validation): {finished['wall_seconds']/3600:.3f} hours. Environment steps: {finished['timesteps']:,}; SAC updates: {finished['updates']:,}. Actor changed during SAC: {finished['actor_changed_during_sac']}.",'']
result_path=run/'final_evaluation/results.json'
if result_path.exists():
    result=json.loads(result_path.read_text())
    raw=result.get('raw_policies',result['policies'])
    if set(raw)=={'procedural','random','trained'}:
        common=sorted(set.intersection(*(set(row['seed'] for row in summary['rows']) for summary in raw.values())))
        matched={}
        lines+=['Only seeds completed by all three policies are compared. Unmatched raw episodes remain in JSON.','', '| Policy | Pickup / matched episodes | Mean return | Failures |','|---|---:|---:|---|']
        for name,summary in raw.items():
            rows=[row for row in summary['rows'] if row['seed'] in common]
            success=sum(row['success'] for row in rows)
            mean=statistics.mean(row['return'] for row in rows) if rows else 0.
            failures=dict(Counter(row['failure_type'] for row in rows if not row['success']))
            matched[name]={'episodes':len(rows),'successes':success,'mean_return':mean,'failure_types':failures}
            lines.append(f'| {name} | {success}/{len(rows)} | {mean:.3f} | {failures} |')
        result['matched_summary']=matched
        result['common_test_seeds']=common
        result_path.write_text(json.dumps(result,indent=2))
        lines+=['',f"Evaluated saved policy: `{result['checkpoint']}`."]
        if len(common)<100:
            lines+=['','Evaluation is incomplete: fewer than 100 matched test episodes. Do not interpret missing episodes as failures or successes.']
    else:
        lines+=['Evaluation interrupted before all policy results were written. Partial results are in JSON.']
else:
    lines+=['No final comparison was produced. Inspect status.json, training.log and supervisor_failure.json for blockers.']
lines+=['','Algorithm: demonstration-initialized SB3 SAC with an explicit actor imitation penalty. Procedural baseline success does not prove learned pickup or RL improvement. Exact simulator object/contact states are privileged; camera-only operation and sim-to-real transfer were not tested.','', 'Checkpoints: latest.json and best.json. Videos: final_evaluation/procedural.mp4, random.mp4, trained.mp4. No hardware connection or motion occurred.']
(run/'RESULTS.md').write_text('\n'.join(lines))
print(run/'RESULTS.md',flush=True)
