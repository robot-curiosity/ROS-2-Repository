"""Evaluate a frozen checkpoint, reusing identical seeded baseline trials."""
import argparse,json,shutil
from pathlib import Path
from stable_baselines3 import SAC
from so101_rl.config import TaskConfig
from so101_rl.evaluate import evaluate,matched_results

p=argparse.ArgumentParser()
p.add_argument('--checkpoint',required=True)
p.add_argument('--baselines',required=True)
p.add_argument('--out',required=True)
args=p.parse_args()
baseline_path=Path(args.baselines)
baseline=json.loads(baseline_path.read_text())
if baseline['distribution']!=TaskConfig().dict():
    raise ValueError('Baseline task distribution differs from current configuration')
raw=baseline.get('raw_policies',baseline['policies'])
seed_lists=[[row['seed'] for row in raw[name]['rows']] for name in ('procedural','random')]
if seed_lists[0]!=seed_lists[1] or not seed_lists[0]:
    raise ValueError('Baseline seed sets must be equal and nonempty')
out=Path(args.out)
out.mkdir(parents=True,exist_ok=False)
model=SAC.load(args.checkpoint,device='cpu')
result={'checkpoint':args.checkpoint,'baseline_source':str(baseline_path.resolve()),
        'distribution':TaskConfig().dict(),'seed_start':seed_lists[0][0],
        'raw_policies':{name:raw[name] for name in ('procedural','random')}}
result['raw_policies']['trained']=evaluate(model,seed_lists[0],out/'trained.mp4')
result['policies'],result['common_test_seeds']=matched_results(result['raw_policies'])
for name in ('procedural','random'):
    shutil.copyfile(baseline_path.parent/f'{name}.mp4',out/f'{name}.mp4')
(out/'results.json').write_text(json.dumps(result,indent=2))
lines=['# Frozen saved-policy test','',f'Checkpoint: `{args.checkpoint}`.',
       f'Procedural/random rows and videos reused from `{baseline_path}` with exactly matching task configuration and seeds. No tuning or checkpoint selection uses these test results.','',
       '| Policy | Pickups / episodes | Mean return | Reached |','|---|---:|---:|---:|']
for name,summary in result['policies'].items():
    lines.append(f"| {name} | {summary['successes']}/{summary['episodes']} | {summary['mean_return']:.3f} | {summary['reached_episodes']} |")
lines+=['','Trained policy uses demonstration-initialized SAC with actor imitation penalty. Pickup is physical contact, >=3 cm lift, held >=0.5 s without support. This test establishes simulation performance, not improvement over the procedural or imitation baseline and not hardware transfer.']
(out/'REPORT.md').write_text('\n'.join(lines))
print({name:{key:value for key,value in summary.items() if key!='rows'} for name,summary in result['policies'].items()},flush=True)
