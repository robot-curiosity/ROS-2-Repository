"""Observe existing run, then perform offset evaluation; never controls training."""
import argparse,json,subprocess,sys,time,traceback
from datetime import datetime
from pathlib import Path
import psutil
from so101_rl.evaluation_protocol import evaluation_deadline

p=argparse.ArgumentParser()
p.add_argument('--run',default='runs/overnight')
p.add_argument('--plan',default='runs/generalization-plan/plan.json')
p.add_argument('--out',default='runs/overnight-generalization')
args=p.parse_args()
run=Path(args.run).resolve()
if (run/'REWARD_AUDIT_HOLD').exists():
    raise RuntimeError('Reward audit hold: generalization/curriculum is disabled')
plan=Path(args.plan).resolve()
observer=plan.parent/'observer.json'
if observer.exists():
    owner=json.loads(observer.read_text())
    try:
        if psutil.Process(owner['pid']).create_time()==owner['created']:
            raise RuntimeError('Generalization observer already running')
    except psutil.NoSuchProcess:
        pass
manifest=json.loads((run/'manifest.json').read_text())
if not plan.exists():
    raise RuntimeError('Prepare and inspect reachability probes first')
owner={'pid':psutil.Process().pid,'created':psutil.Process().create_time(),
       'state':'waiting_for_original_completion','run':str(run),'plan':str(plan),
       'out':str(Path(args.out).resolve()),'training_control':'none','hardware_deployment_enabled':False}
observer.write_text(json.dumps(owner,indent=2))
try:
    while time.time()<manifest['deadline']+180:
        status=json.loads((run/'status.json').read_text())
        lock=run/'supervisor.lock'
        live=False
        if lock.exists():
            supervisor=json.loads(lock.read_text())
            try:
                live=psutil.Process(supervisor['pid']).create_time()==supervisor['created']
            except psutil.NoSuchProcess:
                pass
        if not live:
            if status['state']!='complete':
                raise RuntimeError('Original supervisor exited without completion; no automatic resume or offset evaluation')
            break
        time.sleep(10)
    else:
        raise RuntimeError('Original run did not complete before its deadline; report blocker')
    # Keep this independent evaluation awake; do not alter system power plans.
    import ctypes
    kernel=ctypes.windll.kernel32
    if kernel.SetThreadExecutionState(0x80000001)==0:
        raise ctypes.WinError()
    try:
        owner['state']='evaluating_frozen_policy'
        observer.write_text(json.dumps(owner,indent=2))
        hard_end=datetime.fromisoformat(manifest['end_time']).timestamp()
        deadline=evaluation_deadline(time.time(),hard_end)
        command=[sys.executable,'-u','-m','so101_rl.generalization','--run',str(run),'--plan',str(plan),'--out',args.out,'--deadline',str(deadline)]
        worker=subprocess.Popen(command)
        try:
            code=worker.wait(timeout=max(1,deadline-time.time()))
        except subprocess.TimeoutExpired:
            # Kill only this observer's own evaluation subtree, including the
            # Windows venv launcher child. Never target the original trainer.
            for child in psutil.Process(worker.pid).children(recursive=True):
                child.terminate()
            worker.terminate()
            worker.wait(timeout=10)
            raise
        if code:
            raise RuntimeError(f'Offset evaluator exited with {code}; inspect its log')
    finally:
        kernel.SetThreadExecutionState(0x80000000)
    owner['state']='complete'
except Exception:
    owner['state']='blocked'
    owner['error']=traceback.format_exc()
    raise
finally:
    owner['updated_at']=datetime.now().astimezone().isoformat()
    observer.write_text(json.dumps(owner,indent=2))
