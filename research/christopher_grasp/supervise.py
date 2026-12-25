"""Detached supervisor: at most two retries, resume only durable checkpoints."""
import argparse,json,subprocess,sys,time
from datetime import datetime
from pathlib import Path
from so101_rl.persistence import RunLock,atomic_json

p=argparse.ArgumentParser()
p.add_argument('--run',default='runs/overnight')
p.add_argument('--hours',type=float,default=8)
p.add_argument('--end-time',default='2026-12-06T22:00:00-08:00')
p.add_argument('--resume',action='store_true')
args=p.parse_args()
run=Path(args.run).resolve()
run.mkdir(parents=True,exist_ok=True)
if (run/'REWARD_AUDIT_HOLD').exists():
    raise RuntimeError('Original run is held for reward audit. Do not restart or reuse v1 replay; use a separately versioned experiment.')
with RunLock(run,'supervisor.lock'):
    for attempt in range(3):
        cmd=[sys.executable,'-u','-m','so101_rl.train','--run',str(run),'--hours',str(args.hours),'--end-time',args.end_time]
        if args.resume or attempt>0:
            if not (run/'latest.json').exists():
                raise RuntimeError('No checkpoint to resume. Refusing automatic reinitialization.')
            cmd.append('--resume')
        with (run/'training.log').open('a',buffering=1) as log:
            worker=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT,cwd=Path(__file__).resolve().parent)
            atomic_json(run/'processes.json',{'supervisor_pid':__import__('os').getpid(),'worker_pid':worker.pid,'attempt':attempt,'command':cmd})
            deadline=datetime.fromisoformat(args.end_time).timestamp()
            while worker.poll() is None:
                if (run/'manifest.json').exists():
                    deadline=json.loads((run/'manifest.json').read_text())['deadline']
                if time.time()>deadline+10:
                    worker.terminate()
                    atomic_json(run/'hard_cutoff.json',{'timestamp':time.time(),'reason':'worker exceeded original deadline','checkpoint':'see latest.json'})
                    break
                time.sleep(1)
            code=worker.wait()
        if code==0:
            break
        atomic_json(run/'supervisor_failure.json',{'attempt':attempt,'exit_code':code,'timestamp':time.time()})
        if (run/'manifest.json').exists():
            manifest=json.loads((run/'manifest.json').read_text())
            if time.time()>=manifest['deadline']:
                raise RuntimeError('Worker failed and original deadline has expired')
        if attempt==2:
            raise RuntimeError('Persistent failure: maximum of two retries exhausted; see training.log')
        time.sleep(5)
