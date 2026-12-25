"""Independent bounded V2 supervisor; never resumes or edits the V1 run."""
import argparse,json,subprocess,sys,time,os,ctypes
from datetime import datetime
from pathlib import Path
import psutil
from so101_rl.persistence import RunLock,atomic_json
from . import OBJECTIVE_ID
from .budget import resolve_deadline,require_explicit_resume


def terminate_own_worker(worker):
    try:
        for child in psutil.Process(worker.pid).children(recursive=True):
            child.terminate()
    except psutil.NoSuchProcess:
        pass
    if worker.poll() is None:
        worker.terminate()
    worker.wait(timeout=10)


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--run',default='runs/v2-bounded')
    parser.add_argument('--end-time')
    parser.add_argument('--hours',type=float,default=8)
    parser.add_argument('--eval-reserve',type=float,default=1500)
    parser.add_argument('--resume',action='store_true')
    args=parser.parse_args()
    run=Path(args.run).resolve()
    run.mkdir(parents=True,exist_ok=True)
    require_explicit_resume(run,args.resume)
    saved=json.loads((run/'manifest.json').read_text()) if (run/'manifest.json').exists() else None
    if saved and saved.get('objective_id')!=OBJECTIVE_ID:
        raise RuntimeError('Refusing to supervise non-V2 run')
    deadline=saved['deadline'] if saved else resolve_deadline(args.end_time,args.hours,time.time())
    args.end_time=datetime.fromtimestamp(deadline).astimezone().isoformat()
    kernel=ctypes.windll.kernel32
    with RunLock(run,'supervisor.lock'):
        if kernel.SetThreadExecutionState(0x80000001)==0:
            raise ctypes.WinError()
        atomic_json(run/'awake.json',{'supervisor_pid':os.getpid(),'idle_sleep_request_accepted':True})
        try:
            for attempt in range(3):
                if time.time()>=deadline:
                    raise RuntimeError('Absolute deadline expired; no restart allowed')
                cmd=[sys.executable,'-u','-m','so101_rl_v2.training','--run',str(run),'--end-time',args.end_time,'--eval-reserve',str(args.eval_reserve)]
                if args.resume or attempt>0:
                    if not (run/'latest.json').exists():
                        raise RuntimeError('No durable checkpoint; refusing automatic reinitialization')
                    cmd.append('--resume')
                with (run/'training.log').open('a',buffering=1) as log:
                    worker=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT,cwd=Path(__file__).resolve().parents[1])
                    atomic_json(run/'processes.json',{'supervisor_pid':os.getpid(),'worker_launcher_pid':worker.pid,'attempt':attempt,'command':cmd})
                    while worker.poll() is None:
                        if (run/'manifest.json').exists():
                            deadline=min(deadline,json.loads((run/'manifest.json').read_text())['deadline'])
                        if time.time()>=deadline:
                            terminate_own_worker(worker)
                            atomic_json(run/'hard_cutoff.json',{'timestamp':time.time(),'reason':'absolute deadline','latest_checkpoint':'latest.json'})
                            return
                        time.sleep(1)
                    code=worker.wait()
                if code==0:
                    return
                atomic_json(run/'supervisor_failure.json',{'attempt':attempt,'exit_code':code,'timestamp':time.time()})
                if (run/'objective_violation.json').exists():
                    return
                if attempt==2:
                    raise RuntimeError('V2 persistent failure after two bounded retries')
                time.sleep(3)
        finally:
            kernel.SetThreadExecutionState(0x80000000)


if __name__=='__main__':
    main()
