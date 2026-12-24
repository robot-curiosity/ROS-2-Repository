"""Checkpoint-stop the original worker before its automatic final evaluation.

The original live worker has STOP but no pause-before-final-test hook. Freeze its
supervisor to prevent retries, request STOP at a complete learner boundary, wait
for the durable final checkpoint, then stop processes before final test seeds.
"""
import json,time,hashlib
from datetime import datetime
from pathlib import Path
import psutil

run=Path('runs/overnight').resolve()
audit=Path('runs/reward-audit').resolve()
assert (run/'REWARD_AUDIT_HOLD').exists()
assert not (run/'training_finished.json').exists()
assert not (run/'final_evaluation').exists()
worker_owner=json.loads((run/'run.lock').read_text())
supervisor_owner=json.loads((run/'supervisor.lock').read_text())
worker=psutil.Process(worker_owner['pid'])
supervisor=psutil.Process(supervisor_owner['pid'])
assert worker.create_time()==worker_owner['created']
assert supervisor.create_time()==supervisor_owner['created']
assert supervisor.pid in [p.pid for p in worker.parents()]
record={'requested_at':datetime.now().astimezone().isoformat(),'worker':worker_owner,
        'supervisor':supervisor_owner,'reason':'Confirmed dense contact/lift reward favors avoiding stable success',
        'best_before':json.loads((run/'best.json').read_text()),'final_seeds_used':False}
(audit/'pause_request.json').write_text(json.dumps(record,indent=2))
supervisor.suspend()  # prevents any automatic retry during this controlled stop
(run/'STOP').write_text('Confirmed reward-design bug: checkpoint pause; no reserved final evaluation.\n')
deadline=time.monotonic()+90
try:
    while not (run/'training_finished.json').exists():
        if time.monotonic()>deadline or not worker.is_running():
            raise RuntimeError('Checkpoint-stop did not finish in time; supervisor remains frozen for inspection')
        time.sleep(.01)
    worker.suspend()  # final checkpoint is durable; intercept before final tests
    finished=json.loads((run/'training_finished.json').read_text())
    checkpoint=Path(finished['checkpoint'])
    assert all((checkpoint/name).is_file() for name in ('model.zip','replay.pkl','state.pkl','metadata.json'))
    assert not (run/'final_evaluation').exists(),'Final evaluation unexpectedly started; inspect before claiming untouched seeds'
    record.update(paused_at=datetime.now().astimezone().isoformat(),checkpoint=str(checkpoint),
                  timesteps=finished['timesteps'],updates=finished['updates'],
                  checkpoint_hashes={f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in checkpoint.iterdir() if f.is_file()})
    # Learning already ended cleanly and saved all state. End only these verified
    # processes so no suspended memory/process is required to preserve the run.
    worker.terminate()
    worker.wait(timeout=10)
    supervisor.terminate()
    supervisor.wait(timeout=10)
    record['state']='paused_checkpointed_processes_stopped'
    (run/'paused_for_audit.json').write_text(json.dumps(record,indent=2))
    (run/'status.json').write_text(json.dumps({'state':'paused_for_reward_audit','timesteps':finished['timesteps'],
                                            'updates':finished['updates'],'checkpoint':str(checkpoint),
                                            'updated_timestamp':time.time(),'final_evaluation_started':False,
                                            'reason':record['reason']},indent=2))
    print(json.dumps(record,indent=2),flush=True)
except Exception:
    record['state']='pause_controller_requires_inspection'
    (audit/'pause_failure.json').write_text(json.dumps(record,indent=2))
    raise
