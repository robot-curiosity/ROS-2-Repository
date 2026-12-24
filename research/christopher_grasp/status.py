import argparse,json,time
from datetime import datetime,timezone,timedelta
from pathlib import Path
import psutil

p=argparse.ArgumentParser()
p.add_argument('--run',default='runs/overnight')
args=p.parse_args()
run=Path(args.run)
for filename in ('status.json','processes.json','awake.json','latest.json','best.json'):
    path=run/filename
    if path.exists():
        print(filename,json.loads(path.read_text()))
manifest_path=run/'manifest.json'
if manifest_path.exists():
    manifest=json.loads(manifest_path.read_text())
    print('deadline_pacific',datetime.fromtimestamp(manifest['deadline'],timezone(timedelta(hours=-8))).isoformat())
for filename in ('supervisor.lock','run.lock'):
    path=run/filename
    if path.exists():
        lock=json.loads(path.read_text())
        try:
            process=psutil.Process(lock['pid'])
            print(filename,'live',process.create_time()==lock['created'],'pid',process.pid,'parent',process.ppid(),'cpu_seconds',sum(process.cpu_times()[:2]),'rss_mb',process.memory_info().rss/1e6)
            print('ancestors',[(a.pid,a.name()) for a in process.parents()])
        except psutil.NoSuchProcess:
            print(filename,'stale')
