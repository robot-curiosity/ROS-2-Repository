"""Request idle-sleep inhibition only while this run's supervisor is alive.

Does not alter power plans, prevent a forced sleep, or keep the display on.
"""
import ctypes,json,os,sys,time
from pathlib import Path
import psutil

run=Path(sys.argv[1]).resolve()
lock=json.loads((run/'supervisor.lock').read_text())
kernel=ctypes.windll.kernel32
result=kernel.SetThreadExecutionState(0x80000001)  # CONTINUOUS | SYSTEM_REQUIRED
if result==0:
    raise ctypes.WinError()
(run/'awake.json').write_text(json.dumps({'helper_pid':os.getpid(),'supervisor_pid':lock['pid'],'request_accepted':True,'started':time.time()}))
try:
    while True:
        try:
            if psutil.Process(lock['pid']).create_time()!=lock['created']:
                break
        except psutil.NoSuchProcess:
            break
        time.sleep(10)
finally:
    kernel.SetThreadExecutionState(0x80000000)
