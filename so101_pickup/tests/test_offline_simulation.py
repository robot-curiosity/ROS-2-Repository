"""Simulation must run with no serial library use, no port and no unlock."""
import json
import subprocess
import sys
import time
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
BLOCK = """
import sys
class Block:
    def find_spec(self, name, path=None, target=None):
        if name.split('.')[0] == 'serial':
            raise ImportError('serial is not available')
sys.meta_path.insert(0, Block())
sys.path[:0] = ['.', 'scripts']
"""


def run(code, **kw):
    return subprocess.run([sys.executable, "-c", BLOCK + code], cwd=ROOT, capture_output=True, text=True, timeout=90, **kw)


def test_sim_gesture_runs_to_completion_without_the_serial_library(tmp_path):
    r = run(f"""
import time, threading, pathlib
import gesture_service as g
g.LOG_DIR = pathlib.Path({str(tmp_path)!r}); g.append_jsonl = lambda *a: None
g.M.update(max_vel_deg_s=400.0, max_accel_deg_s2=4000.0, max_jerk_deg_s3=40000.0)
s = g.Service(live=False)
assert s.bus is None
s.trigger.state = 'TRIGGERED'
threading.Thread(target=s.exec_loop, daemon=True).start()
t = time.time()
while s.last_result is None and time.time() - t < 30: time.sleep(0.05)
print(s.last_result['outcome']); print(s.status()['pose_source'])
print([m for m in sys.modules if m.split('.')[0] == 'serial'])
""")
    assert r.returncode == 0, r.stderr
    out = r.stdout.strip().splitlines()
    assert out[-3] == "gesture completed" and "nominal" in out[-2] and out[-1] == "[]"


def test_injected_pose_is_used():
    from so101_pickup.sim_state import NOMINAL, load_state
    st = load_state(None)
    assert st.pose == {n: s["present_position"] for n, s in NOMINAL.items()}


def test_pose_file_in_servo_dump_format(tmp_path):
    from so101_pickup.sim_state import NOMINAL, load_state
    servos = json.loads(json.dumps(NOMINAL))
    servos["elbow_flex"]["present_position"] = 1400
    p = tmp_path / "pose.json"
    p.write_text(json.dumps({"servos": servos}))
    assert load_state(p).pose["elbow_flex"] == 1400
    del servos["gripper"]
    p.write_text(json.dumps({"servos": servos}))
    with pytest.raises(ValueError):
        load_state(p)


def test_live_mode_is_still_refused():
    r = run("import gesture_service as g\ng.Service(live=True)")
    assert r.returncode != 0 and "LIVE refused" in r.stderr


def test_live_mode_with_gates_forced_true_still_hits_the_bus_lock():
    r = run("import gesture_service as g\ng.P = {k: True for k in g.P}\ng.log = print\ng.Service(live=True)")
    assert r.returncode != 0 and "HardwareLocked" in r.stderr


def test_pickup_dry_run_does_not_try_the_bus():
    src = (ROOT / "scripts" / "pickup.py").read_text()
    assert "if a.execute:\n        try:\n            bus = FeetechBus" in src
