"""Read-only camera utility, with a stand-in camera."""
import json
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
STILL = '''#!/usr/bin/env python3
import sys
a = sys.argv
open(a[a.index("--output") + 1], "wb").write(b"JPEG")
open(a[a.index("--metadata") + 1], "w").write('{"ExposureTime": 8000, "LensPosition": 2.5}')
'''


def observe(tmp, *args, busy=False):
    b = tmp / "bin"
    b.mkdir(exist_ok=True)
    (b / "rpicam-still").write_text(STILL)
    (b / "pgrep").write_text(f"#!/bin/bash\nexit {0 if busy else 1}\n")
    for f in b.iterdir():
        f.chmod(0o755)
    return subprocess.run([sys.executable, "scripts/observe_camera.py", "--dir", str(tmp / "o"), *args], cwd=ROOT, text=True,
                          capture_output=True, env={"PATH": f"{b}:/usr/bin:/bin", "HOME": str(tmp)})


def test_capture_prints_json_with_the_image_path_and_keeps_it_private(tmp_path):
    r = observe(tmp_path, "--note", "checking the mount")
    assert r.returncode == 0, r.stderr
    d = json.loads(r.stdout)
    assert Path(d["image"]).read_bytes() == b"JPEG" and d["note"] == "checking the mount" and d["exposure_ms"] == 8.0
    assert os.stat(d["image"]).st_mode & 0o077 == 0 and os.stat(tmp_path / "o").st_mode & 0o077 == 0


def test_busy_camera_is_left_alone(tmp_path):
    r = observe(tmp_path, busy=True)
    assert r.returncode == 3 and "in use" in r.stderr and not list((tmp_path / "o").glob("*.jpg"))


def test_list_shows_earlier_captures_without_taking_a_new_one(tmp_path):
    observe(tmp_path)
    before = len(list((tmp_path / "o").glob("*.jpg")))
    r = observe(tmp_path, "--list", busy=True)
    assert r.returncode == 0 and len(json.loads(r.stdout)) == before == 1


def test_script_has_no_path_to_the_servos():
    src = (ROOT / "scripts" / "observe_camera.py").read_text()
    assert not any(w in src for w in ("so101_pickup", "feetech", "serial", "ttyACM"))


def test_sensor_mode_is_passed_on(tmp_path):
    global STILL
    old, STILL = STILL, STILL + 'open(a[a.index("--output") + 1] + ".args", "w").write(" ".join(a))\n'
    try:
        r = observe(tmp_path, "--sensor-mode", "1536:864", "--size", "1536x864")
    finally:
        STILL = old
    args = Path(json.loads(r.stdout)["image"] + ".args").read_text()
    assert "--mode 1536:864" in args and "--width 1536 --height 864" in args
