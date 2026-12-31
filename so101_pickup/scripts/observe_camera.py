#!/usr/bin/env python3
"""Take one still so a person or coding agent can look through the camera. Read-only: it changes
no settings that persist, starts no service, and has no arm code.

  python3 scripts/observe_camera.py [--note TEXT] [--size 1280x720] [--exposure-ms 8]
  python3 scripts/observe_camera.py --list

Prints JSON with the image path; open that file to look at it. Images stay on this Pi, readable
only by this user. They can show the room and people: do not upload them. Exit 3 = camera in use.
"""
import argparse
import json
import os
import subprocess
import sys
import time
from pathlib import Path


def quality(path) -> dict:
    """Brightness and sharpness, if Pillow and numpy are available."""
    try:
        import numpy as np
        from PIL import Image
        a = np.asarray(Image.open(path).convert("L"), float)
    except Exception:  # noqa: BLE001  quality hints are optional
        return {}
    lap = 4 * a[1:-1, 1:-1] - a[:-2, 1:-1] - a[2:, 1:-1] - a[1:-1, :-2] - a[1:-1, 2:]
    out = {"mean_brightness": round(float(a.mean()), 1), "saturated_pct": round(100 * float((a > 250).mean()), 1),
           "sharpness": round(float(lap.var()), 1)}
    out["warnings"] = [w for w, bad in (("very dark", a.mean() < 30), ("overexposed", (a > 250).mean() > 0.1),
                                        ("little detail: blurred, or a blank scene", lap.var() < 20)) if bad]
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--note", default="")
    ap.add_argument("--size", default="1280x720")
    ap.add_argument("--exposure-ms", type=float, help="fixed exposure instead of automatic")
    ap.add_argument("--sensor-mode", help="e.g. 1536:864 (centre crop, 120 FPS) or 2304:1296 (full view, 56 FPS)")
    ap.add_argument("--dir", type=Path, default=Path.home() / "so101-data" / "observations")
    ap.add_argument("--list", action="store_true")
    a = ap.parse_args()
    if a.list:
        print(json.dumps([json.loads(p.read_text()) for p in sorted(a.dir.glob("*.json"))][-20:], indent=1))
        return
    if subprocess.run(["pgrep", "rpicam-"], capture_output=True).returncode == 0:
        print("camera is in use by another rpicam process; not interrupting it. If the detector is running, "
              "its live view is http://127.0.0.1:8090/stream.mjpg", file=sys.stderr)
        sys.exit(3)
    os.umask(0o077)
    a.dir.mkdir(parents=True, exist_ok=True, mode=0o700)
    w, h = a.size.split("x")
    img = a.dir / f"{time.strftime('%Y%m%d-%H%M%S')}-{time.time_ns() % 10**6:06d}.jpg"
    raw = img.with_suffix(".meta")
    lens = os.environ.get("LENS_POSITION", "2.5")
    cmd = ["rpicam-still", "--nopreview", "--timeout", "800", "--width", str(int(w)), "--height", str(int(h)), "--autofocus-mode",
           "manual", "--lens-position", lens, "--output", str(img), "--metadata", str(raw), "--metadata-format", "json"]
    if a.sensor_mode:
        cmd += ["--mode", a.sensor_mode]
    if a.exposure_ms:
        cmd += ["--shutter", str(int(a.exposure_ms * 1000))]
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=20)
    except subprocess.TimeoutExpired:
        sys.exit("camera did not answer within 20 s")
    if r.returncode or not img.exists():
        sys.exit("capture failed:\n" + r.stderr[-600:])
    md = json.loads(raw.read_text()) if raw.exists() else {}
    raw.unlink(missing_ok=True)
    rec = {"image": str(img), "time": time.strftime("%Y-%m-%dT%H:%M:%S%z"), "note": a.note, "size": a.size,
           "lens_position": md.get("LensPosition", lens), "exposure_ms": md.get("ExposureTime", 0) / 1000 or None,
           "gain": md.get("AnalogueGain"), **quality(img)}
    img.with_suffix(".json").write_text(json.dumps(rec))
    print(json.dumps(rec, indent=1))


if __name__ == "__main__":
    main()
