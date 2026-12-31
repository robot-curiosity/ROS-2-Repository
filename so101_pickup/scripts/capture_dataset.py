#!/usr/bin/env python3
"""Capture validation images, one per Enter press. Camera only; never touches the servo bus.

  python3 scripts/capture_dataset.py --session desk-day --notes "overhead mount, room lights on"

Same size, focus mode and lens position as scripts/start_camera.sh, so images match the live
stream. Move/replace the objects between shots; include shots with NO trash (they measure
false alarms). Use a new --session for each lighting/background. Then: scripts/annotate.py
"""
import argparse
import hashlib
import json
import os
import re
import subprocess
import sys
import time
from pathlib import Path

DEFAULT_ROOT = Path.home() / "so101-data" / "validation"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--session", required=True, help="letters, digits and dashes")
    ap.add_argument("--notes", required=True, help="lighting, background, camera height")
    ap.add_argument("--root", type=Path, default=DEFAULT_ROOT)
    a = ap.parse_args()
    if not re.fullmatch(r"[A-Za-z0-9-]+", a.session):
        sys.exit("session name: letters, digits and dashes only")
    if subprocess.run(["pgrep", "-x", "rpicam-vid"], capture_output=True).returncode == 0:
        sys.exit("rpicam-vid owns the camera; run scripts/stop_vision.sh --camera first")
    lens = os.environ.get("LENS_POSITION", "2.5")
    images = a.root / "images"
    images.mkdir(parents=True, exist_ok=True)
    n = 0
    while True:
        try:
            if input(f"[{n} saved] Enter = capture, q = quit: ").strip().lower() == "q":
                break
        except EOFError:
            break
        out = images / f"{a.session}__{time.strftime('%Y%m%d-%H%M%S')}-{n:03d}.jpg"
        r = subprocess.run(["rpicam-still", "--nopreview", "--timeout", "800", "--width", "640", "--height", "480",
                            "--autofocus-mode", "manual", "--lens-position", lens, "--quality", "95",
                            "--output", str(out)], capture_output=True, text=True)
        if r.returncode or not out.exists():
            print("capture FAILED:\n" + r.stderr[-600:])
            continue
        with open(a.root / "captures.jsonl", "a") as f:
            f.write(json.dumps({"image": out.name, "session": a.session, "notes": a.notes, "lens_position": lens,
                                "time": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
                                "sha256": hashlib.sha256(out.read_bytes()).hexdigest()}) + "\n")
        n += 1
        print(f"  saved {out}")


if __name__ == "__main__":
    main()
