#!/usr/bin/env python3
"""Record consecutive full-quality frames of one known, untouched cube placement. Camera only.

  /usr/bin/python3 scripts/capture_burst.py --out ~/so101-data/precision/day1 --placement p01 \\
      --true-x-mm 200 --true-y-mm 0 --true-yaw-deg 0 [--frames 40]

Then: vision/measure_frames.py -> CSV -> scripts/table_calibration.py structure / evaluate.
Uses the fast 1536x864 centre-crop mode; calibrate the camera in the SAME mode.
"""
import argparse
import csv
import os
import re
import subprocess
import sys
from pathlib import Path

W, H, FPS = 1536, 864, 100


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--placement", required=True)
    for n in ("--true-x-mm", "--true-y-mm", "--true-yaw-deg"):
        ap.add_argument(n, type=float, required=True)
    ap.add_argument("--frames", type=int, default=40)
    ap.add_argument("--exposure-ms", type=float, default=8.0)
    ap.add_argument("--gain", type=float, default=8.0)
    a = ap.parse_args()
    if not re.fullmatch(r"[A-Za-z0-9-]+", a.placement) or not 1 <= a.frames <= 100:
        sys.exit("placement: letters, digits, dashes; frames: 1-100")
    if (a.out / f"{a.placement}.csv").exists():
        sys.exit("this placement was already recorded; use a new name")
    if subprocess.run(["pgrep", "rpicam-"], capture_output=True).returncode == 0:
        sys.exit("camera is in use by an rpicam process")
    from PIL import Image
    from picamera2 import Picamera2
    os.umask(0o077)
    a.out.mkdir(parents=True, exist_ok=True)
    cam = Picamera2()
    cam.configure(cam.create_video_configuration(main={"size": (W, H), "format": "BGR888"}, raw={"size": (W, H)}, buffer_count=6, controls={
        "FrameRate": FPS, "ExposureTime": int(a.exposure_ms * 1000), "AnalogueGain": a.gain,
        "AfMode": 0, "LensPosition": float(os.environ.get("LENS_POSITION", "2.5"))}))
    cam.start()
    shots = []
    for i in range(a.frames + 50):             # the first 50 let focus and exposure settle
        r = cam.capture_request()
        if i >= 50:
            shots.append((r.get_metadata()["SensorTimestamp"] / 1e9, r.make_array("main")))
        r.release()
    cam.stop()
    cam.close()
    rows = []
    for i, (t, img) in enumerate(shots):
        name = f"{a.placement}__{i:03d}.png"
        Image.fromarray(img).save(a.out / name, compress_level=1)
        rows.append([name, a.placement, f"{t:.6f}", a.true_x_mm, a.true_y_mm, a.true_yaw_deg])
    with open(a.out / f"{a.placement}.csv", "x", newline="") as f:
        w = csv.writer(f)
        w.writerow(["image", "placement", "captured_s", "true_x_mm", "true_y_mm", "true_yaw_deg"])
        w.writerows(rows)
    gaps = [1000 * (y[0] - x[0]) for x, y in zip(shots, shots[1:])]
    print(f"saved {len(shots)} frames of {a.placement}; frame gap median {sorted(gaps)[len(gaps) // 2]:.1f} ms, max {max(gaps):.1f} ms")


if __name__ == "__main__":
    main()
