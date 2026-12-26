#!/usr/bin/env python3
"""Drive the real detector_service.Detector with a 15 FPS stand-in camera (no camera, no network).
Usage: check_detector_service.py on|off   (/data = folder of jpg frames, /models = model)"""
import json
import os
import re
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
on = sys.argv[1] == "on"
cfg = (ROOT / "config" / "settings.toml").read_text()
cfg = re.sub(r"(\[scheduler\]\nenabled = )\w+", rf"\g<1>{str(on).lower()}", cfg)
cfg = re.sub(r"(?m)^model_path = .*", 'model_path = "/models/m_ncnn_model"', cfg)
cfg = re.sub(r"(?m)^log_dir = .*", 'log_dir = "/tmp"', cfg)
cfg = re.sub(r"(?m)^calibration_dir = .*", 'calibration_dir = "/tmp"', cfg)
cfg = re.sub(r"(?m)^min_confidence = .*", "min_confidence = 0.3", cfg)      # plumbing check, not accuracy
Path("/tmp/s.toml").write_text(cfg)
os.environ["SO101_CONFIG"] = "/tmp/s.toml"
sys.path.insert(0, str(Path(__file__).resolve().parent))
import cv2  # noqa: E402

import detector_service as ds  # noqa: E402



def stream_frame(img):          # centre-crop to 4:3 like the live 640x480 stream
    h, w = img.shape[:2]
    cw, ch = min(w, h * 4 // 3), min(h, w * 3 // 4)
    x, y = (w - cw) // 2, (h - ch) // 2
    return cv2.resize(img[y:y + ch, x:x + cw], (640, 480), interpolation=cv2.INTER_AREA)


frames = [stream_frame(cv2.imread(str(p))) for p in sorted(Path("/data").glob("*.jpg"))]


class Camera:
    t0, show = time.time(), 0

    def latest(self):
        i = int((time.time() - self.t0) * 15)
        return frames[self.show], self.t0 + i / 15, i, ""


cam = Camera()
det = ds.Detector(cam)
hits = [i for i, f in enumerate(frames) if any(c >= ds.PK["min_confidence"] for c in det.model.predict(f, conf=0.25, verbose=False)[0].boxes.conf.tolist())]
empty = [i for i in range(len(frames)) if i not in hits]
if not hits or not empty:
    sys.exit(f"need one frame with and one without a detection; have {len(hits)} and {len(empty)}")
det.start()
out = {"scheduler": on, "threads_env": os.environ.get("OMP_NUM_THREADS")}
for name, show in (("empty", empty[0]), ("object", hits[0])):
    cam.show = show
    time.sleep(1.5)
    seen, modes, ages, errors, end = set(), set(), [], set(), time.time() + 6
    while time.time() < end:
        s = det.state
        if s["frame_id"] not in seen:
            seen.add(s["frame_id"])
            ages.append(s["frame_age_s"])
            modes.add(s.get("scheduler_mode"))
        errors.add(s["error"])
        time.sleep(0.004)
    out[name] = {"fps": round(len(seen) / 6, 1), "modes": sorted(map(str, modes)), "stable": det.state["selection"]["stable"],
                 "median_age_ms": round(1000 * sorted(ages)[len(ages) // 2]), "errors": sorted(errors)}
print("RESULT " + json.dumps(out))
