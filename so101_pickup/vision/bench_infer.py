#!/usr/bin/env python3
"""Timed inference of ONE model over a fixed frame set. Runs in the isolated vision container;
driven by scripts/bench_models.py. Prints one JSON line prefixed RESULT."""
import hashlib
import json
import sys
import time
from pathlib import Path

import cv2
import psutil

model_dir, inputs, seconds = Path(sys.argv[1]), Path(sys.argv[2]), float(sys.argv[3])
W, H = 640, 480          # what scripts/start_camera.sh delivers


def to_stream_size(img):
    """Centre-crop to 4:3, then resize: every frame enters the model like a live 640x480 frame."""
    h, w = img.shape[:2]
    cw, ch = min(w, h * 4 // 3), min(h, w * 3 // 4)
    x, y = (w - cw) // 2, (h - ch) // 2
    return cv2.resize(img[y:y + ch, x:x + cw], (W, H), interpolation=cv2.INTER_AREA)


paths = sorted(inputs.glob("*.jpg"))
frames = [to_stream_size(cv2.imread(str(p))) for p in paths]
from ultralytics import YOLO  # noqa: E402

proc = psutil.Process()
t0 = time.perf_counter()
model = YOLO(str(model_dir), task="detect")
opts = dict(imgsz=640, conf=0.25, verbose=False)   # same call as vision/detector_service.py
model.predict(frames[0], **opts)
load_s = time.perf_counter() - t0
detections = {}
for i in range(20):                                   # warm-up, not timed
    j = i % len(frames)
    r = model.predict(frames[j], **opts)[0]
    detections[paths[j].name] = [round(c, 3) for c in r.boxes.conf.tolist()]
print("TIMED_START", flush=True)
total, infer, rss = [], [], []
cpu0, wall0 = proc.cpu_times(), time.perf_counter()
i = 0
while time.perf_counter() - wall0 < seconds or i % len(frames):   # whole cycles only
    t = time.perf_counter()
    r = model.predict(frames[i % len(frames)], **opts)[0]
    r.boxes.xyxy.tolist()
    total.append((time.perf_counter() - t) * 1000)
    infer.append(r.speed["inference"])
    i += 1
    if i % 4 == 0:
        rss.append(proc.memory_info().rss)
wall = time.perf_counter() - wall0
cpu1 = proc.cpu_times()
print("TIMED_END", flush=True)
hwm = next(int(x.split()[1]) * 1024 for x in open("/proc/self/status") if x.startswith("VmHWM"))
be = model.predictor.model
print("RESULT " + json.dumps({
    "backend": type(getattr(be, "backend", be)).__name__, "format": getattr(be, "format", None),
    "threads": getattr(getattr(getattr(be, "backend", None), "net", None), "opt", None)
    and be.backend.net.opt.num_threads,
    "input": list(model.predictor.imgsz), "total_ms": total, "infer_ms": infer, "wall_s": wall, "load_s": load_s,
    "proc_cpu_pct": 100 * ((cpu1.user + cpu1.system) - (cpu0.user + cpu0.system)) / wall,
    "rss_mean": sum(rss) / len(rss), "rss_peak": hwm, "detections_not_accuracy": detections,
    "frames_sha256": hashlib.sha256(b"".join(f.tobytes() for f in frames)).hexdigest()}), flush=True)
