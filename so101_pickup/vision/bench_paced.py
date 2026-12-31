#!/usr/bin/env python3
"""One paced-inference configuration, in the isolated vision container (see scripts/bench_paced.py).
argv: model_dir inputs seconds threads fps(0 = max) policy(latest|queue) imgsz blocktime_ms
A thread plays the recorded frames as a 15 FPS camera; ages are measured from its publish time."""
import collections
import json
import os
import sys
import threading
import time
from pathlib import Path

import cv2
import psutil

sys.path.insert(0, str(Path(__file__).parent))
model_dir, inputs = sys.argv[1], Path(sys.argv[2])
seconds, threads, fps, policy, imgsz = float(sys.argv[3]), int(sys.argv[4]), float(sys.argv[5]), sys.argv[6], int(sys.argv[7])
blocktime = int(sys.argv[8])     # how long idle OpenMP workers spin before sleeping (ncnn default 20)
os.environ["OMP_NUM_THREADS"] = str(threads)
cv2.setNumThreads(1)
import ncnn  # noqa: E402
import torch  # noqa: E402

_Net = ncnn.Net


def Net():      # options must be set BEFORE the model is loaded, or layers keep 4 threads
    n = _Net()
    n.opt.num_threads, n.opt.openmp_blocktime = threads, blocktime
    return n


ncnn.Net = Net
ncnn.set_omp_num_threads(threads)

torch.set_num_threads(1)        # only NCNN's own thread count varies
from ultralytics import YOLO  # noqa: E402

frames = [cv2.resize(cv2.imread(str(p)), (640, 480), interpolation=cv2.INTER_AREA) for p in sorted(inputs.glob("*.jpg"))]
model = YOLO(model_dir, task="detect")
opts = dict(imgsz=imgsz, conf=0.25, verbose=False)
model.predict(frames[0], **opts)
assert model.predictor.model.backend.net.opt.num_threads == threads
for i in range(5):
    model.predict(frames[i % 4], **opts)

CAM = 1 / 15
q, lock, stop, produced = collections.deque(maxlen=1 if policy == "latest" else None), threading.Lock(), threading.Event(), [0]


def camera():
    t = time.monotonic()
    while not stop.is_set():
        with lock:
            q.append((time.monotonic(), produced[0], frames[produced[0] % len(frames)].copy()))
        produced[0] += 1
        t += CAM
        time.sleep(max(0, t - time.monotonic()))


proc = psutil.Process()
print("TIMED_START", flush=True)
cpu0, t0 = proc.cpu_times(), time.monotonic()
threading.Thread(target=camera, daemon=True).start()
ages, infer, waits, gaps, last, n, due = [], [], [], [], None, 0, t0
while time.monotonic() - t0 < seconds:
    if time.monotonic() < due:
        time.sleep(0.002)
        continue
    with lock:
        item = q.popleft() if q else None
    if item is None:
        time.sleep(0.001)
        continue
    s = time.monotonic()
    if fps:
        due = max(due + 1 / fps, s)
    r = model.predict(item[2], **opts)[0]
    r.boxes.xyxy.tolist()
    e = time.monotonic()
    infer.append(1000 * (e - s))
    waits.append(1000 * (s - item[0]))
    ages.append(1000 * (e - item[0]))
    if last is not None:
        gaps.append(1000 * (e - last))
    last, n = e, n + 1
wall = time.monotonic() - t0
stop.set()
c = proc.cpu_times()
print("TIMED_END", flush=True)
print("RESULT " + json.dumps({"threads": threads, "fps_limit": fps, "policy": policy, "imgsz": imgsz, "blocktime_ms": blocktime, "achieved_fps": n / wall,
                              "produced": produced[0], "processed": n, "backlog_end": len(q),
                              "proc_cpu_pct": 100 * (c.user + c.system - cpu0.user - cpu0.system) / wall,
                              "infer_ms": infer, "wait_ms": waits, "age_ms": ages, "gap_ms": gaps}), flush=True)
