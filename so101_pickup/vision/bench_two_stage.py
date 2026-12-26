#!/usr/bin/env python3
"""(A) ROI refinement time while YOLO runs beside it. (B) Cost of a segmentation network.
B uses UNTRAINED weights built from the architecture file: valid for speed, meaningless for accuracy."""
import json
import os
import subprocess
import sys
import threading
import time
from pathlib import Path

os.environ["OMP_NUM_THREADS"] = "2"
sys.path[:0] = [str(Path(__file__).resolve().parents[1]), str(Path(__file__).resolve().parent)]
import cv2  # noqa: E402
import numpy as np  # noqa: E402

import bench_refine as br  # noqa: E402
import roi_refine as rr  # noqa: E402


def pct(v):
    return {k: round(float(np.percentile(v, q)), 2) for k, q in (("median", 50), ("p95", 95), ("max", 100))}


def refine_loop(w, h, z, seconds):
    cv2.setNumThreads(1)
    cam, rng = br.camera(w, h, z), np.random.default_rng(0)
    patch, _, off, side = br.render(cam, np.array([230.0, 20.0]), 25.0, "plain", rng)
    frame = np.full((h, w, 3), 200, np.uint8)
    x, y = off.astype(int)
    frame[y:y + patch.shape[0], x:x + patch.shape[1]] = patch
    c = cam.project([[230.0, 20.0]], z=12.0)[0]
    ms, t0 = [], time.monotonic()
    while time.monotonic() - t0 < seconds:
        t = time.perf_counter()
        assert rr.refine(frame, (*(c - side / 2), *(c + side / 2)), side) is not None
        ms.append(1000 * (time.perf_counter() - t))
        time.sleep(1 / 30)
    return pct(ms)


if len(sys.argv) > 2:       # child process: refinement only
    print(json.dumps(refine_loop(*map(int, sys.argv[1:4]), 5)))
    sys.exit()

import torch  # noqa: E402
from ultralytics import YOLO  # noqa: E402

out = {"refine_ms": {}, "network_ms": {}}
yolo = YOLO("/models/m_ncnn_model", task="detect")
img = np.full((480, 640, 3), 127, np.uint8)
yolo.predict(img, imgsz=640, verbose=False)
for w, h, z in ((640, 480, 400), (2304, 1296, 600)):
    for busy in (False, True):
        stop, n, ms = threading.Event(), 0, []
        p = subprocess.Popen([sys.executable, __file__, str(w), str(h), str(z)], stdout=subprocess.PIPE, text=True)
        while p.poll() is None:
            if busy:
                t = time.perf_counter()
                yolo.predict(img, imgsz=640, verbose=False)
                ms.append(1000 * (time.perf_counter() - t))
            else:
                time.sleep(0.02)
        r = json.loads(p.stdout.read().splitlines()[-1])
        out["refine_ms"][f"{w}x{h} " + ("beside YOLO" if busy else "alone")] = {**r, **({"yolo_median_ms": pct(ms)["median"]} if busy else {})}

torch.set_num_threads(2)
for name in ("yolo11n.yaml", "yolo11n-seg.yaml"):
    net = YOLO(name).model.eval()
    for size in (640, 320, 160):
        x, v = torch.zeros(1, 3, size, size), []
        with torch.inference_mode():
            for i in range(9):
                t = time.perf_counter()
                net(x)
                v.append(1000 * (time.perf_counter() - t))
        out["network_ms"][f"{name} {size} (PyTorch, 2 threads, untrained)"] = round(float(np.median(v[2:])), 1)
    out["network_ms"][f"{name} parameters"] = sum(q.numel() for q in net.parameters())
print("RESULT " + json.dumps(out))
