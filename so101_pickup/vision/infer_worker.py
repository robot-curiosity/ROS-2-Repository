#!/usr/bin/env python3
"""Detector for the dashboard. Runs in a throwaway container, started by so101_pickup/dashboard/inference.py.

stdin: 1 byte masks wanted, 4 bytes length, JPEG. stdout: one JSON line per picture. Ends when stdin closes.
Masks are colour separation inside each box (roi_refine.instance_mask), not a segmentation network.
"""
import json
import os
import struct
import sys
import time

out = os.fdopen(os.dup(1), "w", buffering=1)
os.dup2(2, 1)                               # libraries print to stdout; keep that out of the replies

import cv2  # noqa: E402
import numpy as np  # noqa: E402
from ultralytics import YOLO  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from roi_refine import instance_mask  # noqa: E402


def polygon(mask):
    c = max(cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0], key=cv2.contourArea)
    return cv2.approxPolyDP(c, 1.5, True)[:, 0].tolist()


def main():
    model, imgsz, inp = YOLO(sys.argv[1], task="detect"), int(sys.argv[2]), sys.stdin.buffer
    while True:
        head = inp.read(5)
        if len(head) < 5:
            return
        masks, n = struct.unpack(">BI", head)
        img = cv2.imdecode(np.frombuffer(inp.read(n), np.uint8), cv2.IMREAD_COLOR)
        t0 = time.monotonic()
        r = model.predict(img, imgsz=imgsz, conf=0.25, verbose=False)[0]
        ms, dets = (time.monotonic() - t0) * 1000, []
        for b, c, k in zip(r.boxes.xyxy.tolist(), r.boxes.conf.tolist(), r.boxes.cls.tolist()):
            d = dict(zip(("x1", "y1", "x2", "y2"), (round(v, 1) for v in b)), conf=round(c, 3), cls=int(k))
            if masks:
                try:
                    m = instance_mask(img, b)
                    d["mask"] = polygon(m) if m is not None else None
                except (cv2.error, ValueError):
                    d["mask"] = None
            dets.append(d)
        out.write(json.dumps({"infer_ms": round(ms, 1), "detections": dets}) + "\n")


main()
