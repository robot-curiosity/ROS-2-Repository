#!/usr/bin/env python3
"""Detector predictions for every image under /data/images, as normalized boxes. Prints one RESULT line."""
import json
from pathlib import Path

from ultralytics import YOLO

model = YOLO("/models/m_ncnn_model", task="detect")
out = {}
for p in sorted(Path("/data/images").glob("*.jpg")):
    r = model.predict(str(p), imgsz=640, conf=0.001, verbose=False)[0]
    out[p.stem] = [[*b, c] for b, c in zip(r.boxes.xyxyn.clamp(0, 1).tolist(), r.boxes.conf.tolist())]
print("RESULT " + json.dumps(out))
