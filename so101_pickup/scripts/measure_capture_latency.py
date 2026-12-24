#!/usr/bin/env python3
"""Exposure -> frame-in-Python delay, from the sensor's own timestamps. Saves no images.
Run with the system Python (it has picamera2):  /usr/bin/python3 scripts/measure_capture_latency.py"""
import json
import subprocess
import sys
import time

import numpy as np
from picamera2 import Picamera2

if subprocess.run(["pgrep", "-x", "rpicam-vid|rpicam-still"], capture_output=True).returncode == 0:
    sys.exit("camera is in use; not interrupting it")
boot_minus_mono = time.clock_gettime(time.CLOCK_BOOTTIME) - time.monotonic()
cam, rows = Picamera2(), []
for size, raw in (((640, 480), (2304, 1296)), ((1536, 864), (2304, 1296)), ((2304, 1296), (2304, 1296))):
    cam.configure(cam.create_video_configuration(main={"size": size, "format": "RGB888"}, raw={"size": raw},
                                                 buffer_count=3, controls={"FrameRate": 30}))
    cam.start()
    lat, exp, copy = [], [], []
    for i in range(75):
        req = cam.capture_request()
        md = req.get_metadata()
        t0 = time.monotonic()
        a = req.make_array("main")
        t = time.monotonic()
        req.release()
        if i >= 15:
            lat.append(1000 * (t - (md["SensorTimestamp"] / 1e9 - boot_minus_mono)))
            copy.append(1000 * (t - t0))
            exp.append(md["ExposureTime"] / 1000)
    cam.stop()
    rows.append({"size": size, "shape": list(a.shape), "latency_ms": {"median": float(np.median(lat)), "p95": float(np.percentile(lat, 95)),
                 "max": max(lat)}, "copy_ms": float(np.median(copy)), "exposure_ms": float(np.median(exp))})
cam.close()
print(json.dumps({"boottime_minus_monotonic_s": boot_minus_mono, "results": rows}, indent=1))
