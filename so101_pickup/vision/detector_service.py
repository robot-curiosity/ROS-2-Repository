#!/usr/bin/env python3
"""Live trash detection + browser preview. Runs INSIDE the cleaning-robot container.

  docker exec -d cleaning-robot bash -c 'source /opt/ros/jazzy/setup.bash; \
     source /opt/vision-venv/bin/activate; \
     python /home/christopherg/robot-curiosity/ROS-2-Repository/so101_pickup/vision/detector_service.py'

Single consumer of the UDP stream from the host's rpicam-vid. Serves (network=host):
  /             preview page (boxes, confidence, selected target, frame age, errors)
  /stream.mjpg  annotated MJPEG
  /target       JSON: latest detections + stable selection (presence only; no localization)
  /status       JSON: health
  /outline?u=&v=  JSON: outline (or edges) of the detected item nearest that pixel, worked out when asked

The arm controller on the host polls /target and itself re-checks frame age and
stability; it never trusts this process blindly.
"""
from __future__ import annotations

import json
import math
import os
import sys
import threading
import time
import traceback
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import item_outline  # noqa: E402
from so101_pickup.config import load_config  # noqa: E402
from so101_pickup.perception_scheduler import Observation, Scheduler  # noqa: E402
from so101_pickup.selection import Detection, TargetSelector  # noqa: E402

CFG = load_config()
VC = CFG["vision"]
PK = CFG["pickup"]
SC = CFG.get("scheduler", {})
if SC.get("enabled"):       # must be set before NCNN loads the model
    os.environ["OMP_NUM_THREADS"] = str(SC["threads"])
LOG_PATH = Path(CFG["paths"]["log_dir"]) / "detector.log"


def log(msg: str) -> None:
    line = f"{time.strftime('%H:%M:%S')} {msg}"
    print(line, flush=True)
    with open(LOG_PATH, "a") as f:
        f.write(line + "\n")


def cpu_temp() -> float | None:
    try:
        return int(Path("/sys/class/thermal/thermal_zone0/temp").read_text()) / 1000
    except (OSError, ValueError):
        return None             # the scheduler treats "unknown" as hot


class FrameGrabber(threading.Thread):
    """Continuously drains the stream so we always hold only the newest frame."""

    def __init__(self, url: str):
        super().__init__(daemon=True)
        self.url = url
        self.lock = threading.Lock()
        self.frame = None
        self.frame_time = 0.0
        self.frame_id = 0
        self.error = "starting"

    def run(self):
        while True:
            cap = cv2.VideoCapture(self.url, cv2.CAP_FFMPEG)
            if not cap.isOpened():
                self.error = f"cannot open {self.url}; is scripts/start_camera.sh running on the host?"
                time.sleep(2)
                continue
            fails = 0
            while True:
                ok, frame = cap.read()
                if not ok:
                    fails += 1
                    if fails > 30:
                        self.error = "stream read failures; reconnecting"
                        break
                    time.sleep(0.02)
                    continue
                fails = 0
                with self.lock:
                    self.frame, self.frame_time = frame, time.time()
                    self.frame_id += 1
                    self.error = ""
            cap.release()
            time.sleep(1)

    def latest(self):
        with self.lock:
            return self.frame, self.frame_time, self.frame_id, self.error


class Outliner:
    """Works on the clean picture the detector last looked at, not on the preview, which has boxes drawn in it."""

    def __init__(self, path=VC.get("outline_model_path")):
        self.lock, self.seen, self.net = threading.Lock(), None, None
        try:
            self.net = item_outline.load_model(path) if path and Path(path).exists() else None
        except (cv2.error, AttributeError) as exc:      # AttributeError: OpenCV too old to read the file
            log(f"outline model not usable, edges only: {exc}")

    def look(self, u, v):
        seen = self.seen
        if seen is None or time.time() - seen[2] > 2 * PK["max_frame_age_s"]:
            return {"error": "no fresh picture"}
        frame, dets, _ = seen
        near = [d for d in dets if d.x1 <= u <= d.x2 and d.y1 <= v <= d.y2]
        if not near:
            return {"error": "nothing detected at that pixel"}
        d = min(near, key=lambda d: math.hypot(d.cx - u, d.cy - v))
        with self.lock:                                 # one network, one caller at a time
            return item_outline.look(frame, (d.x1, d.y1, d.x2, d.y2), self.net)


class Detector(threading.Thread):
    def __init__(self, grabber: FrameGrabber):
        super().__init__(daemon=True)
        from ultralytics import YOLO

        self.grabber = grabber
        self.model = YOLO(VC["model_path"], task="detect")
        self.selector = TargetSelector(PK["min_stable_frames"], PK["max_target_jitter_px"],
                                       PK["min_confidence"], PK["max_frame_age_s"])
        self.lock = threading.Lock()
        self.jpeg = None
        self.outliner = Outliner()
        self.state = {"ok": False, "error": "warming up"}
        self.infer_ms = 0.0
        self.sched = Scheduler(SC) if SC.get("enabled") else None      # None = every frame, as before

    def run(self):
        last_id = -1
        while True:
            frame, ftime, fid, gerr = self.grabber.latest()
            now = time.time()
            if frame is None or fid == last_id:
                if frame is None or now - ftime > PK["max_frame_age_s"]:
                    self._publish(None, None, now, ftime, fid,
                                  gerr or f"no new frames for {now - ftime:.1f}s")
                time.sleep(0.01)
                continue
            last_id = fid
            if self.sched:
                mono = time.monotonic()
                if not self.sched.should_process(mono - (now - ftime), mono, cpu_temp()):
                    continue
            try:
                t0 = time.time()
                r = self.model.predict(frame, imgsz=VC["imgsz"], conf=0.25, verbose=False)[0]
                self.infer_ms = (time.time() - t0) * 1000
                dets = [Detection(*map(float, b[:4]), float(c), int(k)) for b, c, k in
                        zip(r.boxes.xyxy.tolist(), r.boxes.conf.tolist(), r.boxes.cls.tolist())]
                self.outliner.seen = (frame, dets, ftime)
                sel = self.selector.update(dets, ftime, time.time(), fid)
                if self.sched:
                    seen = any(d.conf >= PK["min_confidence"] for d in dets)
                    self.sched.observe(Observation(seen, sel.stable), time.monotonic())
                self._publish(frame, dets, time.time(), ftime, fid, gerr, sel)
            except Exception as exc:  # keep serving errors rather than dying silently
                log("detector error: " + "".join(traceback.format_exception_only(exc)).strip())
                self._publish(frame, None, time.time(), ftime, fid, f"detector error: {exc}")
                time.sleep(0.5)

    def _publish(self, frame, dets, now, ftime, fid, err, sel=None):
        age = now - ftime if ftime else None
        state = {
            "ok": not err and sel is not None,
            "error": err or "",
            "wall_time": now,
            "frame_id": fid,
            "frame_time": ftime,
            "frame_age_s": age,
            "infer_ms": round(self.infer_ms, 1),
            "detections": [d.__dict__ for d in dets] if dets else [],
            "selection": sel.to_dict() if sel else None,
        }
        if self.sched:
            state["scheduler_mode"] = self.sched.mode
        # Today's scope: presence only. No camera->arm localization is computed or reported.
        if frame is not None:
            img = frame.copy()
            for d in dets or []:
                cv2.rectangle(img, (int(d.x1), int(d.y1)), (int(d.x2), int(d.y2)), (0, 200, 255), 1)
                cv2.putText(img, f"{d.conf:.2f}", (int(d.x1), int(d.y1) - 3),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 200, 255), 1)
            if sel and sel.detection:
                d = sel.detection
                col = (0, 255, 0) if sel.stable else (0, 165, 255)
                cv2.rectangle(img, (int(d.x1), int(d.y1)), (int(d.x2), int(d.y2)), col, 3)
                cv2.drawMarker(img, (int(d.cx), int(d.cy)), col, cv2.MARKER_CROSS, 18, 2)
            hud = f"age {age*1000:.0f}ms  infer {self.infer_ms:.0f}ms  " if age is not None else ""
            hud += sel.reason if sel else (err or "")
            cv2.rectangle(img, (0, 0), (img.shape[1], 22), (0, 0, 0), -1)
            cv2.putText(img, hud, (5, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                        (0, 0, 255) if err else (255, 255, 255), 1)
            ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 75])
            jpeg = jpg.tobytes() if ok else None
        else:
            jpeg = None
        with self.lock:
            self.state = state
            if jpeg is not None:
                self.jpeg = jpeg


PAGE = """<!doctype html><html><head><title>Vision-triggered pickup gesture: detection</title><style>
body{font-family:sans-serif;background:#111;color:#eee;margin:16px} img{border:1px solid #444}
pre{background:#222;padding:8px;max-width:640px;white-space:pre-wrap} .err{color:#f66;font-weight:bold}
</style></head><body><h3>Vision-triggered pickup gesture: live detection</h3>
<img src="/stream.mjpg" width="640" height="480"><div id="e" class="err"></div><pre id="s"></pre>
<script>
async function tick(){try{const r=await fetch('/target');const j=await r.json();
document.getElementById('e').textContent=j.error?('ERROR: '+j.error):'';
const sel=j.selection||{};document.getElementById('s').textContent=
'frame '+j.frame_id+'  age '+(j.frame_age_s!=null?(j.frame_age_s*1000).toFixed(0)+' ms':'-')+'  infer '+j.infer_ms+' ms\\n'+
'detections: '+j.detections.map(d=>d.conf.toFixed(2)).join(', ')+'\\n'+
'selected: '+(sel.detection?('conf '+sel.detection.conf.toFixed(2)+' centre px '+sel.center_px.map(v=>v.toFixed(0))):'none')+
'  ['+(sel.reason||'')+']  stable='+(sel.stable||false)+'\\n';
}catch(e){document.getElementById('e').textContent='preview server unreachable: '+e}}
setInterval(tick,300);tick();</script></body></html>"""


def make_handler(det: Detector):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, code, ctype, body):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/":
                return self._send(200, "text/html", PAGE.encode())
            if self.path in ("/target", "/status"):
                with det.lock:
                    st = dict(det.state)
                st["served_at"] = time.time()
                return self._send(200, "application/json", json.dumps(st).encode())
            if self.path.startswith("/outline?"):
                try:
                    q = parse_qs(urlparse(self.path).query)
                    out = det.outliner.look(float(q["u"][0]), float(q["v"][0]))
                except Exception as exc:  # noqa: BLE001
                    out = {"error": f"outline failed: {exc}"}
                return self._send(200, "application/json", json.dumps(out).encode())
            if self.path == "/stream.mjpg":
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=f")
                self.end_headers()
                last = None
                try:
                    while True:
                        with det.lock:
                            jpg = det.jpeg
                        if jpg is not None and jpg is not last:
                            last = jpg
                            self.wfile.write(b"--f\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                             + str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n")
                        time.sleep(0.05)
                except (BrokenPipeError, ConnectionResetError):
                    return
            self._send(404, "text/plain", b"not found")

    return H


def main():
    log(f"starting: model={VC['model_path']} stream={VC['stream_url']}")
    grabber = FrameGrabber(VC["stream_url"])
    grabber.start()
    det = Detector(grabber)
    det.start()
    srv = ThreadingHTTPServer((VC["http_host"], VC["http_port"]), make_handler(det))
    log(f"preview on http://<pi-address>:{VC['http_port']}/")
    srv.serve_forever()


if __name__ == "__main__":
    main()
