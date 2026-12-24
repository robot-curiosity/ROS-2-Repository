"""Channels (one per camera), detection history, calibration view and saved experiments."""
from __future__ import annotations

import csv
import io
import json
import math
import os
import re
import shutil
import threading
import time
from collections import deque
from pathlib import Path

import numpy as np

from .. import detection_filter as dfl
from .. import table_calib as tc
from ..selection import Detection, TargetSelector
from .sources import SourceError

IDLE_S = 12.0                               # nobody watching this long -> release the camera
RETRY_S = 3.0
WORKER_IDLE_S = 60.0
MAX_RECORD_S, MAX_RECORD_FPS, MIN_FREE_BYTES = 120, 10.0, 1.5e9
SAMPLE_TAGS = {"false_positive": "detector boxed something that is not trash", "missed": "trash in view the detector missed",
               "correct": "detections look right", "no_trash": "no trash in view (background)"}
COLUMNS = ["time", "camera", "frame_id", "detection", "confidence", "accepted", "reasons", "x1_px", "y1_px", "x2_px", "y2_px", "centre_u_px",
           "centre_v_px", "table_x_mm", "table_y_mm", "radius95_mm", "infer_ms", "result_age_ms", "image_width", "image_height"]


def rate(times, now, window=5.0) -> float:
    n = [t for t in times if now - t <= window]
    return round((len(n) - 1) / (n[-1] - n[0]), 1) if len(n) > 1 and n[-1] > n[0] else 0.0


class CalibrationView:
    """Read-only view of a table calibration. Coordinates appear only if it loads, is valid and fits the picture size."""

    def __init__(self, folder: Path, path: Path | None = None, allow_synthetic: bool = False):
        self.cal, self.path, self.problem = None, None, "no camera calibration found: positions are pixels only"
        files = [path] if path else sorted(Path(folder).glob("*.json"), key=lambda p: -p.stat().st_mtime)
        for p in files:
            try:
                if path is None and json.loads(p.read_text()).get("schema") != tc.SCHEMA:
                    continue
                self.path, self.cal = p, tc.load(p, allow_synthetic)
                self.problem = "" if self.cal.valid else "invalid: " + "; ".join(self.cal.problems)
            except (tc.CalibrationError, OSError, ValueError, KeyError, TypeError, AttributeError) as e:
                if path is None and self.path is None:
                    continue
                self.problem = f"refused: {e}"
            break

    def problem_for(self, w: int, h: int) -> str:
        if not self.problem and (self.cal.intrinsics.width, self.cal.intrinsics.height) != (w, h):
            k = self.cal.intrinsics
            return f"made for {k.width}x{k.height}, picture is {w}x{h}"
        return self.problem

    def locate(self, u: float, v: float, w: int, h: int) -> dict:
        """Point on the table surface under a pixel. Objects with height appear displaced away from the camera."""
        why = self.problem_for(w, h)
        if not why:
            try:
                e = self.cal.pixel_to_mm(u, v)
                return {"x_mm": round(e.xy_mm[0], 1), "y_mm": round(e.xy_mm[1], 1), "radius95_mm": round(e.radius95_mm, 1)}
            except tc.CalibrationError as e:
                why = str(e)
        return {"problem": why}

    def status(self, w: int, h: int) -> dict:
        why = self.problem_for(w, h)
        s = {"ok": not why, "problem": why, "file": self.path.name if self.path else None, "points": []}
        if self.cal:
            s |= {"frame": self.cal.frame, "source": self.cal.source, "created": self.cal.created,
                  "holdout_rms_mm": round(self.cal.holdout_rms_mm, 2), "id": self.cal.calibration_id}
        if not why:
            hull = np.array(self.cal.fit_hull_mm)
            for (x, y), (u, v) in zip(hull, self.cal.mm_to_pixel(hull)):
                s["points"].append({"u": round(float(u), 1), "v": round(float(v), 1), "x_mm": round(float(x)), "y_mm": round(float(y))})
        return s


class Channel:
    """One camera: a reader thread, and a detector thread if this channel has detection."""

    def __init__(self, name, source, calibration, worker=None, detect_fps=4.0, limits=None, temperature=lambda: None,
                 on_result=None, detection_filter=None):
        self.name, self.source, self.calibration, self.worker = name, source, calibration, worker
        self.detect_fps, self.limits, self.temperature, self.on_result = detect_fps, limits or {}, temperature, on_result
        self.detect_on, self.masks_on = True, True
        self.cond, self.frame, self.frame_id = threading.Condition(), None, 0
        self.result, self.error, self.opened = None, "not started", False
        self.frame_times, self.result_times = deque(maxlen=300), deque(maxlen=300)
        self.watched, self.hold_until, self._reopen, self._stop = -1e9, -1e9, False, threading.Event()
        self.selector = TargetSelector(limits.get("stable_frames", 5), 12.0, limits.get("min_confidence", .45), 2.0) \
            if limits else TargetSelector(max_frame_age_s=2.0)
        self.filter = detection_filter or dfl.DetectionFilter(dfl.FilterConfig(
            min_confidence=(limits or {}).get("min_confidence", 0.45)))
        self.threads = [threading.Thread(target=t, daemon=True) for t in (self._read_loop, self._detect_loop)]

    def start(self):
        for t in self.threads:
            t.start()

    def stop(self):
        self._stop.set()
        self.threads[0].join(6)

    def wanted(self) -> bool:
        now = time.monotonic()
        return now - self.watched < IDLE_S or now < self.hold_until

    def reconfigure(self, size=None, fps=None):
        if size:
            self.source.size = tuple(size)
        if fps:
            self.source.fps = fps
        self._reopen = True

    def _read_loop(self):
        while not self._stop.is_set():
            if not self.wanted():
                self.error = "paused: nobody is watching"
                if self.worker and self.worker.state == "running" and time.monotonic() - self.watched > WORKER_IDLE_S:
                    self.worker.close()     # frees its memory; it starts again in a few seconds
                self._stop.wait(0.1)
                continue
            try:
                self.source.open()
                self.opened, self.error, self._reopen = True, "", False
                while not self._stop.is_set() and self.wanted() and not self._reopen:
                    f = self.source.read()
                    with self.cond:
                        self.frame, self.frame_id = f, self.frame_id + 1
                        self.frame_times.append(time.monotonic())
                        self.cond.notify_all()
                    if f.detections is not None and self.detect_on:
                        self._publish(self.frame_id, f, f.meta.get("infer_ms"), f.detections)
            except Exception as e:  # noqa: BLE001  shown on the page, then tried again
                self.error = str(e) if isinstance(e, SourceError) else f"{type(e).__name__}: {e}"
            finally:
                self.opened = False
                try:
                    self.source.close()
                except Exception as e:  # noqa: BLE001
                    self.error = self.error or f"close failed: {e}"
            if self.error:
                self._stop.wait(RETRY_S)

    def detect_limit(self) -> float:
        """Detector pictures per second allowed now; low when the Pi is hot or its temperature is unknown."""
        t = self.temperature()
        hot = t is None or t >= self.limits.get("hot_c", 80.0)
        return min(self.detect_fps, self.limits.get("hot_fps", 2.0)) if hot else self.detect_fps

    def _detect_loop(self):
        last, failed = 0, 0.0
        while not self._stop.is_set():
            with self.cond:
                self.cond.wait_for(lambda: self.frame_id != last, timeout=0.5)
                f, fid = self.frame, self.frame_id
            if f is None or fid == last or not (self.worker and self.detect_on and self.opened) or f.detections is not None \
                    or time.monotonic() - failed < 10:
                last = fid
                self._stop.wait(0.05)
                continue
            last, t0 = fid, time.monotonic()
            try:
                r = self.worker.infer(f.jpeg, self.masks_on)
                self._publish(fid, f, r["infer_ms"], r["detections"])
            except RuntimeError:
                failed = time.monotonic()
            self._stop.wait(max(0.0, 1 / self.detect_limit() - (time.monotonic() - t0)))

    def _publish(self, fid, f, infer_ms, dets):
        now = time.monotonic()
        locate = lambda u, v: self.calibration.locate(u, v, f.width, f.height)  # noqa: E731
        filtered, counts = self.filter.apply(dets, f.width, f.height, locate)
        out = []
        for d in filtered:
            u, v = (d["x1"] + d["x2"]) / 2, (d["y1"] + d["y2"]) / 2
            out.append({**d, "centre": [round(u, 1), round(v, 1)], "table": locate(u, v)})
        self.selector.max_jitter_px = 12.0 * f.width / 640
        self.selector.min_confidence = self.filter.cfg.min_confidence if self.filter.cfg.enabled["confidence"] else 0.0
        ok = [d for d in out if d["accepted"]]       # the target is chosen from ACCEPTED detections only
        sel = self.selector.update([Detection(d["x1"], d["y1"], d["x2"], d["y2"], d["conf"]) for d in ok], f.captured, now, fid)
        s = sel.detection
        chosen = next((i for i, d in enumerate(out) if d["accepted"] and s and (d["x1"], d["y1"], d["conf"]) == (s.x1, s.y1, s.conf)), None)
        r = {"frame_id": fid, "time": time.time() - (now - f.captured), "captured": f.captured, "infer_ms": infer_ms,
             "result_age_ms": round((now - f.captured) * 1000, 1), "width": f.width, "height": f.height, "detections": out,
             "target": chosen, "stable": sel.stable, "target_status": sel.reason, "filter": counts}
        self.result = r
        self.result_times.append(now)
        if self.on_result:
            self.on_result(self.name, r)

    def next_frame(self, after: int, timeout: float = 2.0):
        self.watched = time.monotonic()
        with self.cond:
            self.cond.wait_for(lambda: self.frame_id != after and self.frame is not None, timeout)
            return (None, self.frame_id) if self.frame_id == after or self.frame is None else (self.frame, self.frame_id)

    def workspace_px(self, w: int, h: int):
        """The filter's workspace rectangle drawn through the calibration, or None without a usable one."""
        if self.calibration.problem_for(w, h):
            return None
        ws = self.filter.cfg.workspace
        (x0, x1), (y0, y1), t = ws.x_mm, ws.y_mm, np.linspace(0, 1, 9)[:-1]
        edge = [np.c_[x0 + (x1 - x0) * t, np.full_like(t, y0)], np.c_[np.full_like(t, x1), y0 + (y1 - y0) * t],
                np.c_[x1 - (x1 - x0) * t, np.full_like(t, y1)], np.c_[np.full_like(t, x0), y1 - (y1 - y0) * t]]
        try:
            px = self.calibration.cal.mm_to_pixel(np.concatenate(edge))
        except (tc.CalibrationError, ValueError):
            return None
        return [[round(float(u), 1), round(float(v), 1)] for u, v in px if np.isfinite(u) and np.isfinite(v)]

    def state(self) -> dict:
        now, f, r = time.monotonic(), self.frame, self.result
        s = {"name": self.name, "source": self.source.info(), "running": self.opened, "error": self.error,
             "camera_fps": rate(self.frame_times, now), "inference_fps": rate(self.result_times, now),
             "requested": {"size": list(getattr(self.source, "size", []) or []), "fps": getattr(self.source, "fps", None)},
             "detector": {"on": self.detect_on, "masks": self.masks_on, "limit_fps": self.detect_limit(),
                          "state": self.worker.state if self.worker else "from the source" if f and f.detections is not None
                          else "not attached"},
             "filter": self.filter.cfg.to_dict()}
        if f:
            s |= {"frame_id": self.frame_id, "width": f.width, "height": f.height, "meta": f.meta,
                  "frame_age_ms": round((now - f.captured) * 1000, 1), "calibration": self.calibration.status(f.width, f.height),
                  "workspace_px": self.workspace_px(f.width, f.height)}
        else:
            s["calibration"] = self.calibration.status(0, 0)
        if r and now - r["captured"] < 5:
            s["result"] = {k: v for k, v in r.items() if k != "captured"} | {"age_ms": round((now - r["captured"]) * 1000, 1)}
        return s


def rows(cam: str, r: dict) -> list[dict]:
    """One CSV row per detection; a picture without any still gets a row, so misses can be counted."""
    base = {"time": f"{r['time']:.3f}", "camera": cam, "frame_id": r["frame_id"], "infer_ms": r["infer_ms"],
            "result_age_ms": r["result_age_ms"], "image_width": r["width"], "image_height": r["height"]}
    out = []
    for i, d in enumerate(r["detections"]):
        t = d["table"]
        out.append({**base, "detection": i, "confidence": d["conf"], "accepted": d.get("accepted", ""),
                    "reasons": " ".join(d.get("reasons", [])), "x1_px": d["x1"], "y1_px": d["y1"], "x2_px": d["x2"],
                    "y2_px": d["y2"], "centre_u_px": d["centre"][0], "centre_v_px": d["centre"][1], "table_x_mm": t.get("x_mm"),
                    "table_y_mm": t.get("y_mm"), "radius95_mm": t.get("radius95_mm")})
    return out or [base]


def to_csv(items) -> str:
    b = io.StringIO()
    w = csv.DictWriter(b, COLUMNS, lineterminator="\n")
    w.writeheader()
    w.writerows(items)
    return b.getvalue()


def summary(results: list[dict]) -> dict:
    """Plain measurements of an experiment."""
    best = [max(d["conf"] for d in r["detections"]) for r in results if r["detections"]]
    ms = [r["infer_ms"] for r in results if r["infer_ms"] is not None]
    age = [r["result_age_ms"] for r in results]
    s = {"inferences": len(results), "with_detection": len(best)}
    for k, v in (("confidence", best), ("infer_ms", ms), ("result_age_ms", age)):
        if v:
            s[k] = {"median": round(float(np.median(v)), 3), "p95": round(float(np.percentile(v, 95)), 3),
                    "min": round(min(v), 3), "max": round(max(v), 3)}
    c = [r["detections"][0]["centre"] for r in results if len(r["detections"]) == 1]
    if len(c) > 1:
        s["single_object_centre_sd_px"] = [round(float(x), 2) for x in np.std(c, axis=0, ddof=1)]
    return s


class Store:
    """Snapshots and experiments, readable only by this user, in the data folder outside the repository."""

    def __init__(self, root: Path):
        self.root, self.active, self.lock = Path(root), None, threading.Lock()

    def _dir(self, kind) -> Path:
        if shutil.disk_usage(next(p for p in (self.root, *self.root.parents) if p.exists())).free < MIN_FREE_BYTES:
            raise ValueError("less than 1.5 GB of disk space is free")
        d = self.root / kind
        d.mkdir(parents=True, exist_ok=True, mode=0o700)
        return d

    @staticmethod
    def _write(path: Path, data):
        with open(os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), "wb") as f:
            f.write(data if isinstance(data, bytes) else data.encode())

    @staticmethod
    def _name() -> str:
        return time.strftime("%Y%m%d-%H%M%S") + f"-{time.time_ns() // 10**6 % 1000:03d}"

    def snapshot(self, ch: Channel, note: str = "") -> dict:
        f, fid = ch.frame, ch.frame_id
        if f is None:
            raise ValueError("no picture yet")
        if time.monotonic() - f.captured > 5:
            raise ValueError("the newest picture is more than 5 s old")
        d, name = self._dir("snapshots"), self._name()
        self._write(d / f"{name}.jpg", f.jpeg)
        near = ch.result if ch.result and abs(ch.result["captured"] - f.captured) < 1 else None
        self._write(d / f"{name}.json", json.dumps({
            "camera": ch.name, "frame_id": fid, "size": [f.width, f.height], "source": ch.source.info(), "meta": f.meta,
            "note": note[:500], "nearest_result": near and {k: v for k, v in near.items() if k != "captured"}}, indent=1))
        return {"name": name, "file": f"snapshots/{name}.jpg"}

    def sample(self, ch: Channel, tag: str, root: Path, note: str = "") -> dict:
        """Save the newest picture as an UNLABELLED dataset image (label it later, blind, in scripts/annotate.py).

        The detector's boxes and the filter's reasons go to a separate meta/ file, never into labels/:
        labels must say what is really there, not what the model thought.
        """
        if tag not in SAMPLE_TAGS:
            raise ValueError(f"tag must be one of {sorted(SAMPLE_TAGS)}")
        f, fid = ch.frame, ch.frame_id
        if f is None:
            raise ValueError("no picture yet")
        if time.monotonic() - f.captured > 5:
            raise ValueError("the newest picture is more than 5 s old")
        self._dir("samples")                      # disk-space check
        session = time.strftime("%Y%m%d") + "-dashboard"
        stem = f"{session}__{tag}-{self._name()}"
        img, meta = Path(root) / "images", Path(root) / "meta"
        for p in (img, meta):
            p.mkdir(parents=True, exist_ok=True, mode=0o700)
        self._write(img / f"{stem}.jpg", f.jpeg)
        near = ch.result if ch.result and abs(ch.result["captured"] - f.captured) < 1 else None
        self._write(meta / f"{stem}.json", json.dumps({
            "tag": tag, "tag_meaning": SAMPLE_TAGS[tag], "camera": ch.name, "frame_id": fid, "size": [f.width, f.height],
            "source": ch.source.info(), "meta": f.meta, "note": note[:500], "filter": ch.filter.cfg.to_dict(),
            "saved": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
            "detections": near and near["detections"], "filter_counts": near and near.get("filter")}, indent=1))
        return {"name": stem, "file": f"images/{stem}.jpg", "dataset": str(root)}

    def record(self, ch: Channel, seconds: float, note: str = "") -> dict:
        if not (math.isfinite(seconds) and 1 <= seconds <= MAX_RECORD_S):
            raise ValueError(f"length must be 1 to {MAX_RECORD_S} s")
        with self.lock:
            if self.active:
                raise ValueError("an experiment is already being recorded")
            d = self._dir("experiments") / self._name()
            (d / "frames").mkdir(parents=True, mode=0o700)
            now = time.monotonic()
            self.active = {"name": d.name, "camera": ch.name, "until": now + seconds, "seconds": seconds, "frames": 0, "results": []}
        ch.hold_until = now + seconds + 1
        threading.Thread(target=self._record, args=(ch, d, self.active, note), daemon=True).start()
        return {"name": d.name}

    def _record(self, ch, d, a, note):
        start, wall, last, due, problem = time.monotonic(), time.time(), ch.frame_id, 0.0, ""
        try:
            while time.monotonic() < a["until"]:
                with ch.cond:
                    ch.cond.wait_for(lambda: ch.frame_id != last, 0.5)
                    f, fid = ch.frame, ch.frame_id
                if f is None or fid == last or time.monotonic() < due:
                    last = fid
                    continue
                last, due = fid, time.monotonic() + 0.9 / MAX_RECORD_FPS
                if a["frames"] % 20 == 0:
                    self._dir("experiments")
                self._write(d / "frames" / f"{fid:08d}.jpg", f.jpeg)
                a["frames"] += 1
        except (OSError, ValueError) as e:
            problem = str(e)
        res = [r for c, r in list(a["results"]) if c == ch.name and r["captured"] >= start]
        self._write(d / "measurements.csv", to_csv(x for r in res for x in rows(ch.name, r)))
        self._write(d / "summary.json", json.dumps({
            "name": d.name, "started": wall, "seconds": round(time.monotonic() - start, 1), "frames": a["frames"], "note": note[:500],
            "camera": ch.name, "source": ch.source.info(), "problem": problem, "measurements": summary(res)}, indent=1))
        self.active = None

    def add(self, cam, result):
        a = self.active
        if a:
            a["results"].append((cam, result))

    def status(self) -> dict | None:
        a = self.active
        return a and {"name": a["name"], "camera": a["camera"], "frames": a["frames"], "left_s": round(max(0, a["until"] - time.monotonic()), 1)}

    def listing(self) -> dict:
        snaps = sorted((self.root / "snapshots").glob("*.jpg"), reverse=True)[:12]
        ex = []
        for p in sorted((self.root / "experiments").glob("*/summary.json"), reverse=True)[:12]:
            try:
                ex.append(json.loads(p.read_text()))
            except (OSError, ValueError):
                continue
        return {"snapshots": [p.name for p in snaps], "experiments": ex}

    def file(self, rel: str) -> Path | None:
        ok = re.fullmatch(r"snapshots/[0-9-]+\.(jpg|json)|experiments/[0-9-]+/(measurements\.csv|summary\.json)", rel)
        p = self.root / rel
        return p if ok and p.is_file() and not p.is_symlink() else None


class Dashboard:
    def __init__(self, channels: list[Channel], store: Store, system, dataset_root: Path | None = None,
                 filter_path: Path | None = None):
        self.channels, self.store, self.system = {c.name: c for c in channels}, store, system
        self.dataset_root, self.filter_path = dataset_root, filter_path
        self.history = deque(maxlen=5000)
        for c in channels:
            c.on_result = self._result

    def _result(self, cam, r):
        self.history.append((cam, r))
        self.store.add(cam, r)

    def state(self) -> dict:
        return {"cameras": [c.state() for c in self.channels.values()], "system": self.system.latest,
                "recording": self.store.status(), "time": time.time(), "sample_tags": SAMPLE_TAGS,
                "dataset_root": str(self.dataset_root) if self.dataset_root else None,
                "filter_file": str(self.filter_path) if self.filter_path else None}

    def set_filter(self, ch: Channel, b: dict) -> dict:
        """Change the filter for this session. Only known fields; the config re-validates everything."""
        d = ch.filter.cfg.to_dict()
        if "min_confidence" in b:
            d["min_confidence"] = float(b["min_confidence"])
        for k, v in (b.get("enabled") or {}).items():
            if k not in d["enabled"] or not isinstance(v, bool):
                raise ValueError(f"unknown rule or not true/false: {k}")
            d["enabled"][k] = v
        ch.filter.configure(dfl.FilterConfig(**d))
        return {"ok": True, "filter": ch.filter.cfg.to_dict()}

    def save_filter(self, ch: Channel) -> dict:
        if not self.filter_path:
            raise ValueError("no filter file configured")
        dfl.save(ch.filter.cfg, self.filter_path)
        return {"ok": True, "file": str(self.filter_path)}

    def recent(self, cam: str, n: int = 120) -> list[dict]:
        return [{k: r[k] for k in ("time", "frame_id", "infer_ms", "result_age_ms", "target_status")} |
                {"detections": [{k: d.get(k) for k in ("conf", "centre", "table", "accepted", "reasons")} for d in r["detections"]]}
                for c, r in list(self.history) if c == cam][-n:]
