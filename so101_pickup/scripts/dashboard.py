#!/usr/bin/env python3
"""Read-only perception dashboard: live camera, detections and system state in a browser. No arm code.

  python3 scripts/dashboard.py                              camera if free, else a running detector service
  python3 scripts/dashboard.py --source synthetic           drawn test scene, no camera and no detector
  python3 scripts/dashboard.py --source folder:PATH         recorded pictures or a recorded experiment
  python3 scripts/dashboard.py --source main=camera:0 --source close=camera:1      two cameras

Then on your computer: ssh -N -L 8092:127.0.0.1:8092 USER@PI   and open http://localhost:8092
Details: docs/DASHBOARD.md
"""
import argparse
import signal
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from so101_pickup import detection_filter as dfl  # noqa: E402
from so101_pickup.config import load_config  # noqa: E402
from so101_pickup.dashboard import core, inference, server, sources, system  # noqa: E402


def main():
    cfg = load_config()
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--source", action="append", help="[NAME=]auto|camera:N|synthetic|detector|folder:PATH; repeat for more cameras")
    ap.add_argument("--size", default="1280x720")
    ap.add_argument("--fps", type=float, default=10)
    ap.add_argument("--port", type=int, default=8092)
    ap.add_argument("--no-detector", action="store_true", help="show pictures only")
    ap.add_argument("--detect-fps", type=float, default=4, help="most detector pictures per second (first camera only)")
    ap.add_argument("--calibration", type=Path, help="table calibration file (default: newest in the calibration folder)")
    ap.add_argument("--allow-synthetic-calibration", action="store_true", help="for tests only")
    ap.add_argument("--data-dir", type=Path, default=Path(cfg["paths"]["log_dir"]).parent / "dashboard")
    ap.add_argument("--dataset", type=Path, default=Path(cfg["paths"]["log_dir"]).parent / "hard_negatives",
                    help="where 'Save sample' puts unlabelled images (scripts/annotate.py --root labels them)")
    ap.add_argument("--filter", type=Path, default=Path(cfg["paths"]["log_dir"]).parent / "config" / "detection_filter.json",
                    help="detection filter settings (regions, thresholds); missing file = defaults")
    a = ap.parse_args()
    if not 0.5 <= a.fps <= 60 or not 0.1 <= a.detect_fps <= 15:
        ap.error("--fps must be 0.5 to 60 and --detect-fps 0.1 to 15")
    size, sch = tuple(int(v) for v in a.size.split("x")), cfg["scheduler"]
    limits = {"hot_c": sch["hot_c"], "hot_fps": sch["hot_fps"], "min_confidence": cfg["pickup"]["min_confidence"],
              "stable_frames": cfg["pickup"]["min_stable_frames"]}
    try:
        fcfg = dfl.load(a.filter)
    except (ValueError, TypeError) as e:
        ap.error(f"{a.filter}: {e}")
    if not a.filter.exists():
        fcfg.min_confidence = limits["min_confidence"]
    stats = system.SystemStats(Path.home())
    stats.start()
    worker, channels = None, []
    for i, spec in enumerate(a.source or ["auto"]):
        name, eq, rest = spec.partition("=")
        name, spec = (name, rest) if eq and ":" not in name else (f"camera {i + 1}", spec)
        try:
            src = sources.make(spec, size, a.fps)
        except ValueError as e:
            ap.error(str(e))
        if i == 0 and not a.no_detector and src.kind not in ("synthetic", "detector service"):
            worker = inference.Worker(inference.container_command(cfg["vision"]["model_path"], sch["threads"], cfg["vision"]["imgsz"]))
        first = i == 0
        cal = core.CalibrationView(Path(cfg["paths"]["calibration_dir"]) if first else Path("/nonexistent"),
                                   a.calibration if first else None, a.allow_synthetic_calibration)
        channels.append(core.Channel(name, src, cal, worker if first else None, a.detect_fps, limits, lambda: stats.latest.get("temp_c"),
                                     detection_filter=dfl.DetectionFilter(dfl.FilterConfig(**fcfg.to_dict()))))
    if len({c.name for c in channels}) != len(channels):
        ap.error("camera names must differ")
    app = core.Dashboard(channels, core.Store(a.data_dir), stats, a.dataset, a.filter)
    srv = server.serve(app, a.port)
    for c in channels:
        c.start()
    stop = []          # a plain list, not threading.Event: Event.set() takes a lock, and a second signal arriving
    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):   # while the main thread holds it deadlocked shutdown
        signal.signal(s, lambda *_: stop.append(1))
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    print(f"dashboard on http://127.0.0.1:{srv.server_port}  (this Pi only; use SSH port forwarding)\nCtrl-C stops it", flush=True)
    while not stop:
        time.sleep(0.2)
    srv.shutdown()
    if app.store.active:
        app.store.active["until"] = 0
    for c in channels:
        c.stop()
    if worker:
        worker.close()
    print("stopped", flush=True)


if __name__ == "__main__":
    main()
