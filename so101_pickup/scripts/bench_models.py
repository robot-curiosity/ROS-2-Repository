#!/usr/bin/env python3
"""Benchmark both trash detectors one at a time on identical recorded frames (speed only).

  ~/robot-arm/.venv/bin/python scripts/bench_models.py --out ~/so101-data/benchmarks/NAME

Order is A B B A with a cool-down before each run, so drift affects both models equally.
A run counts only if other processes used < MAX_OTHER_PCT of the CPU while it was timed;
contaminated runs are kept in raw.json, marked, and repeated. Leave the Pi alone meanwhile.
Each run is a fresh container with no network, devices or capabilities and read-only mounts.
"""
import argparse
import hashlib
import json
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from so101_pickup.bench_stats import decode_throttled, summarize_latency  # noqa: E402

HOME = Path.home()
MODELS = {"trash_dataset": HOME / "cleaning-robot/models/best_ncnn_model", "taco": HOME / "best_ncnn_model"}
FRAMES = {"bottle.jpg": HOME / "cleaning-robot/trash-test.jpg", "wall.jpg": HOME / "cleaning-robot/camera-test.jpg",
          "glare.jpg": HOME / "so101-data/logs/stream_check.jpg", "dark.jpg": HOME / "cleaning-robot/stream-test.jpg"}
MAX_OTHER_PCT = 6.0      # % of all four cores
IMAGE = "cleaning-robot-ros2:latest"


def sh(*c):
    return subprocess.run(c, capture_output=True, text=True, check=True).stdout.strip()


def temp():
    return float(sh("vcgencmd", "measure_temp").split("=")[1].split("'")[0])


def cpu_stat():
    v = list(map(int, open("/proc/stat").readline().split()[1:9]))
    return sum(v), v[3] + v[4]


def run(name, model, inputs, seconds, cool_to, cool_max):
    t0 = time.time()
    while True:      # wait (bounded) for a cool AND quiet machine
        s0 = cpu_stat()
        time.sleep(2)
        s1 = cpu_stat()
        background = 100 * (1 - (s1[1] - s0[1]) / (s1[0] - s0[0]))
        waited = time.time() - t0
        if (temp() <= cool_to and background < MAX_OTHER_PCT) or waited > cool_max:
            break
    cmd = ["docker", "run", "--rm", "--network", "none", "--cap-drop", "ALL", "--read-only", "--tmpfs", "/tmp",
           "--security-opt", "no-new-privileges", "--user", "1000:1000", "-e", "YOLO_CONFIG_DIR=/tmp", "-e", "HOME=/tmp",
           "-e", "PYTHONDONTWRITEBYTECODE=1", "-v", f"{model}:/models/m_ncnn_model:ro", "-v", f"{inputs}:/inputs:ro",
           "-v", f"{ROOT / 'vision'}:/app:ro", "-w", "/tmp", "--entrypoint", "/opt/vision-venv/bin/python", IMAGE,
           "/app/bench_infer.py", "/models/m_ncnn_model", "/inputs", str(seconds)]
    start_temp, samples, timed = temp(), [], threading.Event()
    p = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)

    def sample():
        while p.poll() is None:
            if timed.is_set():
                samples.append({"temp_c": temp(), "throttled": sh("vcgencmd", "get_throttled"),
                                "arm_mhz": int(sh("vcgencmd", "measure_clock", "arm").split("=")[1]) // 10**6})
            time.sleep(1)

    th = threading.Thread(target=sample)
    th.start()
    res, tail = None, []
    for line in p.stdout:
        tail.append(line)
        if line.startswith("TIMED_START"):
            c0 = cpu_stat()
            timed.set()
        elif line.startswith("TIMED_END"):
            c1 = cpu_stat()
            timed.clear()
        elif line.startswith("RESULT "):
            res = json.loads(line[7:])
    p.wait()
    th.join()
    if res is None:
        sys.exit(f"{name} failed:\n" + "".join(tail[-30:]))
    res.update(model=name, start_temp_c=start_temp, cooldown_s=waited, background_cpu_pct=background, samples=samples,
               system_cpu_pct=100 * (1 - (c1[1] - c0[1]) / (c1[0] - c0[0])))
    res["other_cpu_pct"] = res["system_cpu_pct"] - res["proc_cpu_pct"] / 4
    res["clean"] = res["other_cpu_pct"] < MAX_OTHER_PCT
    return res


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", required=True, type=Path)
    ap.add_argument("--seconds", type=float, default=20)
    ap.add_argument("--cool-to", type=float, default=60)
    ap.add_argument("--cool-max", type=float, default=20)
    a = ap.parse_args()
    inputs = a.out / "inputs"
    inputs.mkdir(parents=True)          # refuses to overwrite an earlier result
    for n, src in FRAMES.items():
        (inputs / n).write_bytes(src.read_bytes())
    everything, runs = [], []
    queue = ["trash_dataset", "taco", "taco", "trash_dataset"]
    while queue and len(everything) < 7:
        name = queue.pop(0)
        r = run(name, MODELS[name], inputs, a.seconds, a.cool_to, a.cool_max)
        everything.append(r)
        if r["clean"]:
            runs.append(r)
        else:
            queue.append(name)
        s = summarize_latency(r["total_ms"])
        print(f"{name}: {s['mean_ms']:.1f} ms mean, p95 {s['p95_ms']:.1f}, start {r['start_temp_c']} C, "
              f"other CPU {r['other_cpu_pct']:.1f}% {'ok' if r['clean'] else 'CONTAMINATED, repeating'}", flush=True)
    (a.out / "raw.json").write_text(json.dumps(everything))
    if queue:
        sys.exit("machine too busy: not enough clean runs; no summary written")
    summary = {}
    for name, path in MODELS.items():
        rs = [r for r in runs if r["model"] == name]
        temps = [s["temp_c"] for r in rs for s in r["samples"]]
        summary[name] = {
            "end_to_end": summarize_latency([x for r in rs for x in r["total_ms"]]),
            "inference_only": summarize_latency([x for r in rs for x in r["infer_ms"]]),
            "per_run_mean_ms": [float(np.mean(r["total_ms"])) for r in rs],
            "per_run_p95_ms": [float(np.percentile(r["total_ms"], 95)) for r in rs],
            "process_cpu_pct_of_one_core": [r["proc_cpu_pct"] for r in rs],
            "system_cpu_pct_of_all_cores": [r["system_cpu_pct"] for r in rs],
            "other_cpu_pct_during": [r["other_cpu_pct"] for r in rs],
            "rss_mean_mib": [r["rss_mean"] / 2**20 for r in rs], "rss_peak_mib": [r["rss_peak"] / 2**20 for r in rs],
            "start_temp_c": [r["start_temp_c"] for r in rs], "temp_mean_c": float(np.mean(temps)), "temp_max_c": max(temps),
            "throttle_flags": sorted({f for r in rs for s in r["samples"] for f in decode_throttled(s["throttled"])}),
            "arm_mhz_min": min(s["arm_mhz"] for r in rs for s in r["samples"]),
            "load_s": [r["load_s"] for r in rs],
            "model_bytes": sum((path / f).stat().st_size for f in ("model.ncnn.bin", "model.ncnn.param")),
            "weights_sha256": hashlib.sha256((path / "model.ncnn.bin").read_bytes()).hexdigest(),
            "input": rs[0]["input"], "backend": rs[0]["backend"], "threads": rs[0]["threads"],
            "detections_not_accuracy": rs[0]["detections_not_accuracy"]}
    if len({r["frames_sha256"] for r in runs}) != 1:
        sys.exit("inputs differed between runs")
    (a.out / "summary.json").write_text(json.dumps(summary, indent=1))
    print(json.dumps(summary, indent=1))


if __name__ == "__main__":
    main()
