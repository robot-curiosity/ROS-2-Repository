#!/usr/bin/env python3
"""Threads / FPS-limit / frame-policy sweep on recorded frames, one configuration at a time.

  bench_paced.py --out FILE.json --seconds 15 4:0 3:0 2:0 1:0 2:5:latest 4:0:queue ...   (threads:fps[:policy[:blocktime_ms]])

While each runs, a 50 Hz loop on the host records how late it wakes up: a stand-in for ROS 2 and
control processes. It is an ordinary-priority Python loop, so it is a pessimistic control loop.
"""
import argparse
import json
import multiprocessing as mp
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from bench_models import FRAMES, IMAGE, MODELS, ROOT, cpu_stat, sh, temp  # noqa: E402


def control_loop(stop, start, out):
    start.wait()
    late, t = [], time.monotonic()
    while not stop.is_set():
        t += 0.02
        time.sleep(max(0, t - time.monotonic()))
        x = sum(i * i for i in range(2000))  # noqa: F841  about 0.1 ms of work
        late.append(1000 * (time.monotonic() - t))
        if late[-1] > 20:
            t = time.monotonic()
    out.put(late)


def pct(v):
    return {k: round(float(f), 2) for k, f in (("mean", np.mean(v)), ("median", np.median(v)), ("p95", np.percentile(v, 95)),
                                               ("p99", np.percentile(v, 99)), ("max", np.max(v)))} if len(v) else None


def busy():
    """pid -> (cpu ticks, name), to name whatever contaminates a run."""
    out = {}
    for d in Path("/proc").glob("[0-9]*"):
        try:
            f = (d / "stat").read_text()
            v = f[f.rindex(")") + 2:].split()
            out[d.name] = (int(v[11]) + int(v[12]), f[f.index("(") + 1:f.rindex(")")])
        except (OSError, ValueError):
            pass
    return out


def run(threads, fps, policy, blocktime, seconds, inputs, model):
    t0, quiet = time.time(), 0
    while quiet < 3 and time.time() - t0 < 40:      # 3 consecutive quiet seconds
        a = cpu_stat()
        time.sleep(1)
        b = cpu_stat()
        quiet = quiet + 1 if 1 - (b[1] - a[1]) / (b[0] - a[0]) < 0.06 else 0
    cmd = ["docker", "run", "--rm", "--network", "none", "--cap-drop", "ALL", "--read-only", "--tmpfs", "/tmp", "--security-opt",
           "no-new-privileges", "--user", "1000:1000", "-e", "YOLO_CONFIG_DIR=/tmp", "-e", "HOME=/tmp", "-e",
           "PYTHONDONTWRITEBYTECODE=1", "-v", f"{model}:/models/m_ncnn_model:ro", "-v", f"{inputs}:/inputs:ro", "-v",
           f"{ROOT / 'vision'}:/app:ro", "-w", "/tmp", "--entrypoint", "/opt/vision-venv/bin/python", IMAGE, "/app/bench_paced.py",
           "/models/m_ncnn_model", "/inputs", str(seconds), str(threads), str(fps), policy, "640", str(blocktime)]
    ctx = mp.get_context("spawn")          # fork deadlocks once sampler threads have existed
    stop, start, out = ctx.Event(), ctx.Event(), ctx.Queue()
    ctl = ctx.Process(target=control_loop, args=(stop, start, out), daemon=True)
    ctl.start()
    p = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    samples = []

    def sample():
        while not stop.is_set():
            samples.append((round(time.time() - t1, 1), temp(), sh("vcgencmd", "get_throttled")))
            time.sleep(1)

    res, tail = None, []
    for line in p.stdout:
        tail.append(line)
        if line.startswith("TIMED_START"):
            t1, c0, b0 = time.time(), cpu_stat(), busy()
            start.set()
            th = threading.Thread(target=sample)
            th.start()
        elif line.startswith("TIMED_END"):
            c1, b1 = cpu_stat(), busy()
            stop.set()
        elif line.startswith("RESULT "):
            res = json.loads(line[7:])
    p.wait()
    if res is None:
        stop.set()
        sys.exit("failed:\n" + "".join(tail[-20:]))
    late = out.get(timeout=5)
    th.join()
    system = 100 * (1 - (c1[1] - c0[1]) / (c1[0] - c0[0]))
    temps = [s[1] for s in samples]
    row = {k: res[k] for k in ("threads", "fps_limit", "policy", "blocktime_ms", "achieved_fps", "produced", "processed", "backlog_end")}
    top = sorted(((v[0] - b0.get(k, (0,))[0], v[1]) for k, v in b1.items()), reverse=True)[:5]
    row["top_processes_pct_of_core"] = [(n, round(t / seconds, 1)) for t, n in top]
    row.update(seconds=seconds, infer_ms=pct(res["infer_ms"]), wait_ms=pct(res["wait_ms"]), age_ms=pct(res["age_ms"]),
               gap_ms=pct(res["gap_ms"]), age_last_ms=res["age_ms"][-1], system_cpu_pct=system,
               other_cpu_pct=system - res["proc_cpu_pct"] / 4, control_late_ms=pct(late),
               control_missed_pct=100 * float(np.mean(np.array(late) > 20)), temp_start=temps[0], temp_max=max(temps),
               temp_last_third=float(np.mean(temps[-max(1, len(temps) // 3):])), temps=temps,
               throttled=sorted({s[2] for s in samples} - {"throttled=0x0"}))
    return row


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", required=True, type=Path)
    ap.add_argument("--seconds", type=float, default=12)
    ap.add_argument("--model", default="trash_dataset", choices=MODELS)
    ap.add_argument("configs", nargs="+", help="threads:fps[:latest|queue]; fps 0 = unlimited")
    a = ap.parse_args()
    if a.out.exists():
        sys.exit(f"{a.out} exists; not overwriting")
    inputs = a.out.parent / "inputs"
    if not inputs.exists():
        inputs.mkdir(parents=True)
        for n, src in FRAMES.items():
            (inputs / n).write_bytes(src.read_bytes())
    rows = []
    for c in a.configs:
        t, f, *pol = c.split(":")
        for _ in range(3):
            r = run(int(t), float(f), pol[0] if pol else "latest", int(pol[1]) if len(pol) > 1 else 20, a.seconds, inputs, MODELS[a.model])
            r["clean"] = r["other_cpu_pct"] < 8.0
            if r["clean"]:
                break
            print(f"  {c}: other processes used {r['other_cpu_pct']:.0f}% CPU; repeating {r['top_processes_pct_of_core']}", flush=True)
        rows.append(r)
        print(f"{r['threads']}T limit {r['fps_limit']:g} {r['policy']:6s} spin {r['blocktime_ms']:2d} -> {r['achieved_fps']:5.2f} FPS | infer {r['infer_ms']['median']:.0f}/"
              f"{r['infer_ms']['p95']:.0f} | age {r['age_ms']['median']:.0f}/{r['age_ms']['p95']:.0f} max {r['age_ms']['max']:.0f} ms | "
              f"CPU {r['system_cpu_pct']:.0f}% (other {r['other_cpu_pct']:.1f}) | {r['temp_start']:.0f}->{r['temp_last_third']:.0f} C | "
              f"50 Hz late p99 {r['control_late_ms']['p99']:.1f} max {r['control_late_ms']['max']:.1f} ms, missed {r['control_missed_pct']:.1f}% {r['throttled']}{'' if r['clean'] else ' CONTAMINATED'}",
              flush=True)
    a.out.write_text(json.dumps(rows, indent=1))


if __name__ == "__main__":
    main()
