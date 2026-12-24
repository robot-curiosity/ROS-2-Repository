"""Runs the detector in a throwaway container (no network, no devices, read-only) and talks to it over a pipe."""
from __future__ import annotations

import json
import struct
import subprocess
import threading
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def container_command(model: str, threads: int, imgsz: int) -> list[str]:
    """Same isolation as scripts/in_vision_container.sh, plus -i for the pipe and CPU and memory limits."""
    return ["docker", "run", "-i", "--rm", "--network", "none", "--cap-drop", "ALL", "--read-only", "--tmpfs", "/tmp",
            "--security-opt", "no-new-privileges", "--user", "1000:1000", "--cpus", str(threads), "--memory", "1500m",
            "-e", "HOME=/tmp", "-e", "YOLO_CONFIG_DIR=/tmp", "-e", "PYTHONDONTWRITEBYTECODE=1",
            "-e", f"OMP_NUM_THREADS={threads}", "-v", f"{ROOT}:/app:ro", "-v", f"{model}:/models/m_ncnn_model:ro",
            "-w", "/tmp", "--entrypoint", "/opt/vision-venv/bin/python", "cleaning-robot-ros2:latest",
            "/app/vision/infer_worker.py", "/models/m_ncnn_model", str(imgsz)]


class Worker:
    """infer(jpeg) -> {"infer_ms", "detections"}. Starts on first use; close() ends the container."""

    def __init__(self, command: list[str]):
        self.command, self.proc, self.lock, self.state = command, None, threading.Lock(), "not started"

    def infer(self, jpeg: bytes, masks: bool) -> dict:
        with self.lock:
            try:
                if self.proc is None:
                    self.state = "starting"
                    self.proc = subprocess.Popen(self.command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                                 stderr=subprocess.DEVNULL)
                self.proc.stdin.write(struct.pack(">BI", masks, len(jpeg)) + jpeg)
                self.proc.stdin.flush()
                line = self.proc.stdout.readline()
                if not line:
                    raise OSError("the detector process ended")
                out = json.loads(line)
            except (OSError, ValueError) as e:
                self._stop()
                self.state = f"failed: {e}"
                raise RuntimeError(self.state) from e
            self.state = "running"
            return out

    def _stop(self):
        p, self.proc = self.proc, None
        if p:
            for s in (p.stdin, p.stdout):
                try:
                    s.close()               # the worker exits when its input closes
                except OSError:
                    pass
            try:
                p.wait(8)
            except subprocess.TimeoutExpired:
                p.terminate()

    def close(self):
        with self.lock:
            self._stop()
            self.state = "stopped"
