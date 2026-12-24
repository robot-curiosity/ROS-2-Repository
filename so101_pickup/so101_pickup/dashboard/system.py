"""CPU, memory, temperature, disk and throttling, read from /proc, /sys and vcgencmd."""
from __future__ import annotations

import shutil
import subprocess
import threading
import time
from pathlib import Path

THROTTLE_BITS = {0: "undervoltage", 1: "frequency capped", 2: "throttled", 3: "soft temperature limit"}


def decode_throttled(text: str) -> dict | None:
    """'throttled=0x80000' -> what is happening now and what has happened since boot."""
    try:
        v = int(text.strip().split("=")[1], 16)
    except (IndexError, ValueError):
        return None
    return {"raw": hex(v), "now": [n for b, n in THROTTLE_BITS.items() if v >> b & 1],
            "since_boot": [n for b, n in THROTTLE_BITS.items() if v >> (b + 16) & 1]}


def parse_meminfo(text: str) -> dict:
    kb = {k: int(v.split()[0]) for k, v in (ln.split(":", 1) for ln in text.splitlines() if ":" in ln)}
    total, avail = kb["MemTotal"] // 1024, kb["MemAvailable"] // 1024
    return {"total_mb": total, "used_mb": total - avail, "percent": round(100 * (total - avail) / total, 1)}


def cpu_times(text: str) -> tuple[int, int]:
    """(busy, total) jiffies from the first line of /proc/stat."""
    v = [int(x) for x in text.split("\n", 1)[0].split()[1:9]]
    return sum(v) - v[3] - v[4], sum(v)


class SystemStats(threading.Thread):
    def __init__(self, disk_path: Path, period_s: float = 1.0):
        super().__init__(daemon=True)
        self.disk_path, self.period_s, self.latest, self._prev = disk_path, period_s, {}, None

    def sample(self) -> dict:
        s = {}
        try:
            now = cpu_times(Path("/proc/stat").read_text())
            if self._prev and now[1] > self._prev[1]:
                s["cpu_percent"] = round(100 * (now[0] - self._prev[0]) / (now[1] - self._prev[1]), 1)
            self._prev = now
            s["ram"] = parse_meminfo(Path("/proc/meminfo").read_text())
            s["temp_c"] = round(int(Path("/sys/class/thermal/thermal_zone0/temp").read_text()) / 1000, 1)
        except (OSError, ValueError, KeyError):
            pass
        d = shutil.disk_usage(self.disk_path)
        s["disk"] = {"free_gb": round(d.free / 1e9, 2), "total_gb": round(d.total / 1e9, 1),
                     "percent": round(100 * d.used / d.total, 1)}
        try:
            r = subprocess.run(["vcgencmd", "get_throttled"], capture_output=True, text=True, timeout=2)
            s["throttled"] = decode_throttled(r.stdout)
        except (OSError, subprocess.TimeoutExpired):
            s["throttled"] = None
        return s

    def run(self):
        while True:
            self.latest = self.sample()
            time.sleep(self.period_s)
