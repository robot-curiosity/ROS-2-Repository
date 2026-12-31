"""Mock receiver for curiosity.cube.v1 on loopback HTTP. It moves nothing and simulates no arm.

The contract defines no transport; this one exists only for our tests.
  GET  /clock    -> {"monotonic_s": ...}       receiver clock, for measure_clock()
  POST /request  -> response in the contract's format. An admitted request gets
                    status "unverified", source "mock": never "success". IK is NOT checked.
"""
from __future__ import annotations

import json
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from .cube_v1 import ClockMap, admission_problem


def make_server(port: int, calibration_id: str) -> ThreadingHTTPServer:
    seen, lock = set(), threading.Lock()

    def answer(raw: bytes) -> dict:
        now = time.monotonic()
        try:
            m = json.loads(raw)
        except ValueError:
            m = None
        why = admission_problem(m, now, calibration_id)
        rid = m.get("request_id") if isinstance(m, dict) else None
        if why is None:
            with lock:
                if rid in seen:
                    why = "duplicate"
                seen.add(rid)
        return {"request_id": rid, "status": "rejected" if why else "unverified", "source": "validator" if why else "mock",
                "elapsed_s": None, "reason": why or "accepted_no_motion"}

    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, code, obj):
            body = json.dumps(obj).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            self._send(200, {"monotonic_s": time.monotonic()}) if self.path == "/clock" else self._send(404, {})

        def do_POST(self):
            n = int(self.headers.get("Content-Length", 0))
            if self.path != "/request" or not 0 < n < 65536:
                return self._send(404, {})
            self._send(200, answer(self.rfile.read(n)))

    return ThreadingHTTPServer(("127.0.0.1", port), H)


def _call(req, timeout):
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read())


def send(url: str, message: dict, timeout: float = 2.0) -> dict:
    return _call(urllib.request.Request(url + "/request", data=json.dumps(message, allow_nan=False).encode()), timeout)


def measure_clock(url: str, samples: int = 8, timeout: float = 2.0) -> ClockMap:
    """Offset from the fastest round trip; the true offset lies within half that round trip."""
    best = None
    for _ in range(samples):
        t0 = time.monotonic()
        remote = _call(url + "/clock", timeout)["monotonic_s"]
        t1 = time.monotonic()
        if best is None or t1 - t0 < best[0]:
            best = (t1 - t0, remote - (t0 + t1) / 2)
    return ClockMap(best[1], best[0] / 2)
