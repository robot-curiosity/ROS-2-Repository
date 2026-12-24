"""Local web server. It listens on 127.0.0.1 only, on purpose: reach it through SSH port forwarding.

It can look, save pictures and change picture size, rate and overlays. It has no arm, drive or servo functions.
"""
from __future__ import annotations

import json
import re
import socket
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

from .core import Dashboard, rows, to_csv

STATIC = Path(__file__).parent / "static"
PAGES = {"/": ("index.html", "text/html; charset=utf-8"), "/app.js": ("app.js", "text/javascript; charset=utf-8"),
         "/style.css": ("style.css", "text/css; charset=utf-8")}
TYPES = {".jpg": "image/jpeg", ".json": "application/json", ".csv": "text/csv; charset=utf-8"}
SIZES = [(640, 360), (640, 480), (960, 540), (1280, 720), (1920, 1080), (2304, 1296)]
RATES = [2, 5, 10, 15, 30]
LOCAL = ("localhost", "127.0.0.1", "[::1]")


def host_ok(value: str | None) -> bool:
    """Only local names: a web site cannot reach this server by pointing its own name at 127.0.0.1."""
    return re.sub(r":\d+$", "", (value or "").strip().lower()) in LOCAL


def make_handler(app: Dashboard):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *a):
            pass

        def reply(self, code, body, ctype="application/json", **headers):
            if not isinstance(body, bytes):
                body = json.dumps(body).encode()
            self.send_response(code)
            for k, v in {"Content-Type": ctype, "Content-Length": len(body), "Cache-Control": "no-store",
                         "X-Content-Type-Options": "nosniff", "Referrer-Policy": "no-referrer",
                         "Cross-Origin-Resource-Policy": "same-origin",
                         "Content-Security-Policy": "default-src 'self'; img-src 'self' blob:; frame-ancestors 'none'",
                         **{k.replace("_", "-"): v for k, v in headers.items()}}.items():
                self.send_header(k, str(v))
            self.end_headers()
            self.wfile.write(body)

        def guarded(self, fn):
            try:
                if not host_ok(self.headers.get("Host")):
                    return self.reply(403, {"error": "open this page as http://localhost"})
                fn()
            except (BrokenPipeError, ConnectionResetError, socket.timeout):
                self.close_connection = True
            except KeyError as e:
                self.reply(404, {"error": f"unknown camera {e}"})
            except (ValueError, TypeError) as e:
                self.reply(400, {"error": str(e)})

        def do_GET(self):
            self.guarded(self.get)

        def do_POST(self):
            self.guarded(self.post)

        def get(self):
            u = urlsplit(self.path)
            q = {k: v[0] for k, v in parse_qs(u.query).items()}
            cam = lambda: app.channels[q.get("cam") or next(iter(app.channels))]  # noqa: E731
            if u.path in PAGES:
                name, ctype = PAGES[u.path]
                return self.reply(200, (STATIC / name).read_bytes(), ctype)
            if u.path == "/api/frame":
                f, fid = cam().next_frame(int(q.get("after", 0)))
                if f is None:
                    return self.reply(204, b"")
                return self.reply(200, f.jpeg, "image/jpeg", X_Frame_Id=fid)
            if u.path == "/api/state":
                return self.reply(200, {**app.state(), "sizes": SIZES, "rates": RATES})
            if u.path == "/api/locate":
                c = cam()
                if c.frame is None:
                    raise ValueError("no picture yet")
                return self.reply(200, c.calibration.locate(float(q["u"]), float(q["v"]), c.frame.width, c.frame.height))
            if u.path == "/api/history":
                return self.reply(200, app.recent(cam().name))
            if u.path == "/api/history.csv":
                return self.reply(200, to_csv(x for c, r in list(app.history) for x in rows(c, r)).encode(), TYPES[".csv"],
                                  Content_Disposition='attachment; filename="detections.csv"')
            if u.path == "/api/files":
                return self.reply(200, app.store.listing())
            if u.path.startswith("/files/"):
                p = app.store.file(u.path[7:])
                if p:
                    return self.reply(200, p.read_bytes(), TYPES[p.suffix])
            self.reply(404, {"error": "not found"})

        def post(self):
            n = int(self.headers.get("Content-Length") or 0)
            if not 0 <= n <= 4096:
                self.close_connection = True
                return self.reply(413, {"error": "too large"})
            raw = self.rfile.read(n)
            origin = self.headers.get("Origin")
            if self.headers.get("Content-Type", "").split(";")[0] != "application/json" or \
                    (origin and urlsplit(origin).netloc != self.headers.get("Host")):
                return self.reply(403, {"error": "only this page may do that"})
            b = json.loads(raw or b"{}")
            if not isinstance(b, dict):
                raise ValueError("expected an object")
            c = app.channels[b.get("cam") or next(iter(app.channels))]
            if self.path == "/api/snapshot":
                return self.reply(200, app.store.snapshot(c, str(b.get("note", ""))))
            if self.path == "/api/record":
                return self.reply(200, app.store.record(c, float(b.get("seconds", 10)), str(b.get("note", ""))))
            if self.path == "/api/record/stop":
                if app.store.active:
                    app.store.active["until"] = 0
                return self.reply(200, {"ok": True})
            if self.path == "/api/filter":
                return self.reply(200, app.set_filter(c, b))
            if self.path == "/api/filter/save":
                return self.reply(200, app.save_filter(c))
            if self.path == "/api/sample":
                if not app.dataset_root:
                    raise ValueError("no dataset folder configured")
                return self.reply(200, app.store.sample(c, str(b.get("tag", "")), app.dataset_root, str(b.get("note", ""))))
            if self.path == "/api/view":
                size, fps = b.get("size"), b.get("fps")
                if size is not None and tuple(size) not in SIZES or fps is not None and fps not in RATES:
                    raise ValueError("unsupported size or rate")
                if size or fps:
                    if app.store.active:
                        raise ValueError("not while an experiment is being recorded")
                    if not hasattr(c.source, "size"):
                        raise ValueError("this source has a fixed size and rate")
                    c.reconfigure(size, fps)
                for k, attr in (("detect", "detect_on"), ("masks", "masks_on")):
                    if isinstance(b.get(k), bool):
                        setattr(c, attr, b[k])
                return self.reply(200, {"ok": True})
            self.reply(404, {"error": "not found"})

    return Handler


def serve(app: Dashboard, port: int) -> ThreadingHTTPServer:
    class Server(ThreadingHTTPServer):
        daemon_threads = True

    return Server(("127.0.0.1", port), make_handler(app))
