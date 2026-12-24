"""Where frames come from: the camera, a running detector service, recorded images or a drawn scene.

A source has open(), read() -> Frame (blocks until the next one), close() and info(). It raises SourceError with a
message for the page. The camera is never taken from another process: opening simply fails while one holds it.
"""
from __future__ import annotations

import json
import os
import subprocess
import time
import urllib.request
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

SENSOR = (4608, 2592)                       # IMX708 full pixel array
FULL_VIEW_MODE = (2304, 1296)               # the 1536x864 mode shows only the centre two thirds
FOV_TAN = (0.6494, 0.3739)                  # tan of half the published 66 x 41 degrees (standard lens, not measured)


class SourceError(Exception):
    pass


@dataclass
class Frame:
    jpeg: bytes
    width: int
    height: int
    captured: float                         # time.monotonic() of the exposure, or of arrival
    detections: list | None = None          # only from sources that already know them
    meta: dict = field(default_factory=dict)


def encode(img: np.ndarray, order: str = "BGR", quality: int = 80) -> bytes:
    try:
        import simplejpeg
        return simplejpeg.encode_jpeg(np.ascontiguousarray(img), quality=quality, colorspace=order)
    except ImportError:
        import io

        from PIL import Image
        b = io.BytesIO()
        Image.fromarray(img[..., ::-1] if order == "BGR" else img).save(b, "JPEG", quality=quality)
        return b.getvalue()


def jpeg_size(data: bytes) -> tuple[int, int]:
    """(width, height) from the JPEG header."""
    i = 2
    while i + 9 < len(data):
        if data[i] != 0xFF:
            break
        marker, n = data[i + 1], int.from_bytes(data[i + 2:i + 4], "big")
        if 0xC0 <= marker <= 0xCF and marker not in (0xC4, 0xC8, 0xCC):
            return int.from_bytes(data[i + 7:i + 9], "big"), int.from_bytes(data[i + 5:i + 7], "big")
        i += 2 + n
    raise SourceError("not a readable JPEG")


def crop_info(crop, output) -> dict:
    """What part of the sensor the picture shows. crop: (x, y, w, h) in full-sensor pixels."""
    x, y, w, h = crop
    deg = [round(2 * np.degrees(np.arctan(t * a / b)), 1) for t, a, b in zip(FOV_TAN, (w, h), SENSOR)]
    full = w >= 0.99 * SENSOR[0] and h >= 0.99 * SENSOR[1]
    return {"sensor_crop": [int(v) for v in crop], "sensor_percent": round(100 * w * h / (SENSOR[0] * SENSOR[1])),
            "view_deg": {"horizontal": float(deg[0]), "vertical": float(deg[1])}, "full_view": bool(full),
            "output": list(output)}


class _Paced:
    """Shared pacing for sources that make their own frames."""
    fps = 10.0
    _next = 0.0

    def _wait(self):
        now = time.monotonic()
        if self._next > now:
            time.sleep(self._next - now)
        self._next = max(self._next + 1 / self.fps, time.monotonic())


class SyntheticSource(_Paced):
    kind = "synthetic"

    def __init__(self, size=(1280, 720), fps=10.0):
        self.size, self.fps, self.n = tuple(size), fps, 0

    def open(self):
        w, h = self.size
        y, x = np.mgrid[:h, :w]
        self.bg = np.stack([60 + 40 * y // h, 62 + 40 * y // h, 66 + 40 * x // w], 2).astype(np.uint8)
        step = max(40, w // 16)
        self.bg[::step], self.bg[:, ::step] = 110, 110

    def read(self) -> Frame:
        self._wait()
        self.n += 1
        w, h = self.size
        cx, cy, r = w * (.5 + .3 * np.sin(self.n / 40)), h * (.5 + .25 * np.sin(self.n / 27)), h * .07
        img = self.bg.copy()
        x1, y1, x2, y2 = (int(v) for v in (cx - 1.4 * r, cy - r, cx + 1.4 * r, cy + r))
        img[y1:y2, x1:x2] = (60, 130, 235)
        det = {"x1": x1, "y1": y1, "x2": x2, "y2": y2, "conf": round(.8 + .15 * float(np.sin(self.n / 9)), 3), "cls": 0,
               "mask": [[x1, y1], [x2, y1], [x2, y2], [x1, y2]]}
        return Frame(encode(img), w, h, time.monotonic(), [det], {"note": "drawn scene, not a camera"})

    def close(self):
        pass

    def info(self):
        return {"kind": self.kind, "detail": "drawn test scene with made-up detections"}


class FolderSource(_Paced):
    """Loops over the .jpg files of a folder, for example a recorded experiment."""
    kind = "recording"

    def __init__(self, path, fps=10.0):
        self.path, self.fps, self.i = Path(path).expanduser(), fps, 0

    def open(self):
        root = self.path / "frames" if (self.path / "frames").is_dir() else self.path
        self.files = sorted(root.glob("*.jpg"))
        if not self.files:
            raise SourceError(f"no .jpg files in {self.path}")

    def read(self) -> Frame:
        self._wait()
        f = self.files[self.i % len(self.files)]
        self.i += 1
        data = f.read_bytes()
        return Frame(data, *jpeg_size(data), time.monotonic(), None, {"file": f.name})

    def close(self):
        pass

    def info(self):
        return {"kind": self.kind, "detail": str(self.path)}


class CameraSource:
    kind = "camera"

    def __init__(self, index=0, size=(1280, 720), fps=15.0, lens=None):
        self.index, self.size, self.fps, self.cam = index, tuple(size), fps, None
        self.lens = float(os.environ.get("LENS_POSITION", "2.5")) if lens is None else lens

    def open(self):
        other = camera_user()
        if other:
            raise SourceError(f"camera is in use by {other}; not interrupting it")
        try:
            os.environ.setdefault("LIBCAMERA_LOG_LEVELS", "*:ERROR")
            from picamera2 import Picamera2
        except ImportError as e:
            raise SourceError(f"picamera2 is not available ({e}); run with /usr/bin/python3") from e
        try:
            if self.index >= len(Picamera2.global_camera_info()):
                raise SourceError(f"camera {self.index} is not connected")
            self.cam = Picamera2(self.index)
            us = int(1e6 / self.fps)
            self.cam.configure(self.cam.create_video_configuration(
                main={"size": self.size, "format": "RGB888"}, raw={"size": FULL_VIEW_MODE}, buffer_count=4,
                controls={"FrameDurationLimits": (us, us)}))
            if "AfMode" in self.cam.camera_controls:
                self.cam.set_controls({"AfMode": 0, "LensPosition": self.lens})
            self.cam.start()
        except SourceError:
            raise
        except Exception as e:  # noqa: BLE001  libcamera raises plain RuntimeErrors
            self.close()
            raise SourceError(f"cannot open the camera: {e}") from e

    def read(self) -> Frame:
        try:
            img, md = self._capture()
        except Exception as e:  # noqa: BLE001
            raise SourceError(f"camera stopped: {e or type(e).__name__}") from e
        lag = time.clock_gettime(time.CLOCK_BOOTTIME) - md["SensorTimestamp"] / 1e9 if "SensorTimestamp" in md else 0
        meta = {"exposure_ms": round(md.get("ExposureTime", 0) / 1000, 2), "gain": round(md.get("AnalogueGain", 0), 2),
                "lens_position": round(md.get("LensPosition", self.lens), 2)}
        if "ScalerCrop" in md:
            meta["crop"] = crop_info(md["ScalerCrop"], self.size)
        t = time.monotonic() - max(0.0, lag)
        return Frame(encode(img), img.shape[1], img.shape[0], t, None, meta)

    def _capture(self):
        job = self.cam.capture_request(wait=False)
        req = self.cam.wait(job, timeout=3)
        try:
            return req.make_array("main"), req.get_metadata()
        finally:
            req.release()

    def close(self):
        if self.cam is not None:
            try:
                self.cam.stop()
            finally:
                self.cam.close()
                self.cam = None

    def info(self):
        return {"kind": self.kind, "detail": f"camera {self.index}", "focus_dioptres": self.lens}


class DetectorSource:
    """Watches vision/detector_service.py instead of the camera. Its pictures already have boxes drawn in."""
    kind = "detector service"

    def __init__(self, url="http://127.0.0.1:8090"):
        self.url, self.stream = url, None

    def open(self):
        try:
            self.stream = urllib.request.urlopen(self.url + "/stream.mjpg", timeout=5)
        except OSError as e:
            raise SourceError(f"detector service is not answering: {e}") from e

    def read(self) -> Frame:
        try:
            n = 0
            for _ in range(20):
                ln = self.stream.readline()
                if ln.lower().startswith(b"content-length:"):
                    n = int(ln.split(b":")[1])
                elif ln == b"\r\n" and n:
                    break
            data = self.stream.read(n)
            if not n or len(data) != n:
                raise SourceError("detector stream ended")
            with urllib.request.urlopen(self.url + "/target", timeout=2) as r:
                st = json.load(r)
        except (OSError, ValueError) as e:
            raise SourceError(f"detector service: {e}") from e
        age = max(0.0, st["served_at"] - st["frame_time"]) if st.get("frame_time") else 0.0
        return Frame(data, *jpeg_size(data), time.monotonic() - age, st.get("detections", []),
                     {"annotated": True, "infer_ms": st.get("infer_ms"), "note": "boxes are already drawn into this picture"})

    def close(self):
        if self.stream:
            self.stream.close()

    def info(self):
        return {"kind": self.kind, "detail": self.url}


class AutoSource:
    """The camera if it is free, otherwise a running detector service. Decided every time it opens."""
    kind = "auto"

    def __init__(self, index=0, size=(1280, 720), fps=15.0, detector_url="http://127.0.0.1:8090"):
        self.size, self.fps = tuple(size), fps
        self.index, self.url, self.src = index, detector_url, None

    def open(self):
        user = camera_user()
        src = DetectorSource(self.url) if user else CameraSource(self.index, self.size, self.fps)
        try:
            src.open()
        except SourceError as e:
            raise SourceError(f"camera is in use by {user}, and the {e}" if user else str(e)) from e
        self.src = src

    def read(self):
        return self.src.read()

    def close(self):
        if self.src:
            self.src.close()
            self.src = None

    def info(self):
        return self.src.info() if self.src else {"kind": self.kind, "detail": "not open"}


def camera_user() -> str | None:
    """Name of an rpicam process using the camera, if any."""
    r = subprocess.run(["pgrep", "-l", "rpicam-"], capture_output=True, text=True)
    return r.stdout.split("\n")[0].split(" ", 1)[-1] if r.returncode == 0 else None


def make(spec: str, size, fps):
    """auto | camera[:N] | synthetic | detector[:URL] | folder:PATH"""
    kind, _, arg = spec.partition(":")
    if kind == "auto":
        return AutoSource(0, size, fps)
    if kind == "camera":
        return CameraSource(int(arg or 0), size, fps)
    if kind == "synthetic":
        return SyntheticSource(size, fps)
    if kind == "detector":
        return DetectorSource(arg or "http://127.0.0.1:8090")
    if kind == "folder" and arg:
        return FolderSource(arg, fps)
    raise ValueError(f"unknown source {spec!r}; use auto, camera:N, synthetic, detector or folder:PATH")
