"""Camera -> arm mapping from the AprilTag sheet (docs/tag_sheet.pdf), numpy only.

The sheet lies under the front of the arm base, so every tag has a known place in the arm base frame. One look at it gives
the camera's pose; the lens is estimated from the same look, because the zoom of the 640x480 stream is not known. The tags
lie ON the table, while the detector reports the middle of an item ABOVE it. The mapping is therefore made for the height
of that middle. Leaving that out puts a 6 cm ball about 17 mm off with the camera 60 degrees down.

It cannot notice a sheet printed at the wrong size, or a base that is not on its outline (surface.py measures that).
"""
from __future__ import annotations

import time

import numpy as np

from .camera_calib import CameraCalibration, apply_homography, fit_homography
from .surface import PAN_AXIS_X, TABLE_Z, Surface

TAG_M = 0.030
# id -> centre, (cm forward of the pan axis, cm left). Between the 9 spots of aim_session.py.
TAGS = dict(enumerate([(10, 8.5), (10, 4.5), (10, 0), (10, -4.5), (10, -8.5), (14, 4.5), (14, -4.5), (16.5, 8.5), (16.5, 0),
                       (16.5, -8.5), (19, 4.5), (19, -4.5), (21.5, 8.5), (21.5, 0), (21.5, -8.5), (24, 4.5), (24, -4.5)]))
MIN_TAGS, MIN_FRAMES = 7, 3
MAX_CORNER_PX = 2.0             # a tag with a corner further off than this is dropped
MAX_JITTER_PX = 1.0             # more movement than this between frames: camera or sheet is not still
MAX_RMS_M, MAX_ERR_M = 0.003, 0.006
NOTE = "from AprilTags"         # marks a mapping made here; aim_session.py then looks again before every pickup


class TagError(Exception):
    pass


def corners_m(tag: int) -> np.ndarray:
    """Corners on the table in the arm base frame, in OpenCV's order (far left, far right, near right, near left)."""
    f, left = TAGS[tag]
    h = TAG_M / 2
    return np.array([f / 100 + PAN_AXIS_X, left / 100]) + np.array([[h, h], [h, -h], [-h, -h], [-h, h]])


def combine(frames: list[dict]) -> dict[int, np.ndarray]:
    """Median corners over several frames. Tags not on the sheet or seen in few frames are left out."""
    seen: dict[int, list] = {}
    for fr in frames:
        for i, c in fr.items():
            if int(i) in TAGS:
                seen.setdefault(int(i), []).append(np.asarray(c, float).reshape(4, 2))
    out, jitter = {}, []
    for i, cs in seen.items():
        if len(cs) >= MIN_FRAMES:
            out[i] = np.median(cs, axis=0)
            jitter.append(np.median(np.abs(np.array(cs) - out[i]).max(axis=(1, 2))))
    if out and np.median(jitter) > MAX_JITTER_PX:
        raise TagError(f"the picture is moving ({np.median(jitter):.1f} px). Is the camera fixed?")
    return out


def _rot(r):
    a = np.linalg.norm(r)
    if a < 1e-12:
        return np.eye(3)
    x, y, z = r / a
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(a) * k + (1 - np.cos(a)) * k @ k


class Camera:
    """R0 and p = (turn x3, shift x3, log focal length, k1); the optical axis is taken as the middle of the picture."""

    def __init__(self, R0, p, size):
        self.R0, self.p, self.centre = R0, np.asarray(p, float), np.array(size) / 2 - 0.5

    def project(self, xy, z) -> np.ndarray:
        xy = np.asarray(xy, float).reshape(-1, 2)
        c = np.c_[xy, np.full(len(xy), z - TABLE_Z)] @ (_rot(self.p[:3]) @ self.R0).T + self.p[3:6]
        n = c[:, :2] / c[:, 2:]
        return np.exp(self.p[6]) * n * (1 + self.p[7] * np.sum(n * n, axis=1, keepdims=True)) + self.centre

    def describe(self) -> dict:
        R = _rot(self.p[:3]) @ self.R0
        C = -R.T @ self.p[3:6]
        return {"forward_cm": float((C[0] - PAN_AXIS_X) * 100), "left_cm": float(C[1] * 100), "up_cm": float(C[2] * 100),
                "down_deg": float(np.degrees(np.arcsin(-R[2, 2]))), "focal_px": float(np.exp(self.p[6])), "k1": float(self.p[7])}


def _start(px, xy, f, size):
    H = np.linalg.inv(fit_homography(px, xy))               # table -> pixel
    c = np.array(size) / 2 - 0.5
    B = np.linalg.inv(np.array([[f, 0, c[0]], [0, f, c[1]], [0, 0, 1]])) @ H
    B /= (np.linalg.norm(B[:, 0]) + np.linalg.norm(B[:, 1])) / 2
    if B[2] @ np.append(xy.mean(0), 1) < 0:                 # the sheet is in front of the camera
        B = -B
    u, _, vt = np.linalg.svd(np.c_[B[:, 0], B[:, 1], np.cross(B[:, 0], B[:, 1])])
    return Camera(u @ np.diag([1, 1, np.linalg.det(u @ vt)]) @ vt, np.r_[0, 0, 0, B[:, 2], np.log(f), 0], size)


def _solve(tags: dict, size) -> Camera:
    """Least squares on the corners. Weak expectations keep focal length and distortion sane when the view hardly shows them."""
    px = np.concatenate([tags[i] for i in tags])
    xy = np.concatenate([corners_m(i) for i in tags])
    prior, weight = np.array([np.log(1.2 * size[0]), 0.0]), np.array([1 / 0.4, 1 / 0.1])

    def residual(cam):
        r = np.r_[(cam.project(xy, TABLE_Z) - px).ravel(), (cam.p[6:] - prior) * weight]
        return np.where(np.isfinite(r), r, 1e6)

    best = None
    for f in (1.0 * size[0], 1.5 * size[0]):                # the two zooms this camera can have at 640x480
        cam, lam = _start(px, xy, f, size), 1e-3
        r = residual(cam)
        for _ in range(60):
            J = np.empty((len(r), 8))
            for k in range(8):
                d = np.zeros(8)
                d[k] = 1e-6
                J[:, k] = (residual(Camera(cam.R0, cam.p + d, size)) - r) / 1e-6
            A = J.T @ J
            step = np.linalg.solve(A + lam * np.diag(np.diag(A) + 1e-9), -J.T @ r)
            new = Camera(cam.R0, cam.p + step, size)
            rn = residual(new)
            if rn @ rn < r @ r:
                done = r @ r - rn @ rn < 1e-9 * (r @ r)
                cam, r, lam = new, rn, lam / 5
                if done:
                    break
            else:
                lam *= 5
                if lam > 1e8:
                    break
        if best is None or r @ r < best[0]:
            best = (r @ r, cam)
    return best[1]


def _enough(tags) -> str:
    f = [TAGS[i][0] for i in tags]
    left = [TAGS[i][1] for i in tags]
    if len(tags) < MIN_TAGS:
        return f"only {len(tags)} usable tags, need {MIN_TAGS}"
    if max(f) - min(f) < 7 or max(left) - min(left) < 9:
        return "the tags it can use are all in one part of the sheet"
    return ""


def fit_camera(tags: dict, size) -> tuple[Camera, dict, list]:
    """Returns the camera, the tags used and the tags dropped as wrong (half covered, or a box drawn over them)."""
    tags, dropped = dict(tags), []
    while True:
        why = _enough(tags)
        if why:
            raise TagError(why + (f" (did not fit: {dropped})" if dropped else ""))
        cam = _solve(tags, size)
        off = {i: np.linalg.norm(cam.project(corners_m(i), TABLE_Z) - c, axis=1).max() for i, c in tags.items()}
        if max(off.values()) <= MAX_CORNER_PX:
            return cam, tags, dropped
        # One bad tag drags the others along, so drop the one whose removal helps most.
        suspects = sorted(off, key=off.get)[-4:]

        def left_over(i):
            rest = {k: v for k, v in tags.items() if k != i}
            c = _solve(rest, size)
            return sum(np.sum((c.project(corners_m(k), TABLE_Z) - v) ** 2) for k, v in rest.items())
        bad = min(suspects, key=left_over)
        dropped.append(bad)
        del tags[bad]


def mapping(cam: Camera, z: float) -> np.ndarray:
    """Pixel -> (x, y) for points at height z, over the area the arm works in."""
    grid = np.array([[f / 100 + PAN_AXIS_X, left / 100] for f in np.linspace(10, 26, 9) for left in np.linspace(-11, 11, 9)])
    return fit_homography(cam.project(grid, z), grid)


def calibrate(tags: dict, size, plane_z_m: float, item_height_m: float, surface: Surface = Surface()) -> tuple[CameraCalibration, dict]:
    """`plane_z_m`: height handed to the arm. `item_height_m`: height of the item the detector looks at.
    The camera is worked out relative to the sheet; `surface` then says where the sheet is from the arm."""
    cam, used, dropped = fit_camera(tags, size)
    err = []
    ids = sorted(used)
    for k in range(3):                                      # every tag is judged by a fit that did not use it
        rest = {i: used[i] for n, i in enumerate(ids) if n % 3 != k}
        H = mapping(_solve(rest, size), TABLE_Z)
        for i in ids[k::3]:
            err += [np.hypot(*np.subtract(apply_homography(H, *p), m)) for p, m in zip(used[i], corners_m(i))]
    rms, worst = float(np.sqrt(np.mean(np.square(err)))), float(max(err))
    ok = rms <= MAX_RMS_M and worst <= MAX_ERR_M
    notes = [NOTE] + ([] if ok else [f"left-out tags are {rms * 1000:.1f} mm off (worst {worst * 1000:.1f})"])
    cal = CameraCalibration((surface.matrix() @ mapping(cam, TABLE_Z + item_height_m / 2)).tolist(), plane_z_m, [], [], rms, rms, worst, ok,
                            MAX_RMS_M, time.strftime("%Y-%m-%dT%H:%M:%S%z"), notes)
    return surface.tag(cal), {**cam.describe(), "used": ids, "dropped": dropped}


def item_note(item_cm: float) -> str:
    return f"item {item_cm:g} cm high"


def item_cm_of(cal) -> float | None:
    """The item height a mapping was made for, if it says so."""
    return next((float(n.split()[1]) for n in cal.notes if n.startswith("item ")), None)


def is_from_tags(cal) -> bool:
    return cal is not None and NOTE in cal.notes


def compare(cal: CameraCalibration, points: list[dict]) -> np.ndarray:
    """Millimetres (forward, left) between this mapping and the item spots saved by calibrate_camera.py."""
    return np.array([np.subtract(cal.pixel_to_table(*p["px"])[:2], p["xy_m"]) * 1000 for p in points])
