"""Instance masks for the offline grasp planner, per ../MASK_INTERFACE.md (the authority).

  raw-image mask --Rectifier--> 256x256 uint8 {0,1}, 1 mm cells, base frame --make_burst--> 1-5 frames

The document defines a Python call, not a transport; save()/load() exchange bursts as .npz.
`frames` is exactly what MaskSession.propose() takes: [(receiver_seconds, mask), ...] newest first.
"""
from __future__ import annotations

import json
from dataclasses import dataclass

import numpy as np

from .cube_v1 import ClockMap
from .table_calib import TableCalibration
from .temporal import spread

SIZE, X0_MM, Y0_MM = 256, 107, -128
MAX_FRAMES, MAX_AGE_S = 5, 0.100
DEFAULT_PLANE_MM = 12.0         # the plane of the planner's synthetic camera
# Our own limits; the planner has its own:
MIN_CELLS = 64                  # 8 x 8 mm
SPECK_CELLS = 4                 # smaller extra components are noise, not a second object
MAX_MOVE_MM = 2.0


class MaskRejected(Exception):
    pass


def cell_to_mm(row: int, col: int) -> tuple[int, int]:
    return X0_MM + col, Y0_MM + row


class Rectifier:
    """Nearest-neighbour lookup, computed once per calibration. `plane_mm` is the height of the
    outline being segmented (24 for the cube's top face); a wrong height shifts the mask."""

    def __init__(self, cal: TableCalibration, plane_mm: float = DEFAULT_PLANE_MM):
        if cal.frame != "arm_base":
            raise MaskRejected(f"calibration frame is {cal.frame!r}, not 'arm_base'")
        self.plane_mm, k = plane_mm, cal.intrinsics
        rows, cols = np.mgrid[:SIZE, :SIZE]
        px = cal.mm_to_pixel(np.c_[X0_MM + cols.ravel(), Y0_MM + rows.ravel()], plane_mm)
        u, v = np.rint(px).astype(int).T
        self._inside = (u >= 0) & (u < k.width) & (v >= 0) & (v < k.height)
        self._index = np.where(self._inside, v * k.width + u, 0)
        self._shape = (k.height, k.width)

    def __call__(self, raw_mask: np.ndarray) -> np.ndarray:
        if raw_mask.shape != self._shape:
            raise MaskRejected(f"mask size {raw_mask.shape} does not match the calibrated image {self._shape}")
        return ((raw_mask.ravel()[self._index] != 0) & self._inside).reshape(SIZE, SIZE).astype(np.uint8)


def _components(m) -> list[int]:
    """Sizes of 8-connected components, largest first (union of horizontal runs)."""
    d = np.diff(np.pad(m != 0, ((0, 0), (1, 1))).astype(np.int8), axis=1)
    (rows, starts), ends = np.nonzero(d == 1), np.nonzero(d == -1)[1]       # end is exclusive
    runs = list(zip(rows.tolist(), starts.tolist(), ends.tolist()))
    parent = list(range(len(runs)))

    def root(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    first = 0
    for i, (r, a, b) in enumerate(runs):
        while runs[first][0] < r - 1:
            first += 1
        j = first
        while runs[j][0] < r:
            if runs[j][0] == r - 1 and a <= runs[j][2] and b >= runs[j][1]:
                parent[root(j)] = root(i)
            j += 1
    sizes: dict[int, int] = {}
    for i, (_, a, b) in enumerate(runs):
        sizes[root(i)] = sizes.get(root(i), 0) + b - a
    return sorted(sizes.values(), reverse=True)


def mask_problem(m) -> str | None:
    if not isinstance(m, np.ndarray) or m.shape != (SIZE, SIZE) or m.dtype != np.uint8:
        return "mask must be a 256x256 uint8 array"
    if m.max() > 1:
        return "mask values must be 0 and 1"
    if not m.any():
        return "mask is empty"
    if m[0].any() or m[-1].any() or m[:, 0].any() or m[:, -1].any():
        return "object is cropped by the mask border"
    sizes = _components(m)
    if sizes[0] < MIN_CELLS:
        return "object is tiny"
    if len(sizes) > 1 and sizes[1] > SPECK_CELLS:
        return f"{sum(s > SPECK_CELLS for s in sizes)} separate objects in one mask"
    return None


@dataclass(frozen=True)
class MaskBurst:
    track: str
    calibration: str
    plane_mm: float
    frames: tuple           # ((captured_s on the receiver's clock, mask), ...) newest first


def make_burst(frames, track: str, calibration: str, now_mono: float, clock: ClockMap | None,
               plane_mm: float = DEFAULT_PLANE_MM, processing_s: float = 0.0, after_mono: float | None = None) -> MaskBurst:
    """frames: [(exposure time on our monotonic clock, rectified mask)]. processing_s: time still to pass
    before the receiver admits the burst. after_mono: time of the previous outcome, if any."""
    if clock is None:
        raise MaskRejected("no clock mapping to the receiver")
    if not track or not calibration:
        raise MaskRejected("track and calibration IDs are required")
    if not 1 <= len(frames) <= MAX_FRAMES:
        raise MaskRejected(f"{len(frames)} frames; need 1 to {MAX_FRAMES}")
    fs = sorted(frames, key=lambda f: -f[0])
    t = np.array([f[0] for f in fs], float)
    if not np.isfinite(t).all() or t[0] > now_mono:
        raise MaskRejected("exposure time is in the future or not finite")
    if (np.diff(t) >= 0).any():
        raise MaskRejected("two frames have the same exposure time")
    if now_mono - t[-1] + processing_s + clock.uncertainty_s > MAX_AGE_S:
        raise MaskRejected(f"stale: oldest frame would be {1000 * (now_mono - t[-1] + processing_s + clock.uncertainty_s):.0f} ms old")
    if after_mono is not None and t[-1] <= after_mono:
        raise MaskRejected("a frame is older than the previous outcome")
    for i, (_, m) in enumerate(fs):
        why = mask_problem(m)
        if why:
            raise MaskRejected(f"frame {i}: {why}")
    if spread([np.argwhere(m).mean(0) for _, m in fs]) > MAX_MOVE_MM:
        raise MaskRejected("object moved during the burst")
    return MaskBurst(track, calibration, plane_mm, tuple((ts + clock.offset_s, m) for ts, m in fs))


def admission_problem(b: MaskBurst, now: float, track: str, calibration: str) -> str | None:
    """Mirror of the documented admission rules, for mock use. `now`: receiver monotonic time."""
    if b.track != track:
        return "track"
    if b.calibration != calibration:
        return "calibration"
    t = [f[0] for f in b.frames]
    if not 1 <= len(t) <= MAX_FRAMES or any(a <= c for a, c in zip(t, t[1:])):
        return "invalid"
    if now < t[0]:
        return "future"
    if now - t[-1] > MAX_AGE_S:
        return "stale"
    return "invalid" if any(mask_problem(m) for _, m in b.frames) else None


def save(b: MaskBurst, path) -> None:
    with open(path, "xb") as f:
        np.savez_compressed(f, times=np.array([t for t, _ in b.frames]), masks=np.stack([m for _, m in b.frames]),
                            meta=json.dumps({"track": b.track, "calibration": b.calibration, "plane_mm": b.plane_mm}))


def load(path) -> MaskBurst:
    with np.load(path, allow_pickle=False) as d:
        meta = json.loads(str(d["meta"]))
        return MaskBurst(meta["track"], meta["calibration"], meta["plane_mm"], tuple(zip(d["times"].tolist(), d["masks"])))
