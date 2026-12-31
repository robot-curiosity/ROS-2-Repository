"""Which way does a long item (bottle, can) lie on the table? Numpy only; the picture work is in vision/item_outline.py.

Angles are of the item's LONG axis in the arm base frame, degrees from +X (forward) towards +Y (left), in [0, 180).
The jaws have to close ACROSS it. Everything is measured in table coordinates, because the tilted camera skews angles in pixels.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

MIN_RATIO = 1.4         # length / width below this: round enough, no turn (a standing can or a ball)
SPREAD_DEG = 12         # edge lines this close together count as the same direction


@dataclass(frozen=True)
class ItemAngle:
    axis_deg: float
    source: str                     # "outline" | "edges" | "typed"
    width_m: float | None = None    # across the long axis, at the widest place
    length_m: float | None = None

    def __str__(self) -> str:
        size = "" if self.width_m is None else f", about {self.length_m * 100:.0f} x {self.width_m * 100:.0f} cm"
        return f"long axis {self.axis_deg:.0f} deg from straight ahead towards the left ({self.source}{size})"


def angle_between(a_deg: float, b_deg: float) -> float:
    """Between two undirected lines: 0 to 90."""
    return abs((a_deg - b_deg + 90.0) % 180.0 - 90.0)


def _to_table(px, cam) -> np.ndarray:
    return np.array([cam.pixel_to_table(float(u), float(v))[:2] for u, v in px])


def axis_of_outline(xy) -> tuple[float, float, float]:
    """(axis_deg, length, width) of a closed polygon, from the second moments of its area."""
    p = np.asarray(xy, float)
    p = p - p.mean(0)
    q = np.roll(p, -1, axis=0)
    c = p[:, 0] * q[:, 1] - q[:, 0] * p[:, 1]
    area = c.sum() / 2
    if abs(area) < 1e-9:
        raise ValueError("outline has no area")
    mean = ((p + q) * c[:, None]).sum(0) / (6 * area)
    xx = (c * (p[:, 0] ** 2 + p[:, 0] * q[:, 0] + q[:, 0] ** 2)).sum() / (12 * area) - mean[0] ** 2
    yy = (c * (p[:, 1] ** 2 + p[:, 1] * q[:, 1] + q[:, 1] ** 2)).sum() / (12 * area) - mean[1] ** 2
    xy_ = (c * (p[:, 0] * q[:, 1] + 2 * p[:, 0] * p[:, 1] + 2 * q[:, 0] * q[:, 1] + q[:, 0] * p[:, 1])).sum() / (24 * area) \
        - mean[0] * mean[1]
    a = 0.5 * math.atan2(2 * xy_, xx - yy)
    along = np.array([math.cos(a), math.sin(a)])
    return math.degrees(a) % 180.0, float(np.ptp(p @ along)), float(np.ptp(p @ [-along[1], along[0]]))


def axis_of_segments(ends) -> float | None:
    """The direction most of the edge length agrees on. `ends`: (n, 2, 2) end points on the table. Long lines count more."""
    s = np.asarray(ends, float).reshape(-1, 2, 2)
    d = s[:, 1] - s[:, 0]
    w = (d ** 2).sum(1)
    if not len(s) or w.max() <= 0:
        return None
    a = np.degrees(np.arctan2(d[:, 1], d[:, 0])) % 180.0
    off = np.abs((a[:, None] - a[None] + 90.0) % 180.0 - 90.0)
    near = off[int(((off < SPREAD_DEG) * w).sum(1).argmax())] < SPREAD_DEG
    t = np.radians(2 * a[near])
    return math.degrees(math.atan2((w[near] * np.sin(t)).sum(), (w[near] * np.cos(t)).sum()) / 2) % 180.0


def from_seen(seen: dict, cam) -> tuple[ItemAngle | None, str]:
    """`seen`: what the vision service answers at /outline. (angle, "") or (None, why the wrist should not turn)."""
    if seen.get("error"):
        return None, seen["error"]
    if seen.get("outline"):
        axis, length, width = axis_of_outline(_to_table(seen["outline"], cam))
        if length < MIN_RATIO * width:
            return None, f"about as wide as long ({length * 100:.0f} x {width * 100:.0f} cm)"
        return ItemAngle(axis, "outline", width, length), ""
    segs = seen.get("segments") or []
    axis = axis_of_segments(_to_table(np.reshape(segs, (-1, 2)), cam)) if len(segs) else None
    return (None, "no clear edges") if axis is None else (ItemAngle(axis, "edges"), "")
