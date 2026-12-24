"""Transport-free runtime for rectified masks. No simulator imports."""

from dataclasses import replace
import math
import cv2
import numpy as np
from .planner import propose, component


def select(mask):
    plans = propose(mask)
    if not plans:
        return None
    contours = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0]
    c = max(contours, key=cv2.contourArea)
    solidity = cv2.contourArea(c) / cv2.contourArea(cv2.convexHull(c))
    method = "geometry" if solidity < 0.84 else "short"
    return dict(
        short=plans["short"][0],
        hybrid=plans[method][0],
        centroid=plans["pca"][0].xy,
        solidity=solidity,
        method=method,
    )


def fuse(frames):
    # Newest target is mandatory. Average centroid motion, keep its local grasp.
    newest = frames[0]
    if newest is None:
        return None
    positions = [f["centroid"] for f in frames if f is not None]
    delta = np.mean(positions, axis=0) - newest["centroid"]
    g = newest["hybrid"]
    return replace(g, xy=tuple(g.xy + delta))


def empty(jaw):
    return abs(jaw + 0.15) <= 0.005


def relative(g, center):
    return (*np.subtract(g.xy, center), g.yaw)


def diverse(plans, center, history):
    def utility(g):
        x, y, yaw = relative(g, center)
        penalty = sum(
            4
            * max(
                0.0,
                1 - np.hypot(x - u, y - v) / 7 - abs((yaw - a + 90) % 180 - 90) / 35,
            )
            for u, v, a in history
        )
        return g.quality - penalty

    return max(plans["geometry"], key=utility)


def context(depth, center, previous):
    displacement = np.linalg.norm(np.subtract(center, previous))
    return str(depth) + ("-far" if displacement >= 20 else "-near")


def decide(masks, history):
    # Only the newest view supplies the local jaw geometry.
    frames = [select(masks[0])]
    for mask in masks[1:]:
        part = component(mask)
        frames.append(None if part is None else {"centroid": tuple(part[2].mean(0))})
    g = fuse(frames)
    if g is None:
        return None
    center = frames[0]["centroid"]
    if history:
        alt = diverse(propose(masks[0]), center, history)
        delta = np.subtract(g.xy, frames[0]["hybrid"].xy)
        g = replace(alt, xy=tuple(alt.xy + delta))
        return g, relative(alt, center)
    return g, relative(frames[0]["hybrid"], center)


class MaskSession:
    """One tracked instance. Newest frame first. Never outputs joint commands."""

    def __init__(self, track, calibration):
        if not track or not calibration:
            raise ValueError("Missing identifiers")
        self.track = track
        self.calibration = calibration
        self.history = []
        self.pending = None
        self.closed = False
        self.after = -math.inf

    def propose(self, frames, *, track, calibration, now):
        if self.closed or self.pending is not None:
            raise ValueError("Session closed or outcome missing")
        if track != self.track or calibration != self.calibration:
            raise ValueError("Identity or calibration changed")
        if not 1 <= len(frames) <= 5 or not math.isfinite(now):
            raise ValueError("Invalid burst")
        previous = math.inf
        for timestamp, _ in frames:
            if (
                not self.after < timestamp < previous
                or not 0 <= now - timestamp <= 0.100 + 1e-10
            ):
                raise ValueError("Stale, reused or unordered frame")
            previous = timestamp
        choice = decide([mask for _, mask in frames], self.history)
        if choice is None:
            raise ValueError("Missing target")
        g, memory = choice
        x, y, _ = g.point
        if not 0.14 <= x <= 0.33 or abs(y) > 0.095:
            raise ValueError("Outside XY bounds")
        self.pending = memory, now
        return g

    def observe_jaw(self, jaw_rad, *, now):
        if self.pending is None or not math.isfinite(jaw_rad) or not math.isfinite(now):
            raise ValueError("Missing proposal or encoder")
        memory, proposed = self.pending
        if now <= proposed:
            raise ValueError("Outcome must follow proposal")
        self.history.append(memory)
        self.pending = None
        self.after = now
        self.closed = not empty(jaw_rad) or len(self.history) >= 3
        return "stop_unverified" if self.closed else "reobserve"
