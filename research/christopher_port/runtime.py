"""Christopher's mask runtime (decide, select, fuse, diverse), without MaskSession.

Ported from research/christopher_grasp/phase3/runtime.py on branch
christopher/geometry-grasping (PR #87). Only the MaskSession class was removed;
the rest is unchanged. Not our code: see his README for the interface.
"""

from dataclasses import replace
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
