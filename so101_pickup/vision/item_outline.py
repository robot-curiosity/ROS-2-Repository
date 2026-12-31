"""Outline and straight edges of the one item in a detector box, in pixels of the full picture (OpenCV).

Two ways, compared on real photos of bottles by vision/bench_angle.py (numbers in docs/WRIST_TURN.md):
  outline   Google's MediaPipe "magic touch" model: click the middle of the item, get its outline. scripts/get_outline_model.sh
  edges     Canny edges and straight lines. Needs no model, but follows the background when that has stronger lines.
"""
from __future__ import annotations

import math

import cv2
import numpy as np

SIZE = 512                  # the model's input
CROP = 2.2                  # side of the square cut out, in box sides
CLICK_PX = 6
MIN_FILL = 0.10             # an outline smaller than this part of the box is a label or a cap, not the item


def load_model(path):
    return cv2.dnn.readNetFromTFLite(str(path))


def cut(frame, box):
    """(square picture around the box, matrix from full-picture to cut pixels)."""
    x1, y1, x2, y2 = box
    s = SIZE / (CROP * max(x2 - x1, y2 - y1))
    m = np.array([[s, 0, SIZE / 2 - s * (x1 + x2) / 2], [0, s, SIZE / 2 - s * (y1 + y2) / 2]])
    return cv2.warpAffine(frame, m, (SIZE, SIZE), flags=cv2.INTER_AREA if s < 1 else cv2.INTER_LINEAR,
                          borderMode=cv2.BORDER_REPLICATE), m


def _inside(box, m, pad):
    """The box in cut pixels, as slices."""
    p = np.array(box, float).reshape(2, 2) * m[0, 0] + m[:, 2]
    g = pad * (p[1] - p[0]).max()
    (a, b), (c, d) = np.clip(p[0] - g, 0, SIZE).astype(int), np.clip(p[1] + g, 0, SIZE).astype(int)
    return slice(b, d), slice(a, c)


def _back(p, m):
    return (np.asarray(p, float) - m[:, 2]) / m[0, 0]


def outline(frame, box, net):
    """(n, 2) polygon, or None."""
    img, m = cut(frame, box)
    click = np.zeros((SIZE, SIZE), np.float32)
    cv2.circle(click, (SIZE // 2, SIZE // 2), CLICK_PX, 1.0, -1)
    x = np.dstack([cv2.cvtColor(img, cv2.COLOR_BGR2RGB).astype(np.float32) / 255, click])
    net.setInput(x.transpose(2, 0, 1)[None])
    on = np.zeros((SIZE, SIZE), np.uint8)
    part = _inside(box, m, 0.05)
    on[part] = net.forward().reshape(SIZE, SIZE)[part] > 0.5
    found = cv2.findContours(on, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
    if not found:
        return None
    c = max(found, key=cv2.contourArea)
    ys, xs = _inside(box, m, 0)
    if cv2.contourArea(c) < MIN_FILL * (ys.stop - ys.start) * (xs.stop - xs.start):
        return None
    return _back(cv2.approxPolyDP(c, 1.0, True)[:, 0], m)


def edges(frame, box):
    """(n, 2, 2) straight edge pieces inside the box."""
    img, m = cut(frame, box)
    gray = cv2.GaussianBlur(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), (5, 5), 0)
    mid = float(np.median(gray))
    e, part = np.zeros((SIZE, SIZE), np.uint8), _inside(box, m, 0)
    e[part] = cv2.Canny(gray, 0.5 * mid, 1.1 * mid)[part]
    lines = cv2.HoughLinesP(e, 1, math.pi / 180, 25, minLineLength=0.2 * SIZE / CROP, maxLineGap=8)
    return np.zeros((0, 2, 2)) if lines is None else _back(lines.reshape(-1, 2, 2), m)


def look(frame, box, net=None) -> dict:
    """What /outline answers. Edges only when there is no usable outline."""
    poly = None if net is None else outline(frame, box, net)
    return {"error": "", "outline": None if poly is None else poly.round(1).tolist(),
            "segments": edges(frame, box).round(1).tolist() if poly is None else []}
