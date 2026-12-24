"""Second stage: find the cube's TOP face inside a small region (OpenCV, single thread).

Every method takes (roi, background_roi or None, expected side in px) and returns 4 corners in
ROI pixels, in order, or None. `top_face_rect` is the recommended one (docs/PRECISION.md); the
others are kept so vision/bench_refine.py can keep comparing them. All need a contrasting table.
"""
from __future__ import annotations

import cv2
import numpy as np

CORNER_SIGMA_PX = 0.7     # per-corner error of top_face_rect on rendered cubes; re-measure on real images


def _largest(mask, side):
    """Contour nearest the ROI centre with a plausible area, or None."""
    h, w = mask.shape
    best = None
    for c in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0]:
        if not 0.4 * side**2 < cv2.contourArea(c) < 3.0 * side**2:
            continue
        m = cv2.moments(c)
        d = np.hypot(m["m10"] / m["m00"] - w / 2, m["m01"] / m["m00"] - h / 2)
        if best is None or d < best[0]:
            best = (d, c)
    return None if best is None else best[1]


def _colour_distance(roi):
    """Distance in Lab from the ROI border's median colour: object bright, table dark."""
    lab = cv2.cvtColor(cv2.GaussianBlur(roi, (3, 3), 0), cv2.COLOR_BGR2LAB).astype(np.float32)
    b = max(2, min(roi.shape[:2]) // 12)
    border = np.concatenate([lab[:b].reshape(-1, 3), lab[-b:].reshape(-1, 3), lab[:, :b].reshape(-1, 3), lab[:, -b:].reshape(-1, 3)])
    return np.clip(np.linalg.norm(lab - np.median(border, axis=0), axis=2) * 2, 0, 255).astype(np.uint8)


def _otsu(gray):
    return cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY | cv2.THRESH_OTSU)[1]


def object_mask(roi, bg=None):
    d = _colour_distance(roi) if bg is None else cv2.cvtColor(cv2.absdiff(cv2.GaussianBlur(roi, (3, 3), 0),
                                                                          cv2.GaussianBlur(bg, (3, 3), 0)), cv2.COLOR_BGR2GRAY)
    return cv2.morphologyEx(_otsu(d), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))


def _rect(mask, side):
    c = _largest(mask, side)
    return None if c is None else cv2.boxPoints(cv2.minAreaRect(c))


def threshold_rect(roi, bg, side):
    return _rect(object_mask(roi), side)


def background_rect(roi, bg, side):
    return None if bg is None else _rect(object_mask(roi, bg), side)


def grabcut_rect(roi, bg, side):
    h, w = roi.shape[:2]
    m, r = np.full((h, w), cv2.GC_BGD, np.uint8), int(side * 0.95)
    m[max(0, h // 2 - r):h // 2 + r, max(0, w // 2 - r):w // 2 + r] = cv2.GC_PR_FGD
    cv2.grabCut(roi, m, None, np.zeros((1, 65)), np.zeros((1, 65)), 2, cv2.GC_INIT_WITH_MASK)
    return _rect(np.where((m == cv2.GC_FGD) | (m == cv2.GC_PR_FGD), 255, 0).astype(np.uint8), side)


def pca_rect(roi, bg, side):
    """Centroid + principal axis. A square has no principal axis, so its yaw is meaningless."""
    c = _largest(object_mask(roi), side)
    if c is None:
        return None
    m = np.zeros(roi.shape[:2], np.uint8)
    cv2.drawContours(m, [c], -1, 255, -1)
    p = np.argwhere(m)[:, ::-1].astype(np.float64)
    mu = p.mean(0)
    v = np.linalg.eigh(np.cov((p - mu).T))[1]
    a, b = v[:, 1] * side / 2, v[:, 0] * side / 2
    return np.array([mu + a + b, mu - a + b, mu - a - b, mu + a - b])


def _top_face_mask(roi, bg, side):
    """Object pixels whose colour matches the object's upper face: split off darker sides/shadow."""
    obj = object_mask(roi, bg)
    c = _largest(obj, side)
    if c is None:
        return None
    m = np.zeros(obj.shape, np.uint8)
    cv2.drawContours(m, [c], -1, 255, -1)
    lab = cv2.cvtColor(cv2.GaussianBlur(roi, (3, 3), 0), cv2.COLOR_BGR2LAB).astype(np.float32)
    mu = np.array(cv2.minAreaRect(c)[0])
    yy, xx = np.nonzero(m)
    core = np.hypot(xx - mu[0], yy - mu[1]) < side * 0.3
    if core.sum() < 5:
        return None
    ref = np.median(lab[yy[core], xx[core]], axis=0)
    d = np.linalg.norm(lab - ref, axis=2)
    top = ((d < max(8.0, 3 * np.median(d[yy[core], xx[core]]))) & (m > 0)).astype(np.uint8) * 255
    return cv2.morphologyEx(top, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))


def top_face_rect(roi, bg, side):
    m = _top_face_mask(roi, bg, side)
    return None if m is None else _rect(m, side)


def edge_quad(roi, bg, side):
    """Start from the top-face rectangle, then fit a line to sub-pixel edge points on each side."""
    q = top_face_rect(roi, bg, side)
    if q is None:
        return None
    lab = cv2.cvtColor(roi, cv2.COLOR_BGR2LAB).astype(np.float32)
    lab = cv2.GaussianBlur(lab, (0, 0), 0.8)
    centre, reach = q.mean(0), max(2.5, side * 0.12)
    steps = np.arange(-reach, reach + 0.01, 0.25)
    lines = []
    for i in range(4):
        a, b = q[i], q[(i + 1) % 4]
        t = (b - a) / max(np.linalg.norm(b - a), 1e-6)
        n = np.array([t[1], -t[0]])
        if n @ (a - centre) < 0:
            n = -n
        s = np.linspace(0.15, 0.85, 25)[:, None]
        base = a + s * (b - a)
        grid = base[:, None] + steps[None, :, None] * n
        prof = cv2.remap(lab, grid[..., 0].astype(np.float32), grid[..., 1].astype(np.float32), cv2.INTER_LINEAR)
        g = np.linalg.norm(prof[:, 2:] - prof[:, :-2], axis=2)            # edge strength along the normal
        k = g.argmax(1)
        ok = (k > 0) & (k < g.shape[1] - 1) & (g.max(1) > 4)
        if ok.sum() < 10:
            return None
        r, k = np.nonzero(ok)[0], k[ok]
        l, m, h = g[r, k - 1], g[r, k], g[r, k + 1]
        off = steps[1 + k] + 0.25 * 0.5 * (l - h) / np.minimum(l - 2 * m + h, -1e-6)
        p = base[r] + off[:, None] * n
        for _ in range(3):                                               # trimmed line fit
            vx, vy, x0, y0 = cv2.fitLine(p.astype(np.float32), cv2.DIST_HUBER, 0, 0.01, 0.01).ravel()
            res = np.abs((p[:, 0] - x0) * vy - (p[:, 1] - y0) * vx)
            keep = res <= max(0.3, 2.5 * np.median(res))
            if keep.all() or keep.sum() < 8:
                break
            p = p[keep]
        lines.append((np.array([x0, y0]), np.array([vx, vy])))
    out = []
    for i in range(4):
        (p1, d1), (p2, d2) = lines[i - 1], lines[i]
        A = np.c_[d1, -d2]
        if abs(np.linalg.det(A)) < 0.3:
            return None
        out.append(p1 + d1 * np.linalg.solve(A, p2 - p1)[0])
    out = np.array(out, float)
    return out if np.abs(out - q).max() < side * 0.5 else None


METHODS = {f.__name__: f for f in (threshold_rect, background_rect, grabcut_rect, pca_rect, top_face_rect, edge_quad)}


def refine(frame, box_xyxy, side_px, background=None, method=top_face_rect):
    """Crop 2.4 cube sides around the detector's box centre; return full-frame corners or None."""
    h, w = frame.shape[:2]
    cx, cy, r = (box_xyxy[0] + box_xyxy[2]) / 2, (box_xyxy[1] + box_xyxy[3]) / 2, 1.2 * side_px
    x0, y0, x1, y1 = int(cx - r), int(cy - r), int(cx + r) + 1, int(cy + r) + 1
    if x0 < 0 or y0 < 0 or x1 > w or y1 > h:
        return None
    q = method(frame[y0:y1, x0:x1], None if background is None else background[y0:y1, x0:x1], side_px)
    return None if q is None else np.asarray(q, float) + [x0, y0]


def instance_mask(frame, box_xyxy, background=None, top_only=False):
    """Full-frame 0/1 mask of the one object in a detector box, for mask_v1.Rectifier. None if unclear.

    Foreground extraction, not a segmentation network: it needs a plain, contrasting table and one
    object in the box. top_only keeps the cube's top face (plane_mm=24); otherwise the mask is the
    whole silhouette, whose visible sides lean away from the camera."""
    h, w = frame.shape[:2]
    x1, y1, x2, y2 = box_xyxy
    side = max(x2 - x1, y2 - y1)
    pad = 0.35 * side
    a, b, c, d = max(0, int(x1 - pad)), max(0, int(y1 - pad)), min(w, int(x2 + pad) + 1), min(h, int(y2 + pad) + 1)
    roi, bg = frame[b:d, a:c], None if background is None else background[b:d, a:c]
    m = object_mask(roi, bg)
    if top_only:
        m = _top_face_mask(roi, bg, side)
        if m is None:
            return None
    n, lab, stats, centre = cv2.connectedComponentsWithStats(m)
    ok = [i for i in range(1, n) if stats[i, cv2.CC_STAT_AREA] > 0.05 * side**2]
    if not ok:
        return None
    mid = np.array([(x1 + x2) / 2 - a, (y1 + y2) / 2 - b])
    best = (lab == min(ok, key=lambda i: np.linalg.norm(centre[i] - mid))).astype(np.uint8)
    if best[0].any() or best[-1].any() or best[:, 0].any() or best[:, -1].any():
        return None                                     # runs out of the box: merged with something else
    out = np.zeros((h, w), np.uint8)
    out[b:d, a:c] = best
    return out
