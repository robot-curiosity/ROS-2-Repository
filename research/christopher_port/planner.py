"""Grasp proposals from a binary mask on a rectified 1 mm grid only.

Ported unchanged from research/christopher_grasp/phase3/planner.py on branch
christopher/geometry-grasping (PR #87), except this docstring.
"""

from dataclasses import dataclass
import math

import cv2
import numpy as np

cv2.setNumThreads(1)


@dataclass(frozen=True)
class Grasp:
    xy: tuple
    yaw: float
    width: float
    quality: float

    @property
    def point(self):
        return [(self.xy[0] + 107) / 1000, (self.xy[1] - 128) / 1000, 0.012]


def unit(angle):
    a = math.radians(angle)
    return np.array([math.cos(a), math.sin(a)])


def component(mask):
    if mask.shape != (256, 256) or not np.isin(mask, [0, 1]).all():
        raise ValueError("Expected binary 256 square")
    binary = np.ascontiguousarray(mask, dtype=np.uint8)
    contours, _ = cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if not contours or max(map(cv2.contourArea, contours)) < 80:
        return None
    contour = max(contours, key=cv2.contourArea)
    inside = cv2.drawContours(np.zeros_like(binary), [contour], -1, 1, -1) & binary
    points = np.argwhere(inside)[:, ::-1].astype(float)
    if len(points) < 80 or points.min() == 0 or points.max() == 255:
        return None
    return contour, inside, points


def propose(mask):
    selected = component(mask)
    if selected is None:
        return {}
    contour, inside, points = selected
    hull = cv2.convexHull(contour)
    center, (w, h), angle = cv2.minAreaRect(hull)
    angle = (angle + (90 if w > h else 0) + 90) % 180 - 90
    mean = points.mean(0)
    vec = np.linalg.eigh(np.cov(points.T))[1][:, 0]
    pca = math.degrees(math.atan2(vec[1], vec[0]))
    distance = cv2.distanceTransform(inside, cv2.DIST_L2, cv2.DIST_MASK_PRECISE)
    peaks = np.argwhere(distance >= distance.max() - 0.2)[:, ::-1]
    core = peaks[np.linalg.norm(peaks - mean, axis=1).argmin()]

    def simple(xy, a):
        return Grasp(
            tuple(map(float, xy)),
            float((a + 90) % 180 - 90),
            float(np.ptp(points @ unit(a)) + 1),
            0.0,
        )

    result = dict(
        short=[simple(center, angle)],
        pca=[simple(mean, pca)],
        core=[simple(core, angle)],
    )
    candidates = []
    # Search parallel finger contacts on the actual silhouette, not on its hull.
    for a in [angle, pca, *(angle + d for d in (-20, -10, 10, 20, 90))]:
        n, t = unit(a), unit(a + 90)
        u, v = np.stack([n, t]) @ (points - mean).T
        slices = np.rint(v).astype(int)
        left, right = {}, {}
        for i in np.unique(slices):
            band = u[slices == i]
            left[i], right[i] = band.min(), band.max()
        for i in range(int(v.min()) + 4, int(v.max()) - 3, 2):
            near = [j for j in range(i - 6, i + 7) if j in left]
            if len(near) < 9:
                continue
            l = np.array([left[j] for j in near])
            r = np.array([right[j] for j in near])
            width = float(r.max() - l.min() + 1)
            if not 12 <= width <= 38:
                continue
            xy = mean + (r.max() + l.min()) * 0.5 * n + i * t
            x, y = np.rint(xy).astype(int)
            if distance[y, x] < 4:
                continue
            # Straight, opposing edges support more pad area. Penalize a
            # nearby protrusion that can interfere during the approach.
            flat = np.std(l) + np.std(r)
            interference = max(0.0, np.ptp(u[abs(v - i) <= 8]) + 1 - width)
            score = (
                min(distance[y, x], 12) * 0.20
                - 0.16 * np.linalg.norm(xy - mean)
                - 1.4 * flat
                - 0.45 * interference
                - 0.055 * width
                - 0.35 * (13 - len(near))
            )
            candidates.append(
                Grasp(
                    tuple(map(float, xy)),
                    float((a + 90) % 180 - 90),
                    width,
                    float(score),
                )
            )
    ranked = []
    for g in sorted(candidates, key=lambda g: -g.quality):
        if all(
            np.linalg.norm(np.subtract(g.xy, p.xy)) >= 4
            or abs((g.yaw - p.yaw + 90) % 180 - 90) >= 12
            for p in ranked
        ):
            ranked.append(g)
        if len(ranked) == 6:
            break
    result["geometry"] = ranked or result["short"]
    return result
