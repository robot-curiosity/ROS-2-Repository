#!/usr/bin/env python3
"""Synthetic pictures with known answers for the Saturday calibration rehearsal (scripts/calibration_rehearsal.py).

Runs in the vision container (OpenCV); no camera. Prints one JSON object: base64 JPEGs of 25 chessboard views,
a table picture with 16 ArUco markers at known arm_base positions, the same table after a 6 mm camera bump,
the marker layout, and 60 extra table points with their exact (distorted) pixel positions.
Rendering is a ray cast (calib_tools.render), independent of the calibration code being rehearsed.
"""
import base64
import json

import cv2
import numpy as np

import calib_tools as ct

K = np.array([[620.0, 0, 322], [0, 618, 238], [0, 0, 1]])
D = np.array([-0.12, 0.03, 0.0008, -0.0005])
S = 0.5                                    # texture mm per pixel
X0, Y0 = 100.0, 200.0                      # arm_base (x, y) = (X0 + a, Y0 - b): a, b = texture plane mm; z = up
MARK_MM = 30.0


def jpg(img) -> str:
    return base64.b64encode(cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 95])[1].tobytes()).decode()


def plane(xy):
    xy = np.asarray(xy, float).reshape(-1, 2)
    return np.c_[xy[:, 0] - X0, Y0 - xy[:, 1], np.zeros(len(xy))]


def chess_views(rng):
    cols, rows, sq, cell = 9, 6, 20.0, 40
    board = np.full(((rows + 3) * cell, (cols + 3) * cell), 255, np.uint8)
    for r in range(rows + 1):
        for c in range(cols + 1):
            if (r + c) % 2 == 0:
                board[(r + 1) * cell:(r + 2) * cell, (c + 1) * cell:(c + 2) * cell] = 0
    mid = np.array([(cols + 3) * sq / 2, (rows + 3) * sq / 2, 0])
    out = []
    for _ in range(25):
        R = cv2.Rodrigues(rng.uniform([-0.5, -0.5, -0.3], [0.5, 0.5, 0.3]))[0]
        z = rng.uniform(280, 420)
        t = np.array([rng.uniform(-0.28, 0.28) * z, rng.uniform(-0.2, 0.2) * z, z]) - R @ mid
        img = ct.render(board, sq / cell, K, D, R, t, (640, 480)).astype(float)
        out.append(jpg(np.clip(img + rng.normal(0, 3, img.shape), 0, 255).astype(np.uint8)))
    return out


def main():
    rng = np.random.default_rng(26)
    tex = np.full((760, 760), 235, np.uint8)
    layout, px = [], round(MARK_MM / S)
    for i, (x, y) in enumerate((x, y) for x in (150, 230, 310, 390) for y in (-150, -50, 50, 150)):
        a, b, _ = plane([(x, y)])[0]
        c0, r0 = int(round(a / S - px / 2)), int(round(b / S - px / 2))
        tex[r0:r0 + px, c0:c0 + px] = cv2.aruco.generateImageMarker(ct.DICT, i, px)
        cx, cy = (c0 + (px - 1) / 2) * S, (r0 + (px - 1) / 2) * S        # exact centre of the drawn marker
        layout.append({"id": i, "x_mm": round(X0 + cx, 3), "y_mm": round(Y0 - cy, 3), "role": "check" if i % 3 == 1 else "fit"})
    R = cv2.Rodrigues(np.array([0.07, -0.05, 0.04]))[0]
    centre = plane([(270.0, 0.0)])[0]
    t = np.array([0, 0, 600.0]) - R @ centre
    table = ct.render(tex, S, K, D, R, t, (640, 480))
    bumped = ct.render(tex, S, K, D, R, t + np.array([6.0, 0, 0]), (640, 480))
    pts = rng.uniform([140, -160], [400, 160], (60, 2))
    uv = cv2.projectPoints(plane(pts), cv2.Rodrigues(R)[0], t, K, D)[0].reshape(-1, 2)
    print(json.dumps({"chess": chess_views(np.random.default_rng(0)), "table": jpg(table), "table_bumped": jpg(bumped), "layout": layout,
                      "truth_points": [{"u": float(u), "v": float(v), "x_mm": float(x), "y_mm": float(y)}
                                       for (u, v), (x, y) in zip(uv, pts)],
                      "camera_true_mm": [float(v) for v in (X0 + (-R.T @ t)[0], Y0 - (-R.T @ t)[1], -(-R.T @ t)[2])],
                      }))


if __name__ == "__main__":
    main()
