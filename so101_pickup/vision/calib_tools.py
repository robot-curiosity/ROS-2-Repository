#!/usr/bin/env python3
"""OpenCV side of camera calibration. Runs in the vision container; files in, JSON out.
No camera, network or serial access. Use scripts/in_vision_container.sh calib_tools.py to run it isolated.

  intrinsics IMAGE_DIR --cols 9 --rows 6 --square-mm 20    chessboard INNER corners
  markers IMAGE                                            ArUco (4x4_50) marker centres
  tags IMAGE_DIR                                           corners of the AprilTags (36h11) on docs/tag_sheet.pdf, per image
  sheet > OUT.png                                          printable markers, ids 0-19
  selftest                                                 synthetic images, known answers
"""
import argparse
import json
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from so101_pickup.tag_sheet import TAG_M, TAGS  # noqa: E402

DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
TAG_DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)


def find_corners(gray, cols, rows):
    ok, c = cv2.findChessboardCorners(gray, (cols, rows),
                                      flags=cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
    if not ok:
        return None
    crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 1e-4)
    return cv2.cornerSubPix(gray, c, (5, 5), (-1, -1), crit)


def intrinsics(grays, cols, rows, square_mm):
    """Fit on 4 of every 5 views; report reprojection error on the views left out."""
    obj = np.zeros((cols * rows, 3), np.float32)
    obj[:, :2] = np.mgrid[:cols, :rows].T.reshape(-1, 2) * square_mm
    found = [c for c in (find_corners(g, cols, rows) for g in grays) if c is not None]
    problems = []
    if len(found) < 10:
        problems.append(f"board found in {len(found)} images; need at least 10")
    if len(found) < 4:
        return {"valid": False, "problems": problems}
    size = grays[0].shape[::-1]
    if any(g.shape[::-1] != size for g in grays):
        return {"valid": False, "problems": ["images have different sizes"]}
    fit = [c for i, c in enumerate(found) if i % 5 != 4]
    held = [c for i, c in enumerate(found) if i % 5 == 4]
    rms, K, D, _, _ = cv2.calibrateCamera([obj] * len(fit), fit, size, None, None, flags=cv2.CALIB_FIX_K3)
    errs = []
    for c in held:
        _, r, t = cv2.solvePnP(obj, c, K, D)
        errs.append(np.sum((cv2.projectPoints(obj, r, t, K, D)[0].reshape(-1, 2) - c.reshape(-1, 2)) ** 2, axis=1))
    held_rms = float(np.sqrt(np.mean(np.concatenate(errs)))) if errs else None
    pts = np.concatenate(found).reshape(-1, 2)
    cover = np.ptp(pts, axis=0) / size
    if cover.min() < 0.7:
        problems.append(f"board covered only {cover.min():.0%} of the image; include the corners")
    if held_rms is None or held_rms > 0.7:
        problems.append(f"held-out reprojection error {held_rms} px (limit 0.7)")
    d = D.ravel()
    return {"valid": not problems, "problems": problems, "views_used": len(found), "fit_rms_px": float(rms),
            "heldout_rms_px": held_rms,
            "intrinsics": {"fx": K[0, 0], "fy": K[1, 1], "cx": K[0, 2], "cy": K[1, 2], "k1": d[0], "k2": d[1],
                           "p1": d[2], "p2": d[3], "width": size[0], "height": size[1]}}


def markers(gray):
    p = cv2.aruco.DetectorParameters()
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    corners, ids, _ = cv2.aruco.ArucoDetector(DICT, p).detectMarkers(gray)
    out = {}
    for c, i in zip(corners, [] if ids is None else ids.ravel()):
        if int(i) in out:
            raise SystemExit(f"marker {int(i)} appears twice")
        a, b, cc, d = c.reshape(4, 2).astype(float)       # centre = diagonal intersection (perspective-correct)
        s = np.linalg.solve(np.c_[cc - a, b - d], b - a)[0]
        out[int(i)] = (a + s * (cc - a)).tolist()
    return out


def read_tags(gray, faint=False):
    """{id: 4 corners in px}. An id seen twice is left out. `faint`: accept grey, streaky prints; ids may then be wrong."""
    p = cv2.aruco.DetectorParameters()
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    if faint:
        p.adaptiveThreshWinSizeMax, p.adaptiveThreshWinSizeStep, p.adaptiveThreshConstant = 101, 8, 3
    corners, ids, _ = cv2.aruco.ArucoDetector(TAG_DICT, p).detectMarkers(gray)
    ids = [] if ids is None else ids.ravel().tolist()
    return {i: c.reshape(4, 2).astype(float) for c, i in zip(corners, ids) if ids.count(i) == 1}


def _without_overlay(bgr):
    """Grey picture with the preview's coloured boxes and cross painted over."""
    spread = bgr.max(axis=2).astype(int) - bgr.min(axis=2)
    mask = cv2.dilate((spread > 90).astype(np.uint8), np.ones((3, 3), np.uint8))
    return cv2.cvtColor(cv2.inpaint(bgr, mask, 3, cv2.INPAINT_TELEA) if mask.any() else bgr, cv2.COLOR_BGR2GRAY)


def _first_guess(gray):
    """Sheet (cm) -> pixel homography from the few tags that can be read outright, or None."""
    big = cv2.resize(gray, None, fx=2, fy=2, interpolation=cv2.INTER_CUBIC)
    src, dst = [], []
    for blur in (0, 3, 5, 9, 13):
        for clip in (0, 3, 6):
            g = cv2.medianBlur(big, blur) if blur else big
            g = cv2.createCLAHE(clip, (8, 8)).apply(g) if clip else g
            for i, c in read_tags(g, faint=True).items():
                if i in TAGS:
                    src.append(_square(i))
                    dst.append((c + 0.5) / 2 - 0.5)
    if len(src) < 2:
        return None
    H, ok = cv2.findHomography(np.concatenate(src), np.concatenate(dst), cv2.RANSAC, 4.0)
    return H if H is not None and ok.reshape(-1, 4).all(axis=1).sum() >= 2 else None


CELL = 8                    # pixels per tag cell in the straightened patch
REACH = 12                  # how far, in those pixels, a tag may be from where the others say it is
MIN_MATCH = 0.5             # correlation with the drawn tag; paper without that tag stays well below


def _square(i, half=TAG_M * 50):
    """Corners of a square around tag i in sheet cm (right, down), in OpenCV's order."""
    f, left = TAGS[i]
    return np.array([[-left - half, -f - half], [-left + half, -f - half], [-left + half, -f + half], [-left - half, -f + half]])


def _flat(a):
    """Without its brightness gradient: a fading print or a shadow must not decide the match."""
    y, x = np.mgrid[:a.shape[0], :a.shape[1]] / a.shape[0]
    A = np.c_[x.ravel(), y.ravel(), np.ones(a.size)]
    return (a.ravel() - A @ np.linalg.lstsq(A, a.ravel(), rcond=None)[0]).reshape(a.shape).astype(np.float32)


def _match(gray, H, i):
    """(correlation, corners) of tag i near where H puts it, or None if it is partly outside the picture."""
    n = 10 * CELL + 2 * REACH                               # the tag, one white cell around it, and the search margin
    half = TAG_M * 50 * n / (8 * CELL)
    P = cv2.getPerspectiveTransform(cv2.perspectiveTransform(_square(i, half)[None], H)[0].astype(np.float32),
                                    np.float32([[0, 0], [n, 0], [n, n], [0, n]]) - 0.5)
    core = np.array([[REACH, REACH], [n - REACH, REACH], [n - REACH, n - REACH], [REACH, n - REACH]], float)
    seen = cv2.perspectiveTransform(core[None], np.linalg.inv(P))[0]
    if (seen < 0).any() or (seen > np.array(gray.shape[::-1]) - 1).any():
        return None
    patch = cv2.GaussianBlur(cv2.warpPerspective(gray, P, (n, n), borderMode=cv2.BORDER_REPLICATE), (0, 0), CELL / 4)
    want = np.full((10 * CELL, 10 * CELL), 255, np.uint8)
    want[CELL:-CELL, CELL:-CELL] = cv2.aruco.generateImageMarker(TAG_DICT, i, 8 * CELL)
    want = cv2.GaussianBlur(want, (0, 0), CELL / 4).astype(np.float32)
    score = cv2.matchTemplate(_flat(patch.astype(float)), want, cv2.TM_CCOEFF_NORMED)
    r, c = np.unravel_index(score.argmax(), score.shape)
    if not (0 < r < len(score) - 1 and 0 < c < len(score) - 1):
        return 0.0, None                                    # best at the rim: not found
    top = score[r, c]

    def peak(a, b):                                         # between the samples: a parabola through three of them
        return (a - b) / (2 * (a + b - 2 * top) - 1e-12)
    at = np.array([c + peak(score[r, c - 1], score[r, c + 1]), r + peak(score[r - 1, c], score[r + 1, c])])
    corners = at + CELL * np.array([[1, 1], [9, 1], [9, 9], [1, 9]]) - 0.5
    return float(top), cv2.perspectiveTransform(corners[None], np.linalg.inv(P))[0]


def _find_all(gray, H, rounds):
    """Every tag of the sheet that is really there, found by comparing the picture with the drawing."""
    found = {}
    for _ in range(rounds):
        got = {i: _match(gray, H, i) for i in TAGS}
        found = {i: g[1] for i, g in got.items() if g and g[0] >= MIN_MATCH}
        if len(found) < 2:
            return {}
        G, _ = cv2.findHomography(np.concatenate([_square(i) for i in found]), np.concatenate(list(found.values())), cv2.RANSAC, 4.0)
        if G is None:
            return {}
        H = G
    return found


def tags(pictures):
    """Per picture {id: corners in px} for the tags of docs/tag_sheet.pdf, also when it is printed grey and streaky.
    A few tags read outright show where the sheet is; then every tag is looked for at its own place."""
    grays = [_without_overlay(p) for p in pictures]
    mean = np.mean(grays, axis=0).astype(np.uint8)
    H = _first_guess(mean)
    if H is None:
        return [{} for _ in grays]
    start = _find_all(mean, H, 4)
    if len(start) < 2:
        return [{} for _ in grays]
    H = cv2.findHomography(np.concatenate([_square(i) for i in start]), np.concatenate(list(start.values())), cv2.RANSAC, 4.0)[0]
    return [{i: c.tolist() for i, c in _find_all(g, H, 1).items()} for g in grays]


def sheet():
    """A4 at 300 dpi: 20 markers, 30 mm black square each. Print at 100% and MEASURE one."""
    px = round(30 / 25.4 * 300)
    page = np.full((3508, 2480), 255, np.uint8)
    for i in range(20):
        r, c = divmod(i, 4)
        y, x = 200 + r * 640, 150 + c * 580
        page[y:y + px, x:x + px] = cv2.aruco.generateImageMarker(DICT, i, px)
        cv2.putText(page, f"id {i}  30 mm", (x, y + px + 60), cv2.FONT_HERSHEY_SIMPLEX, 1.4, 0, 3)
    return page


def render(texture, tex_mm_per_px, K, D, R, t, size):
    """Ray-cast a flat texture through a distorted camera (independent of calibrateCamera)."""
    w, h = size
    uv = np.stack(np.meshgrid(np.arange(w), np.arange(h)), -1).reshape(-1, 1, 2).astype(np.float64)
    n = cv2.undistortPoints(uv, K, D).reshape(-1, 2)
    Hinv = np.linalg.inv(np.c_[R[:, 0], R[:, 1], t])
    p = (Hinv @ np.c_[n, np.ones(len(n))].T).T
    m = (p[:, :2] / p[:, 2:] / tex_mm_per_px).astype(np.float32).reshape(h, w, 2)
    img = cv2.remap(texture, m[..., 0], m[..., 1], cv2.INTER_LINEAR, borderValue=200)
    return cv2.GaussianBlur(img, (3, 3), 0.6)


def selftest():
    rng = np.random.default_rng(0)
    K = np.array([[620.0, 0, 322], [0, 618, 238], [0, 0, 1]])
    D = np.array([-0.12, 0.03, 0.0008, -0.0005])
    cols, rows, sq = 9, 6, 20.0
    cell = 40
    board = np.full(((rows + 3) * cell, (cols + 3) * cell), 255, np.uint8)
    for r in range(rows + 1):
        for c in range(cols + 1):
            if (r + c) % 2 == 0:
                board[(r + 1) * cell:(r + 2) * cell, (c + 1) * cell:(c + 2) * cell] = 0
    mid = np.array([(cols + 3) * sq / 2, (rows + 3) * sq / 2, 0])
    views = []
    for i in range(25):
        R = cv2.Rodrigues(rng.uniform([-0.5, -0.5, -0.3], [0.5, 0.5, 0.3]))[0]
        z = rng.uniform(280, 420)
        t = np.array([rng.uniform(-0.28, 0.28) * z, rng.uniform(-0.2, 0.2) * z, z]) - R @ mid
        img = render(board, sq / cell, K, D, R, t, (640, 480)).astype(float)
        views.append(np.clip(img + rng.normal(0, 3, img.shape), 0, 255).astype(np.uint8))
    r = intrinsics(views, cols, rows, sq)
    got = r.get("intrinsics", {})
    checks = {"calibration valid": r["valid"]}
    if got:
        checks.update({"fx within 1%": abs(got["fx"] / 620 - 1) < 0.01, "fy within 1%": abs(got["fy"] / 618 - 1) < 0.01,
                       "centre within 6 px": np.hypot(got["cx"] - 322, got["cy"] - 238) < 6,
                       "k1 within 0.03": abs(got["k1"] + 0.12) < 0.03})
    checks["too few views refused"] = not intrinsics(views[:5], cols, rows, sq)["valid"]

    # Markers on a table seen by a tilted camera: compare centres with exact projection.
    tex = np.full((900, 900), 255, np.uint8)          # 0.5 mm per px
    centres = {}
    for i, (x, y) in enumerate([(60, 60), (700, 80), (90, 720), (720, 700), (400, 400)]):
        tex[y:y + 80, x:x + 80] = cv2.aruco.generateImageMarker(DICT, i, 80)
        centres[i] = [(x + 39.5) * 0.5, (y + 39.5) * 0.5, 0.0]
    R = cv2.Rodrigues(np.array([0.08, -0.06, 0.1]))[0]
    t = np.array([0, 0, 600.0]) - R @ np.array([225.0, 225.0, 0])
    img = render(tex, 0.5, K, D, R, t, (640, 480))
    found = markers(img)
    checks["all 5 markers found"] = sorted(found) == [0, 1, 2, 3, 4]
    errs = [np.hypot(*(cv2.projectPoints(np.array([centres[i]]), cv2.Rodrigues(R)[0], t, K, D)[0].ravel() - p))
            for i, p in found.items()]
    checks["marker centres within 0.5 px"] = bool(errs) and max(errs) < 0.5
    checks["blank image finds nothing"] = markers(np.full((480, 640), 200, np.uint8)) == {}
    checks["printed sheet is readable"] = sorted(markers(cv2.resize(sheet(), None, fx=0.4, fy=0.4))) == list(range(20))
    tag = np.full((200, 200), 255, np.uint8)
    tag[50:130, 60:140] = cv2.aruco.generateImageMarker(TAG_DICT, 3, 80)
    at = read_tags(tag).get(3)
    checks["AprilTag corners in the expected order"] = at is not None and np.abs(
        np.array(at) - [[60, 50], [139, 50], [139, 129], [60, 129]]).max() < 1.5
    print(json.dumps({"checks": {k: bool(v) for k, v in checks.items()}, "intrinsics": r,
                      "marker_err_px": errs}, indent=1, default=float))
    return all(checks.values())


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("intrinsics")
    s.add_argument("images", type=Path)
    s.add_argument("--cols", type=int, required=True)
    s.add_argument("--rows", type=int, required=True)
    s.add_argument("--square-mm", type=float, required=True)
    sub.add_parser("markers").add_argument("image", type=Path)
    sub.add_parser("tags").add_argument("images", type=Path)
    sub.add_parser("sheet")
    sub.add_parser("selftest")
    a = ap.parse_args()
    if a.cmd == "selftest":
        sys.exit(0 if selftest() else 1)
    if a.cmd == "sheet":
        sys.stdout.buffer.write(cv2.imencode(".png", sheet())[1].tobytes())
        sys.exit()
    if a.cmd == "markers":
        g = cv2.imread(str(a.image), cv2.IMREAD_GRAYSCALE)
        if g is None:
            sys.exit(f"cannot read {a.image}")
        print(json.dumps(markers(g)))
    elif a.cmd == "tags":
        gs = [cv2.imread(str(p)) for p in sorted(a.images.glob("*.jpg"))]
        if not gs or any(g is None for g in gs):
            sys.exit("no readable .jpg images")
        print(json.dumps({"size": gs[0].shape[1::-1], "frames": tags(gs)}))
    else:
        gs = [g for g in (cv2.imread(str(p), cv2.IMREAD_GRAYSCALE) for p in sorted(a.images.glob("*.jpg"))) if g is not None]
        if not gs:
            sys.exit("no readable .jpg images")
        res = intrinsics(gs, a.cols, a.rows, a.square_mm)
        print(json.dumps(res, indent=1, default=float))
        sys.exit(0 if res["valid"] else 1)
