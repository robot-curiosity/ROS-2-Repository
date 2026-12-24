"""Validation images, YOLO labels, and detector scoring (pure numpy; one class, "trash").

Layout:  ROOT/images/<session>__<name>.jpg   ROOT/labels/<same stem>.txt
A label file that exists but is empty means "checked: no trash". A missing file means
"not labelled yet": such images are never scored. Boxes here are normalized (x1, y1, x2, y2).
"""
from __future__ import annotations

import hashlib
import math
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

IOUS = [0.5 + 0.05 * i for i in range(10)]


@dataclass
class Scan:
    labelled: dict = field(default_factory=dict)
    unlabelled: list = field(default_factory=list)
    errors: list = field(default_factory=list)


def _parse(line: str) -> tuple:
    p = line.split()
    if len(p) != 5 or p[0] != "0":
        raise ValueError("expected '0 cx cy w h'")
    cx, cy, w, h = map(float, p[1:])
    return _check((cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2))


def _check(b) -> tuple:
    x1, y1, x2, y2 = (float(v) for v in b)
    if not all(math.isfinite(v) for v in (x1, y1, x2, y2)) or min(x1, y1) < -1e-6 or max(x2, y2) > 1 + 1e-6:
        raise ValueError("box outside the image")
    if x2 <= x1 or y2 <= y1:
        raise ValueError("box has no area")
    return x1, y1, x2, y2


def scan(root) -> Scan:
    root, out, seen = Path(root), Scan(), {}
    for img in sorted((root / "images").glob("*.jpg")):
        digest = hashlib.sha256(img.read_bytes()).hexdigest()
        if digest in seen:
            out.errors.append(f"{img.name}: duplicate of {seen[digest]}")
        seen.setdefault(digest, img.name)
        lab = root / "labels" / f"{img.stem}.txt"
        if not lab.exists():
            out.unlabelled.append(img.stem)
            continue
        try:
            out.labelled[img.stem] = [_parse(x) for x in lab.read_text().splitlines() if x.strip()]
        except ValueError as exc:
            out.errors.append(f"{lab.name}: {exc}")
    return out


def write_label(root, stem: str, boxes) -> None:
    root = Path(root)
    if stem not in {p.stem for p in (root / "images").glob("*.jpg")}:
        raise ValueError(f"no such image: {stem!r}")
    boxes = [_check(b) for b in boxes]
    lab = root / "labels" / f"{stem}.txt"
    lab.parent.mkdir(exist_ok=True)
    if lab.exists():        # relabelling keeps the earlier version
        (root / "labels_history").mkdir(exist_ok=True)
        lab.rename(root / "labels_history" / f"{stem}.{time.time_ns()}.txt")
    lab.write_text("".join(f"0 {(a + c) / 2:.6f} {(b + d) / 2:.6f} {c - a:.6f} {d - b:.6f}\n" for a, b, c, d in boxes))


def iou(a, b) -> float:
    w, h = min(a[2], b[2]) - max(a[0], b[0]), min(a[3], b[3]) - max(a[1], b[1])
    if w <= 0 or h <= 0:
        return 0.0
    inter = w * h
    return inter / ((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter)


def _match(truth, preds, thr, conf=0.0):
    """Greedy, highest confidence first. -> [(conf, truth box or None, predicted box)]"""
    ranked = sorted(((p[4], stem, p[:4]) for stem, ps in preds.items() for p in ps if p[4] >= conf), key=lambda x: -x[0])
    free, out = {s: list(t) for s, t in truth.items()}, []
    for c, stem, box in ranked:
        best = max(free[stem], key=lambda t: iou(t, box), default=None)
        if best is not None and iou(best, box) >= thr - 1e-9:
            free[stem].remove(best)
            out.append((c, best, box))
        else:
            out.append((c, None, box))
    return out


def _ap(matches, n_truth) -> float:
    """Area under the precision envelope (all-point interpolation)."""
    if not matches:
        return 0.0
    tp = np.cumsum([m[1] is not None for m in matches])
    prec = np.maximum.accumulate((tp / np.arange(1, len(tp) + 1))[::-1])[::-1]
    return float(np.sum(np.diff(np.r_[0, tp / n_truth]) * prec))


def _stats(v):
    return None if not v else {"n": len(v), "mean": float(np.mean(v)), "median": float(np.median(v)),
                               "p95": float(np.percentile(v, 95)), "max": float(np.max(v))}


def score(truth: dict, preds: dict, conf: float = 0.0, image_size=(640, 480)) -> dict:
    """`conf` is the operating threshold for counts and pixel errors; AP uses every prediction."""
    n = sum(map(len, truth.values()))
    if n == 0:
        raise ValueError("no labelled objects: accuracy is undefined")
    if set(preds) != set(truth):
        raise ValueError("predictions must cover exactly the labelled images")
    m = _match(truth, preds, 0.5, conf)
    hits = [(t, p) for _, t, p in m if t is not None]
    tp, fp = len(hits), len(m) - len(hits)
    W, H = image_size
    scale = np.array([W, H, W, H])
    d = [np.abs(np.subtract(p, t)) * scale for t, p in hits]
    c = [math.hypot((p[0] + p[2] - t[0] - t[2]) / 2 * W, (p[1] + p[3] - t[1] - t[3]) / 2 * H) for t, p in hits]
    aps = [_ap(_match(truth, preds, thr), n) for thr in IOUS]
    return {"images": len(truth), "objects": n, "conf": conf, "tp": tp, "fp": fp, "fn": n - tp,
            "precision": tp / len(m) if m else None, "recall": tp / n, "ap50": aps[0], "ap50_95": float(np.mean(aps)),
            "matched_iou": _stats([iou(t, p) for t, p in hits]), "box_edge_error_px": _stats([float(x.mean()) for x in d]),
            "centre_error_px": _stats(c)}
