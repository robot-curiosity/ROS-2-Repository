"""Offline detector comparison: counts, threshold sweeps, confidence distributions, groups, failures, held-out split.

Inputs are the formats already used by dataset.py:
  truth: stem -> [(x1, y1, x2, y2)] normalized; an empty list = "checked: no trash"
  preds: stem -> [(x1, y1, x2, y2, conf)] normalized, every box down to conf 0.001
Matching is dataset._match (greedy, highest confidence first, one prediction per labelled object, IoU >= 0.5).
Everything here is pure numpy: synthetic fixtures test it exactly (tests/test_detector_eval.py).
"""
from __future__ import annotations

import json
import math
import time
from pathlib import Path

import numpy as np

from .dataset import _match, iou

THRESHOLDS = [round(0.05 * i, 2) for i in range(1, 20)]
MIN_IMAGES, MIN_OBJECTS = 30, 50        # per group: below this, numbers are reported but marked INSUFFICIENT
MIN_TOTAL_OBJECTS = 100                 # whole set (same as evaluate_detector.py)
HELDOUT_EVERY = 4                       # every 4th capture session, in first-seen order, is held out


def session_of(stem: str) -> str:
    return stem.split("__", 1)[0]


def wilson(k: int, n: int, z: float = 1.96):
    """95 % interval for a proportion; None without data."""
    if n == 0:
        return None
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return [round(max(0.0, c - h), 3), round(min(1.0, c + h), 3)]


def counts(truth: dict, preds: dict, conf: float, iou: float = 0.5) -> dict:
    """Box-level TP/FP/FN, P/R/F1 with intervals, FP per image, and the image-level confusion matrix."""
    t = {s: truth[s] for s in truth}
    p = {s: preds.get(s, []) for s in truth}
    m = _match(t, p, iou, conf) if t else []
    tp = sum(1 for _, b, _ in m if b is not None)
    fp = len(m) - tp
    n_obj = sum(map(len, t.values()))
    fn = n_obj - tp
    prec = tp / (tp + fp) if tp + fp else None
    rec = tp / n_obj if n_obj else None
    f1 = 2 * prec * rec / (prec + rec) if prec and rec else (0.0 if prec is not None and rec is not None else None)
    has = {s: bool(v) for s, v in t.items()}
    fired = {s: any(b[4] >= conf for b in p[s]) for s in t}
    cm = {"trash_detected": sum(has[s] and fired[s] for s in t), "trash_missed": sum(has[s] and not fired[s] for s in t),
          "clean_false_alarm": sum(not has[s] and fired[s] for s in t), "clean_quiet": sum(not has[s] and not fired[s] for s in t)}
    return {"conf": conf, "images": len(t), "objects": n_obj, "tp": tp, "fp": fp, "fn": fn,
            "precision": prec, "recall": rec, "f1": f1,
            "precision_ci95": wilson(tp, tp + fp), "recall_ci95": wilson(tp, n_obj),
            "fp_per_image": fp / len(t) if t else None, "image_confusion": cm}


def sweep(truth: dict, preds: dict, thresholds=THRESHOLDS) -> list[dict]:
    return [{k: v for k, v in counts(truth, preds, c).items() if k in
             ("conf", "tp", "fp", "fn", "precision", "recall", "f1", "fp_per_image")} for c in thresholds]


def best_f1(rows: list[dict]):
    ok = [r for r in rows if r["f1"] is not None]
    return max(ok, key=lambda r: (r["f1"], r["conf"])) if ok else None


def confidence_distribution(truth: dict, preds: dict, bins: int = 20, floor: float = 0.05) -> dict:
    """Histogram of confidences of predictions that hit a labelled object vs those that did not (all >= floor)."""
    m = _match({s: truth[s] for s in truth}, {s: preds.get(s, []) for s in truth}, 0.5, floor)
    edges = np.linspace(0, 1, bins + 1)
    hit = [c for c, b, _ in m if b is not None]
    miss = [c for c, b, _ in m if b is None]

    def q(v):
        return None if not v else {"n": len(v), "median": float(np.median(v)), "p10": float(np.percentile(v, 10)),
                                   "p90": float(np.percentile(v, 90))}
    return {"edges": [round(float(e), 2) for e in edges], "true_positive": np.histogram(hit, edges)[0].tolist(),
            "false_positive": np.histogram(miss, edges)[0].tolist(), "tp_summary": q(hit), "fp_summary": q(miss)}


def sufficiency(images: int, objects: int, minimum_images=MIN_IMAGES, minimum_objects=MIN_OBJECTS) -> str:
    why = []
    if images < minimum_images:
        why.append(f"{images} images < {minimum_images}")
    if objects < minimum_objects:
        why.append(f"{objects} objects < {minimum_objects}")
    return "ok" if not why else "INSUFFICIENT (" + ", ".join(why) + ")"


def by_group(truth: dict, preds: dict, groups: dict, conf: float) -> dict:
    """groups: stem -> group name. Each group scored on its own images; FP per clean image shown separately."""
    out = {}
    for g in sorted(set(groups[s] for s in truth)):
        stems = [s for s in truth if groups[s] == g]
        sub = {s: truth[s] for s in stems}
        c = counts(sub, preds, conf)
        clean = {s: [] for s in stems if not truth[s]}
        cc = counts(clean, preds, conf) if clean else None
        out[g] = {**{k: c[k] for k in ("images", "objects", "tp", "fp", "fn", "precision", "recall", "f1", "fp_per_image",
                                       "recall_ci95", "precision_ci95")},
                  "clean_images": len(clean), "fp_per_clean_image": cc["fp_per_image"] if cc else None,
                  "sample": sufficiency(c["images"], c["objects"]) if c["objects"]
                  else sufficiency(c["images"], MIN_OBJECTS) + "; no objects: only false alarms measurable"}
    return out


def failures(truth: dict, preds: dict, conf: float, n: int = 8) -> dict:
    """Highest-confidence false positives and the missed objects (with the best overlapping score below threshold)."""
    fps, fns = [], []
    for s in truth:
        m = _match({s: truth[s]}, {s: preds.get(s, [])}, 0.5, conf)
        fps += [{"stem": s, "conf": c, "box": list(b)} for c, t, b in m if t is None]
        hit = [t for _, t, _ in m if t is not None]
        for t in truth[s]:
            if t in hit:
                continue
            near = max((p for p in preds.get(s, [])), key=lambda p: iou(p[:4], t), default=None)
            fns.append({"stem": s, "box": list(t), "best_overlap_conf": None if near is None or iou(near[:4], t) < 0.5
                        else near[4]})
    fps.sort(key=lambda x: -x["conf"])
    fns.sort(key=lambda x: (x["best_overlap_conf"] is None, -(x["best_overlap_conf"] or 0)))
    return {"false_positives": fps[:n], "false_negatives": fns[:n], "fp_total": len(fps), "fn_total": len(fns)}


# ---- held-out split, grouped by capture session, frozen once written
def update_split(path, sessions) -> dict:
    """Assign NEW sessions (sorted) round-robin: every HELDOUT_EVERY-th new one is held out. Never reassigns."""
    p = Path(path).expanduser()
    s = json.loads(p.read_text()) if p.exists() else {"version": 1, "rule": f"every {HELDOUT_EVERY}th new capture session",
                                                         "dev": [], "heldout": [], "history": []}
    known = set(s["dev"]) | set(s["heldout"])
    new = sorted(set(sessions) - known)
    for x in new:
        n = len(s["dev"]) + len(s["heldout"])
        (s["heldout"] if n % HELDOUT_EVERY == HELDOUT_EVERY - 1 else s["dev"]).append(x)
    if new:
        s["history"].append({"time": time.strftime("%Y-%m-%dT%H:%M:%S%z"), "added": new})
        p.parent.mkdir(parents=True, exist_ok=True)
        tmp = p.with_suffix(".tmp")
        tmp.write_text(json.dumps(s, indent=1))
        tmp.replace(p)
    return s


def select(truth: dict, split: dict, which: str) -> dict:
    keep = set(split["heldout" if which == "heldout" else "dev"])
    return {s: v for s, v in truth.items() if session_of(s) in keep}
