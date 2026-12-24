"""Filters that turn raw detector boxes into accepted detections, with a reason for every rejection.

Rules (each can be switched off, all are geometric or statistical; NONE uses colour, so yellow trash
next to the yellow arm is judged exactly like any other trash):
  confidence   box confidence below `min_confidence`
  size         box smaller than `min_box_px` or wider/taller than `max_box_fraction` of the picture
  region       box lies mostly (>= the region's `min_overlap`) inside an exclusion region drawn on the picture
  robot        same test against regions marked `kind: "robot"` (static self-mask: where the arm, wiring and
               fixtures are when the arm is parked). A moving arm needs a pose-driven mask; not available here.
  workspace    the box's floor contact point (bottom centre) maps, through a VALID table calibration, to a point
               outside the workspace rectangle, or cannot be mapped at all when `require_calibration` is true
  temporal     an object must be seen in `min_hits` of the last `window` pictures (IoU match) before it counts

Regions are polygons in normalized picture coordinates (0..1, origin top-left), so they survive a change
of picture size, but NOT a change of sensor crop or camera position: redraw them after either.
The file lives with this robot's data (machine-specific): ~/so101-data/config/detection_filter.json.
"""
from __future__ import annotations

import json
from collections import deque
from dataclasses import asdict, dataclass, field
from pathlib import Path

import numpy as np

REASONS = {
    "confidence": "below the confidence threshold",
    "size": "box too small or too large",
    "region": "inside an exclusion region",
    "robot": "on the robot (self-mask)",
    "workspace": "outside the calibrated workspace",
    "temporal": "not yet seen in enough recent pictures",
}
SAMPLES = 6                       # sample grid per box side for the overlap estimate (36 points)


@dataclass
class Region:
    name: str
    polygon: list                 # [[u, v], ...] normalized 0..1
    kind: str = "exclude"         # "exclude" | "robot"
    min_overlap: float = 0.6      # fraction of the box area inside the polygon that rejects it
    enabled: bool = True

    def __post_init__(self):
        p = np.asarray(self.polygon, float)
        if p.ndim != 2 or p.shape[1] != 2 or len(p) < 3 or not np.all(np.isfinite(p)):
            raise ValueError(f"region {self.name!r}: polygon needs 3+ [u, v] points")
        if p.min() < -0.01 or p.max() > 1.01:
            raise ValueError(f"region {self.name!r}: coordinates are normalized 0..1")
        if self.kind not in ("exclude", "robot"):
            raise ValueError(f"region {self.name!r}: kind must be 'exclude' or 'robot'")
        if not 0 < self.min_overlap <= 1:
            raise ValueError(f"region {self.name!r}: min_overlap must be in (0, 1]")


@dataclass
class Workspace:
    x_mm: tuple = (100.0, 400.0)  # arm_base frame (VISION_INTERFACE.md): +X forward, +Y left
    y_mm: tuple = (-200.0, 200.0)
    require_calibration: bool = False
    enabled: bool = True

    def __post_init__(self):
        self.x_mm, self.y_mm = (tuple(float(v) for v in r) for r in (self.x_mm, self.y_mm))
        if len(self.x_mm) != 2 or len(self.y_mm) != 2 or self.x_mm[0] >= self.x_mm[1] or self.y_mm[0] >= self.y_mm[1]:
            raise ValueError("workspace needs [min, max] with min < max for x_mm and y_mm")


@dataclass
class FilterConfig:
    min_confidence: float = 0.45
    min_box_px: float = 8.0
    max_box_fraction: float = 0.8
    regions: list = field(default_factory=list)
    workspace: Workspace = field(default_factory=Workspace)
    temporal: bool = True
    min_hits: int = 3
    window: int = 5
    match_iou: float = 0.3
    enabled: dict = field(default_factory=lambda: {"confidence": True, "size": True, "region": True, "robot": True,
                                                    "workspace": True, "temporal": True})

    def __post_init__(self):
        if not 0 <= self.min_confidence <= 1:
            raise ValueError("min_confidence must be in 0..1")
        if not 1 <= self.min_hits <= self.window <= 30:
            raise ValueError("need 1 <= min_hits <= window <= 30")
        self.regions = [r if isinstance(r, Region) else Region(**r) for r in self.regions]
        if isinstance(self.workspace, dict):
            self.workspace = Workspace(**self.workspace)
        unknown = set(self.enabled) - set(REASONS)
        if unknown:
            raise ValueError(f"unknown rules: {sorted(unknown)}")
        self.enabled = {k: bool(self.enabled.get(k, True)) for k in REASONS}

    def to_dict(self) -> dict:
        return asdict(self)


def load(path) -> FilterConfig:
    """Missing file -> defaults (confidence, size and temporal only: no regions, no calibration needed)."""
    p = Path(path).expanduser()
    return FilterConfig(**json.loads(p.read_text())) if p.exists() else FilterConfig()


def save(cfg: FilterConfig, path) -> None:
    p = Path(path).expanduser()
    p.parent.mkdir(parents=True, exist_ok=True)
    tmp = p.with_suffix(".tmp")
    tmp.write_text(json.dumps(cfg.to_dict(), indent=1))
    tmp.replace(p)


def inside(poly, pts) -> np.ndarray:
    """Even-odd point-in-polygon for many points. poly (n, 2), pts (m, 2)."""
    poly, pts = np.asarray(poly, float), np.asarray(pts, float)
    x, y = pts[:, 0:1], pts[:, 1:2]
    a, b = poly, np.roll(poly, -1, axis=0)
    cross = (a[:, 1] > y) != (b[:, 1] > y)
    with np.errstate(divide="ignore", invalid="ignore"):
        xi = a[:, 0] + (y - a[:, 1]) * (b[:, 0] - a[:, 0]) / (b[:, 1] - a[:, 1])
    return np.count_nonzero(cross & (x < xi), axis=1) % 2 == 1


def overlap(box_norm, poly) -> float:
    """Fraction of a normalized (x1, y1, x2, y2) box that lies inside the polygon (grid estimate)."""
    x1, y1, x2, y2 = box_norm
    s = (np.arange(SAMPLES) + 0.5) / SAMPLES
    gx, gy = np.meshgrid(x1 + s * (x2 - x1), y1 + s * (y2 - y1))
    return float(inside(poly, np.c_[gx.ravel(), gy.ravel()]).mean())


def iou(a, b) -> float:
    w = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    h = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    u = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - w * h
    return w * h / u if u > 0 else 0.0


def static_reasons(d: dict, w: int, h: int, cfg: FilterConfig, locate=None) -> list[str]:
    """Rules that need only this picture. d: {'x1','y1','x2','y2','conf'} in pixels."""
    on, out = cfg.enabled, []
    if on["confidence"] and d["conf"] < cfg.min_confidence:
        out.append("confidence")
    bw, bh = d["x2"] - d["x1"], d["y2"] - d["y1"]
    if on["size"] and (min(bw, bh) < cfg.min_box_px or bw > cfg.max_box_fraction * w or bh > cfg.max_box_fraction * h):
        out.append("size")
    box = (d["x1"] / w, d["y1"] / h, d["x2"] / w, d["y2"] / h)
    for r in cfg.regions:
        if r.enabled and on["region" if r.kind == "exclude" else "robot"] and overlap(box, r.polygon) >= r.min_overlap:
            code = "region" if r.kind == "exclude" else "robot"
            if code not in out:
                out.append(code)
    ws = cfg.workspace
    if on["workspace"] and ws.enabled:
        p = locate((d["x1"] + d["x2"]) / 2, d["y2"]) if locate else {"problem": "no calibration"}
        if "problem" in p:
            if ws.require_calibration:
                out.append("workspace")
        elif not (ws.x_mm[0] <= p["x_mm"] <= ws.x_mm[1] and ws.y_mm[0] <= p["y_mm"] <= ws.y_mm[1]):
            out.append("workspace")
    return out


class DetectionFilter:
    """Stateful: keeps the last `window` pictures of statically-accepted boxes for the temporal rule."""

    def __init__(self, cfg: FilterConfig | None = None):
        self.cfg = cfg or FilterConfig()
        self.recent = deque(maxlen=self.cfg.window)

    def configure(self, cfg: FilterConfig):
        self.cfg, self.recent = cfg, deque(maxlen=cfg.window)

    def apply(self, dets: list[dict], w: int, h: int, locate=None) -> tuple[list[dict], dict]:
        """Returns (detections with 'accepted' and 'reasons', counts). Rejected boxes are kept, never dropped."""
        cfg, out = self.cfg, []
        for d in dets:
            out.append({**d, "reasons": static_reasons(d, w, h, cfg, locate)})
        boxes = [(d["x1"] / w, d["y1"] / h, d["x2"] / w, d["y2"] / h) for d in out if not d["reasons"]]
        for d in out:
            if d["reasons"] or not (cfg.temporal and cfg.enabled["temporal"]):
                continue
            b = (d["x1"] / w, d["y1"] / h, d["x2"] / w, d["y2"] / h)
            hits = 1 + sum(any(iou(b, p) >= cfg.match_iou for p in past) for past in self.recent)
            d["hits"] = hits
            if hits < cfg.min_hits:
                d["reasons"].append("temporal")
        self.recent.append(boxes)
        counts = {"raw": len(out), "accepted": 0, **{k: 0 for k in REASONS}}
        for d in out:
            d["accepted"] = not d["reasons"]
            counts["accepted"] += d["accepted"]
            for r in d["reasons"]:
                counts[r] += 1
        return out, counts


def filter_effect(truth: dict, preds: dict, cfg: FilterConfig, image_size=(640, 480), match_iou: float = 0.5) -> dict:
    """What the single-picture rules (no temporal, no workspace) would do to a labelled set.

    truth: stem -> [(x1, y1, x2, y2) normalized]; preds: stem -> [(x1, y1, x2, y2, conf) normalized].
    `true_objects_rejected` counts predictions that MATCH a labelled object but would be filtered out:
    every one of them is real trash the filter would hide. Keep it at zero when tuning regions.
    """
    W, H = image_size
    c = FilterConfig(**{**cfg.to_dict(), "enabled": {**cfg.enabled, "temporal": False, "workspace": False}})
    kept, stats = {}, {"true_objects_rejected": 0, "false_positives_removed": 0, "by_reason": {k: 0 for k in REASONS}}
    for stem, ps in preds.items():
        kept[stem] = []
        for p in ps:
            d = {"x1": p[0] * W, "y1": p[1] * H, "x2": p[2] * W, "y2": p[3] * H, "conf": p[4]}
            why = static_reasons(d, W, H, c)
            if not why:
                kept[stem].append(p)
                continue
            real = any(iou(p[:4], t) >= match_iou for t in truth.get(stem, []))
            stats["true_objects_rejected" if real else "false_positives_removed"] += 1
            for r in why:
                stats["by_reason"][r] += 1
    return {"kept": kept, **stats}


def describe(counts: dict) -> str:
    rej = [f"{counts[k]} {k}" for k in REASONS if counts.get(k)]
    return f"{counts['accepted']} of {counts['raw']} accepted" + (f"; rejected: {', '.join(rej)}" if rej else "")
