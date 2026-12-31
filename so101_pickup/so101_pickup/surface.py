"""Where the surface with the litter (and the printed sheet) is, seen from the arm. Numpy only.

Everything used to assume that the arm's base stands ON that surface, with the sheet on the outline of its feet. When the
base stands on books, or on the robot's shelf, neither holds. The calibrated arm itself can tell: with limp motors its tip is
held on a few printed spots, and the joints say where those spots are. That gives the height, and the place and turn of the
sheet, without a ruler. `aim_session.py surface` does it.

Frames: "sheet" = where a point would be if the arm stood on the sheet's outline, on the same surface. "base" = the real arm
base frame. Without a measurement the two are the same, and nothing changes.
"""
from __future__ import annotations

import json
import math
import time
from dataclasses import asdict, dataclass, field
from pathlib import Path

import numpy as np

PAN_AXIS_X, TABLE_Z = 0.0388353, -0.0024    # upstream URDF: turning axis, bottom of the base
BASE_FRONT_X = 0.0646                       # front of the base's feet
MIN_POINTS = 4
MAX_OFF_M = 0.012           # a touched spot further than this from the fitted sheet: refused
RAISED_M = 0.01             # below this the base counts as standing on the surface, and there is no edge to keep clear of
EDGE_MARGIN_M = 0.03        # half the gripper's thickness, roughly: the checked points run through its middle
NOTE = "surface "


class SurfaceError(Exception):
    pass


@dataclass
class Surface:
    z_m: float = TABLE_Z                    # height of the surface in the base frame
    x_m: float = 0.0                        # sheet -> base: turn by yaw, then shift
    y_m: float = 0.0
    yaw_rad: float = 0.0
    edge_x_m: float | None = None           # front edge of what the base stands on
    worst_m: float = 0.0
    zeros: dict = field(default_factory=dict)   # joint calibration it was measured with
    created: str = ""                       # "" = not measured: base on the outline, on the same surface

    @property
    def height_m(self) -> float:
        """How far the bottom of the base is above the surface."""
        return TABLE_Z - self.z_m

    @property
    def raised(self) -> bool:
        return self.height_m > RAISED_M

    def matrix(self) -> np.ndarray:
        c, s = math.cos(self.yaw_rad), math.sin(self.yaw_rad)
        return np.array([[c, -s, self.x_m], [s, c, self.y_m], [0, 0, 1]])

    def to_base(self, xy) -> np.ndarray:
        """Sheet coordinates (metres) -> base frame."""
        xy = np.asarray(xy, float)
        return xy @ self.matrix()[:2, :2].T + self.matrix()[:2, 2]

    def spot(self, spot_cm) -> np.ndarray:
        """A printed spot, (cm forward, cm left) as on the sheet -> (x, y) in the base frame."""
        return self.to_base([spot_cm[0] / 100 + PAN_AXIS_X, spot_cm[1] / 100])

    def tag(self, cal):
        """Mark a camera mapping as made with this surface."""
        cal.notes = [n for n in cal.notes if not n.startswith(NOTE)] + ([NOTE + self.created] if self.created else [])
        return cal

    def fits(self, cal) -> bool:
        """Was this camera mapping made with this surface?"""
        return [n[len(NOTE):] for n in cal.notes if n.startswith(NOTE)] == ([self.created] if self.created else [])

    def apply(self, cfg) -> None:
        """Move the lowest allowed height to this surface, and tell the planner about the edge under the base."""
        ws = cfg["workspace"]
        ws["edge_z_min_m"] = ws["z_min_m"]
        ws["z_min_m"] = ws["z_min_m"] - self.height_m
        ws["edge_x_m"] = self.edge_x_m + EDGE_MARGIN_M if self.raised and self.edge_x_m is not None else None

    def __str__(self) -> str:
        if not self.created:
            return "arm base and litter on the same surface (not measured)"
        up = self.height_m * 100
        where = f"{abs(up):.1f} cm {'above' if up >= 0 else 'BELOW'} the litter's surface"
        return f"arm base {where} (measured {self.created[:16].replace('T', ' ')})"


def zeros_of(joint_cal) -> dict:
    return {n: round(j.zero_ticks, 1) for n, j in joint_cal.joints.items()}


def fit(spots_cm, tips_m, joint_cal=None) -> Surface:
    """`tips_m`: where the arm says its tip was, base frame, one per printed spot."""
    sheet = np.array([[f / 100 + PAN_AXIS_X, left / 100] for f, left in spots_cm])
    tips = np.asarray(tips_m, float).reshape(-1, 3)
    if len(tips) < MIN_POINTS or len(tips) != len(sheet) or not np.isfinite(tips).all():
        raise SurfaceError(f"needs {MIN_POINTS} spots or more, has {len(tips)}")
    a, b = sheet - sheet.mean(0), tips[:, :2] - tips[:, :2].mean(0)
    yaw = math.atan2(float((a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]).sum()), float((a * b).sum()))
    out = Surface(z_m=float(tips[:, 2].mean()), yaw_rad=yaw)
    out.x_m, out.y_m = (tips[:, :2].mean(0) - out.to_base(sheet.mean(0))).tolist()
    off = np.linalg.norm(np.c_[out.to_base(sheet), np.full(len(sheet), out.z_m)] - tips, axis=1)
    out.worst_m = float(off.max())
    if out.worst_m > MAX_OFF_M:
        raise SurfaceError(f"spot {tuple(spots_cm[int(off.argmax())])} is {out.worst_m * 1000:.0f} mm away from where the others put it "
                           f"(limit {MAX_OFF_M * 1000:.0f}). Wrong spot, or the surface is not flat and level with the arm")
    out.zeros = zeros_of(joint_cal) if joint_cal else {}
    out.created = time.strftime("%Y-%m-%dT%H:%M:%S%z")
    return out


def save(s: Surface, path) -> None:
    Path(path).write_text(json.dumps(asdict(s), indent=1))


def load(path, joint_cal=None) -> Surface:
    """The measured surface, or the plain one if there is no file. Refuses one measured with another joint calibration."""
    p = Path(path)
    if not p.exists():
        return Surface()
    s = Surface(**json.loads(p.read_text()))
    if joint_cal is not None and s.zeros != zeros_of(joint_cal):
        raise SurfaceError("the arm was calibrated again after the surface was measured. Run `aim_session.py surface` again")
    return s
