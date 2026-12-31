"""Detections -> stable selection -> calibrated millimetres -> `Target` (or a reason why not).

Pure logic: no camera, no network, no servo code. Every failure yields target=None.
All times are this machine's MONOTONIC clock; frame_time should be the exposure time.
"""
from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass

from .cube_geometry import NotACube, cube_from_corners
from .cube_v1 import CUBE_MM, Abstain, ClockMap, encode
from .selection import Detection, TargetSelector
from .table_calib import CalibrationError, TableCalibration, check_displacement
from .target_interface import InterfaceError, Target
from .temporal import DEFAULT_CORRELATION, BurstRejected, Measurement, aggregate


@dataclass(frozen=True)
class Result:
    target: Target | None
    reason: str


class PerceptionPipeline:
    """Without `refine`, position comes from the detector's box centre and yaw stays unknown.
    With it, `refine(detection)` must return (4 top-face corners px, sigma px) or None, and a
    failed refinement yields no target: it never falls back to the coarse box."""

    def __init__(self, cal: TableCalibration, reference_marks_px: dict, object_height_mm: float = CUBE_MM / 2,
                 height_sigma_mm: float = 3.0, box_sigma_px: float = 2.0, selector: TargetSelector | None = None,
                 refine: Callable | None = None):
        self.cal, self.reference, self.refine = cal, reference_marks_px, refine
        self.height, self.height_sigma, self.box_sigma = object_height_mm, height_sigma_mm, box_sigma_px
        self.selector = selector or TargetSelector()

    def process(self, detections: list[Detection], frame_time: float, marks_px: dict, now: float) -> Result:
        sel = self.selector.update(detections, frame_time, now)
        if not sel.stable:
            return Result(None, sel.reason)
        return self.measure(sel.detection, frame_time, marks_px)

    def measure(self, d: Detection, frame_time: float, marks_px: dict) -> Result:
        """Metric step only; `d` may come from an earlier frame when `refine` looks at a newer one."""
        moved = check_displacement(self.cal, self.reference, marks_px)
        if not moved.usable:
            return Result(None, f"{moved.status}: {moved.detail}")
        try:
            yaw, yaw_sigma, z = None, 0.0, float(self.height)
            if self.refine is None:
                est = self.cal.pixel_to_mm(d.cx, d.cy, self.box_sigma, self.height, self.height_sigma)
                xy, cov = est.xy_mm, est.cov_mm2
            else:
                found = self.refine(d)
                if found is None:
                    return Result(None, "refinement failed")
                pose = cube_from_corners(self.cal, *found)
                xy, cov, yaw, yaw_sigma, z = pose.xy_mm, pose.cov_mm2, pose.yaw_deg, pose.yaw_sigma_deg, CUBE_MM / 2
            return Result(Target(self.cal.frame, *xy, z, cov, d.conf, frame_time, self.cal.calibration_id,
                                 self.cal.source, yaw, yaw_sigma), "ok")
        except (CalibrationError, InterfaceError, NotACube) as exc:
            return Result(None, str(exc))

    def measure_burst(self, d: Detection, shots: list, marks_px: dict, correlation: float = DEFAULT_CORRELATION,
                      min_frames: int = 3) -> Result:
        """Average 1-5 refined frames of a stationary cube. shots: newest first,
        [(exposure time, (corners px, sigma px) or None if refinement failed)]."""
        moved = check_displacement(self.cal, self.reference, marks_px)
        if not moved.usable:
            return Result(None, f"{moved.status}: {moved.detail}")
        ms = []
        for i, (t, found) in enumerate(shots):
            try:
                if found is None:
                    raise NotACube("refinement failed")
                ms.append(Measurement.from_pose(cube_from_corners(self.cal, *found), t))
            except (CalibrationError, NotACube) as exc:
                if i == 0:
                    return Result(None, f"newest frame unusable: {exc}")
        if len(ms) < min(min_frames, len(shots)) or not ms:
            return Result(None, f"only {len(ms)} of {len(shots)} frames usable")
        try:
            a = aggregate(ms, correlation)
            return Result(Target(self.cal.frame, *a.xy_mm, CUBE_MM / 2, a.cov_mm2, d.conf, a.captured_mono,
                                 self.cal.calibration_id, self.cal.source, a.yaw_deg, a.yaw_sigma_deg),
                          f"ok ({len(ms)} of {len(shots)} frames)")
        except (BurstRejected, InterfaceError) as exc:
            return Result(None, str(exc))


def to_message(t: Target, request_id: str, clock: ClockMap | None, now_mono: float, transit_s: float = 0.0,
               allow_synthetic: bool = False) -> dict:
    if t.source != "physical" and not allow_synthetic:
        raise Abstain("target comes from a synthetic calibration")
    return encode(request_id, t.frame, t.calibration_id, t.captured_mono, now_mono, clock, (t.x_mm, t.y_mm), t.cov_mm2,
                  t.yaw_deg, t.yaw_sigma_deg, transit_s)
