"""Encoder ticks <-> joint angles, and the joint calibration file.

    angle_rad = sign * (ticks - zero_ticks) * 2*pi / 4096

`zero_ticks` is the tick reading at the URDF (so101_new_calib) zero of that joint;
`sign` maps servo direction to the URDF axis. Soft limits are tick bounds (inside
the servo's own EEPROM angle limits) that no command may leave.

The gripper is represented as an `open_fraction` in [0, 1] (0 = closed_ticks,
1 = open_ticks), never as a URDF angle, because its URDF zero is not measured.

Calibration provenance is explicit: a file produced from EEPROM values alone is
marked `validated: false` per joint and planning refuses to run live on it.
"""
from __future__ import annotations

import json
import math
import time
from dataclasses import asdict, dataclass
from pathlib import Path

from .config import ARM_JOINTS, JOINT_ORDER

TICKS_PER_REV = 4096
RAD_PER_TICK = 2 * math.pi / TICKS_PER_REV


@dataclass
class JointCal:
    name: str
    id: int
    zero_ticks: float
    sign: int
    min_ticks: int
    max_ticks: int
    validated: bool = False
    note: str = ""

    def to_rad(self, ticks: float) -> float:
        return self.sign * (ticks - self.zero_ticks) * RAD_PER_TICK

    def to_ticks(self, rad: float) -> int:
        return int(round(self.zero_ticks + self.sign * rad / RAD_PER_TICK))

    def in_bounds(self, ticks: int) -> bool:
        return self.min_ticks <= ticks <= self.max_ticks


@dataclass
class GripperCal:
    id: int
    closed_ticks: int
    open_ticks: int
    validated: bool = False
    note: str = ""

    def to_fraction(self, ticks: float) -> float:
        return (ticks - self.closed_ticks) / (self.open_ticks - self.closed_ticks)

    def to_ticks(self, fraction: float) -> int:
        f = min(max(fraction, 0.0), 1.0)
        return int(round(self.closed_ticks + f * (self.open_ticks - self.closed_ticks)))


@dataclass
class ArmCalibration:
    joints: dict[str, JointCal]
    gripper: GripperCal
    source: str
    created: str

    @property
    def fully_validated(self) -> bool:
        return all(j.validated for j in self.joints.values()) and self.gripper.validated

    def ticks_to_q(self, ticks: dict[str, int]) -> list[float]:
        return [self.joints[n].to_rad(ticks[n]) for n in ARM_JOINTS]

    def q_to_ticks(self, q) -> dict[str, int]:
        return {n: self.joints[n].to_ticks(float(v)) for n, v in zip(ARM_JOINTS, q)}

    def check_ticks(self, ticks: dict[str, int]) -> list[str]:
        errs = []
        for n, t in ticks.items():
            if n == "gripper":
                lo, hi = sorted((self.gripper.closed_ticks, self.gripper.open_ticks))
                if not lo <= t <= hi:
                    errs.append(f"gripper {t} outside [{lo},{hi}]")
            elif not self.joints[n].in_bounds(t):
                j = self.joints[n]
                errs.append(f"{n} {t} outside soft limits [{j.min_ticks},{j.max_ticks}]")
        return errs

    def save(self, path: str | Path) -> None:
        d = {"source": self.source, "created": self.created,
             "joints": {k: asdict(v) for k, v in self.joints.items()}, "gripper": asdict(self.gripper)}
        Path(path).write_text(json.dumps(d, indent=1))

    @staticmethod
    def load(path: str | Path) -> ArmCalibration:
        d = json.loads(Path(path).read_text())
        joints = {k: JointCal(**v) for k, v in d["joints"].items()}
        if list(joints) != ARM_JOINTS:
            raise ValueError(f"calibration joints {list(joints)} != {ARM_JOINTS}")
        return ArmCalibration(joints, GripperCal(**d["gripper"]), d["source"], d["created"])


def hypothesis_from_eeprom(snapshots: dict[str, dict], margin_ticks: int = 40) -> ArmCalibration:
    """Candidate calibration from the servos' existing (lerobot-style) EEPROM limits.

    lerobot maps degrees as (raw - (min+max)/2) * 360/4095 with drive_mode 0, and the
    upstream so101_new_calib URDF is built for that convention. This is therefore a
    *hypothesis* to be checked against the physical arm, never a measurement.
    """
    joints = {}
    for n in ARM_JOINTS:
        s = snapshots[n]
        lo, hi = s["min_angle_limit"], s["max_angle_limit"]
        joints[n] = JointCal(n, s["id"], (lo + hi) / 2.0, +1, lo + margin_ticks, hi - margin_ticks,
                             False, "zero=(EEPROM min+max)/2, sign=+1: UNVERIFIED hypothesis")
    g = snapshots["gripper"]
    grip = GripperCal(g["id"], g["min_angle_limit"] + margin_ticks // 2, g["max_angle_limit"] - margin_ticks,
                      False, "closed~EEPROM min, open~EEPROM max: UNVERIFIED")
    assert list(joints) + ["gripper"] == JOINT_ORDER
    return ArmCalibration(joints, grip, "eeprom-hypothesis", time.strftime("%Y-%m-%dT%H:%M:%S%z"))
