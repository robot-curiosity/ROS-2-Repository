"""Starting state for simulated arms, so simulation never needs the servo bus."""
from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path

from .config import JOINT_ORDER

# Made-up round numbers, not a reading of any arm: never use them to command hardware. For a real
# arm's limits pass a servo_dump file (it stays outside the repository).
NOMINAL = {n: {"id": i + 1, "min_angle_limit": lo, "max_angle_limit": hi, "present_position": p}
           for i, (n, lo, hi, p) in enumerate([
               ("shoulder_pan", 700, 3400, 2048), ("shoulder_lift", 850, 3250, 2048), ("elbow_flex", 850, 3050, 1500),
               ("wrist_flex", 850, 3200, 1800), ("wrist_roll", 0, 4095, 2048), ("gripper", 1800, 3200, 1800)])}


@dataclass(frozen=True)
class SimState:
    snapshots: dict
    source: str

    @property
    def pose(self) -> dict[str, int]:
        return {n: self.snapshots[n]["present_position"] for n in JOINT_ORDER}


def load_state(path: str | Path | None) -> SimState:
    """The nominal state, or one from a servo_dump-format JSON file."""
    if path is None:
        return SimState(NOMINAL, "nominal (made up, not an arm reading)")
    servos = json.loads(Path(path).read_text())["servos"]
    if set(servos) != set(JOINT_ORDER):
        raise ValueError(f"{path}: need exactly the joints {JOINT_ORDER}")
    for n, s in servos.items():
        if not all(type(s.get(k)) is int for k in ("min_angle_limit", "max_angle_limit", "present_position")):
            raise ValueError(f"{path}: {n} is missing integer limits or position")
    return SimState(servos, f"file {path}")
