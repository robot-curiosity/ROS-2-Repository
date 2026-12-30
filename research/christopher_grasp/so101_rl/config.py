from pathlib import Path
from dataclasses import dataclass, asdict

ROOT = Path(__file__).resolve().parents[1]
MODEL_REVISION = '141aea7bcac2744d92998e30268c413202a56f96'
JOINTS = ('shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper')


@dataclass
class TaskConfig:
    timestep: float = 0.002
    frame_skip: int = 10
    horizon: int = 300
    object_x: float = 0.25
    object_y: float = 0.0
    position_jitter: float = 0.004
    table_z: float = 0.0
    object_halfsize: float = 0.012
    object_mass: float = 0.025
    cartesian_step: float = 0.004

    def dict(self):
        return asdict(self)
