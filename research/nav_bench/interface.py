"""The one file a navigation method has to implement (nav_bench v2).

A method sees only what the real robot sees: wheel odometry, the filtered
sonar ranges, the detector's JSON target and the arm status. It never sees
the true pose, the obstacles or the litter list.

Frames: the odometry frame has its origin at the robot's start pose and x
along the start heading, like the real ``odom`` frame. base_link is x forward,
y left. Metres, radians, seconds.
"""
from dataclasses import dataclass, field
from typing import Dict, Optional, Tuple

# Sonar names in the order of trash_vision.ultrasonic_logic.SENSOR_NAMES.
FRONT = ('front_1', 'front_2')      # left to right
REAR = ('rear_1', 'rear_2')
LEFT = ('left_1', 'left_2')         # front to back
RIGHT = ('right_1', 'right_2')      # front to back
SONAR_NAMES = FRONT + REAR + LEFT + RIGHT


@dataclass
class EpisodeInfo:
    """What a method is told once, before the episode starts."""

    search_area: Tuple[float, float, float, float]  # xmin, xmax, ymin, ymax
    duration_s: float                # episode length
    rate_hz: float                   # how often step() is called
    pick_zone: Tuple[float, float]   # x range ahead of base_link (m)
    sonar_names: Tuple[str, ...] = SONAR_NAMES
    camera: object = None            # trash_vision.ground_projection.CameraModel
    # None = no map (the real situation today). R18 may pass a drawn map.
    prior_map: Optional[object] = None
    layout: str = ''                 # scenario name, for logs only
    # R20: surveyed floor tags [(id, x, y)] in the odom frame, or None.
    tags: Optional[list] = None


@dataclass
class Observation:
    """What a method gets every call of step()."""

    t: float
    odom: Tuple[float, float, float]            # x, y, yaw in the odom frame
    sonar: Dict[str, float]                     # latest filtered range (m)
    sonar_stamp: Dict[str, float]               # when each sensor last updated
    target: Optional[dict] = None               # detector JSON dict or None
    target_stamp: Optional[float] = None        # when it was received
    arm_busy: bool = False
    # R20: gyro, GPS, tag and VO readings; None unless the method asks for
    # them (``needs_sensors = True``), see nav_bench/sensors.py.
    extras: Optional[dict] = None


@dataclass
class Action:
    """Velocity command plus an optional arm request."""

    linear: float = 0.0              # m/s, base_link x
    angular: float = 0.0             # rad/s, CCW +
    arm_action: Optional[str] = None  # 'pick', 'deposit' or 'stow'
    info: dict = field(default_factory=dict)  # ignored by the sim, for logs


class Method:
    """Base class. Override ``reset``, ``step`` and ``arm_result``."""

    name = 'method'

    def reset(self, info: EpisodeInfo, rng) -> None:
        """Start a new episode. ``rng`` is a numpy Generator for the method."""

    def step(self, obs: Observation) -> Action:
        """Return the command for this tick."""
        raise NotImplementedError

    def arm_result(self, success: bool, now: float, action: str) -> None:
        """The arm finished ``action`` ('pick', 'deposit', 'stow')."""
