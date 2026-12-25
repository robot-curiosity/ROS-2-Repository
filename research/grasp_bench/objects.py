"""Litter objects for grasp_bench and their randomization (pure Python/numpy).

All sizes, masses and frictions are typical values written down by the agent,
NOT measured from the litter Bryan will meet. Everything here is an
approximation by a rigid primitive (see ``NOTE`` per object). SIM ONLY.
"""
from dataclasses import dataclass, replace
import math

import numpy as np

TUNE_SEEDS = tuple(range(1000, 1020))
TEST_SEEDS = tuple(range(2000, 2020))
POSITION_ERRORS_CM = (0, 1, 2, 3)

# Pick zone and lateral range the detector can hand over (base_link frame).
ZONE_X = (0.35, 0.56)      # STATE.md pick zone
ZONE_ABS_Y = 0.20          # dev accepts up to 0.30; 0.20 is the agent's choice


@dataclass(frozen=True)
class ObjectSpec:
    """Nominal object. ``kind`` is a MuJoCo primitive: cylinder, box, sphere.

    size is the MuJoCo half-size triple for that primitive. ``lying`` objects
    are cylinders whose axis is horizontal; ``rest_z`` is the height of the
    object centre above the floor when it rests on it.
    """

    name: str
    kind: str
    size: tuple
    mass: float
    lying: bool
    note: str

    @property
    def rest_z(self):
        if self.kind == 'sphere':
            return self.size[0]
        if self.kind == 'cylinder':
            return self.size[0] if self.lying else self.size[1]
        return self.size[2]

    def grasp_widths(self):
        """Widths (m) of the object across which the jaws could close.

        The gripper closes in a horizontal plane for a top-down grasp, so
        the candidate widths are the horizontal extents. The smallest
        horizontal extent is the easiest, the largest the hardest.
        """
        if self.kind == 'sphere':
            return (2 * self.size[0],)
        if self.kind == 'cylinder':
            r, hl = self.size[0], self.size[1]
            return (2 * r, 2 * hl) if self.lying else (2 * r,)
        return (2 * self.size[0], 2 * self.size[1])


# Half sizes. 330 ml can: 66 mm diameter, 115 mm tall (355 ml: 122 mm).
OBJECTS = {
    'can_upright': ObjectSpec(
        'can_upright', 'cylinder', (0.033, 0.0605), 0.0135, False,
        'empty 355 ml drink can standing, rigid cylinder'),
    'can_lying': ObjectSpec(
        'can_lying', 'cylinder', (0.033, 0.0605), 0.0135, True,
        'empty 355 ml can on its side, rigid cylinder, random yaw'),
    'can_crushed': ObjectSpec(
        'can_crushed', 'box', (0.045, 0.027, 0.0175), 0.0120, False,
        'stomped can approximated by a 90 x 54 x 35 mm rigid box'),
    'bottle_lying': ObjectSpec(
        'bottle_lying', 'cylinder', (0.032, 0.1025), 0.030, True,
        '0.5 L PET bottle on its side, rigid 64 mm x 205 mm cylinder '
        '(no neck taper, no deformation)'),
    'paper_cup': ObjectSpec(
        'paper_cup', 'cylinder', (0.040, 0.047), 0.012, False,
        'paper cup, frustum approximated by a 80 mm x 94 mm cylinder'),
    'paper_ball': ObjectSpec(
        'paper_ball', 'sphere', (0.035,), 0.008, False,
        'crumpled paper, rigid 70 mm sphere'),
    'flat_wrapper': ObjectSpec(
        'flat_wrapper', 'box', (0.060, 0.040, 0.002), 0.003, False,
        'flat wrapper approximated by a 120 x 80 x 4 mm rigid plate; real '
        'ones bend, so this is the pessimistic rigid case'),
}
OBJECT_NAMES = tuple(OBJECTS)
# M4: small litter like Christopher's boxes (18-30 x 32-44 x 18-30 mm, 5-32 g).
# Registered AFTER OBJECT_NAMES on purpose: it is used only by the small case
# set (``research/cases/small_150_reachable.json``), never by the 7-object
# loops, so no v2 episode changes. Half sizes are per case (``half_size_m``).
OBJECTS['small_box'] = ObjectSpec(
    'small_box', 'box', (0.019, 0.012, 0.012), 0.015, False,
    'small rigid box, long side along x; sizes drawn per case')


@dataclass(frozen=True)
class Episode:
    """Everything random about one episode (so a seed reproduces it)."""

    seed: int
    spec: ObjectSpec           # after size and mass randomization
    x: float                   # true object position in base_link (m)
    y: float
    yaw: float                 # rad
    obj_friction: float
    floor_friction: float
    servo_lag_s: float         # first-order lag on every joint command
    torque_scale: float        # multiplies every joint force limit
    mass_scale: float
    err_cm: int
    est_dx: float              # error the gripper "sees" (m), est = true + d
    est_dy: float
    # M3 (defaults keep every v2 episode unchanged): error magnitude in metres
    # when it is not a whole number of cm, how it was drawn, and the frames
    # averaged. A common-set case id replaces the err/seed trial id.
    err_m: float = -1.0
    err_form: str = 'per_trial'
    frames: int = 1
    case_id: str = ''

    @property
    def error_m(self):
        """Position error magnitude per estimate (m, before any averaging)."""
        return self.err_cm / 100.0 if self.err_m < 0 else self.err_m

    @property
    def est_x(self):
        return self.x + self.est_dx

    @property
    def est_y(self):
        return self.y + self.est_dy


def sample_episode(seed, name, err_cm):
    """Draw one randomized episode. Same (seed, name, err_cm) -> same result."""
    rng = np.random.default_rng([seed, OBJECT_NAMES.index(name), int(err_cm)])
    spec = OBJECTS[name]
    size_scale = float(rng.uniform(0.9, 1.1))
    size = tuple(s * size_scale for s in spec.size)
    # Mostly empty litter, sometimes with something left inside.
    mass_scale = float(np.exp(rng.uniform(math.log(0.8), math.log(1.5))))
    if name.startswith('can') and rng.random() < 0.2:
        mass_scale = float(rng.uniform(3.0, 10.0))     # part full can
    spec = replace(spec, size=size, mass=spec.mass * size_scale ** 3 * mass_scale)
    x = float(rng.uniform(*ZONE_X))
    y = float(rng.uniform(-ZONE_ABS_Y, ZONE_ABS_Y))
    yaw = float(rng.uniform(-math.pi, math.pi))
    obj_friction = float(rng.uniform(0.3, 1.2))
    floor_friction = float(rng.uniform(0.4, 1.0))
    servo_lag = float(rng.uniform(0.0, 0.12))
    torque_scale = float(rng.uniform(0.7, 1.0))
    ang = float(rng.uniform(0, 2 * math.pi))
    err = err_cm / 100.0
    return Episode(seed, spec, x, y, yaw, obj_friction, floor_friction,
                   servo_lag, torque_scale, mass_scale, int(err_cm),
                   err * math.cos(ang), err * math.sin(ang))
