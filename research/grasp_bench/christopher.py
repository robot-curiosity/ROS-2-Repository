"""Christopher's mask planner as a grasp_bench method (M4, SIM ONLY).

His planner (``research/christopher_port``, ported from branch
``christopher/geometry-grasping``) takes a binary 256 x 256 top-down mask on a
1 mm grid and returns a grasp point, a closing axis and a width. Here the mask
is drawn from the TRUE object footprint (a perfect segmentation, which our
detector does not give: it gives a box) shifted to the position estimate, so
the case's position error enters the way it does for every other method.

The planner picks WHERE and at what closing angle. The motion is the same
tuned ``yaw_aligned`` executor as ours (``scripted.Scripted``: same IK, same
approach, same open height and close), because his own controller is written
for a table level with the arm base and cannot reach a floor 0.2 m lower
without redoing it. That isolates the planner; it is not "his whole system in
our sim".

His retry logic is kept: after an attempt that closed on nothing the planner is
asked again with the earlier choices as history (``runtime.diverse``); an
attempt that ends with the jaws not fully closed stops the trial
("stop_unverified" in his code). The bench's own rule decides whether the
object is still in a state that allows a retry.

Window: his grid is fixed at x 0.107-0.363 m. Our pick zone starts nearer the
arm base, so the 256 window is centred on the estimate instead (the pixel
offset is added back); nothing else about the grid changes.
"""
import json
import math
from dataclasses import replace

import cv2
import numpy as np

from christopher_port import runtime as rt
from grasp_bench import export as ex
from grasp_bench import objects as ob
from grasp_bench import scene
from grasp_bench import scripted

GRID = 256
CENTRE = 128
EMPTY_GRIP = 3.0        # gripper units: closed on nothing reads about 0
# His MaskSession accepts only this window (arm base frame, m).
HIS_X = (0.14, 0.33)
HIS_ABS_Y = 0.095


def footprint(spec, yaw):
    """(kind, half_length, half_width, axis_rad) of the top-down silhouette."""
    if spec.kind == 'sphere' or (spec.kind == 'cylinder' and not spec.lying):
        return 'circle', spec.size[0], spec.size[0], 0.0
    if spec.kind == 'cylinder':
        return 'rect', spec.size[1], spec.size[0], yaw + math.pi / 2
    return 'rect', spec.size[0], spec.size[1], yaw


def render(spec, yaw, ax_m, ay_m):
    """Binary mask (256 x 256, 1 mm) of the object centred on (ax, ay).

    Returns ``(mask, col0, row0)``: pixel (col, row) is arm-base metres
    ``((col + col0) / 1000, (row + row0) / 1000)``.
    """
    col0 = int(round(ax_m * 1000)) - CENTRE
    row0 = int(round(ay_m * 1000)) - CENTRE
    cx = ax_m * 1000 - col0
    cy = ay_m * 1000 - row0
    mask = np.zeros((GRID, GRID), np.uint8)
    kind, half_l, half_w, axis = footprint(spec, yaw)
    if kind == 'circle':
        cv2.circle(mask, (int(round(cx)), int(round(cy))),
                   int(round(half_l * 1000)), 1, -1)
    else:
        u = np.array([math.cos(axis), math.sin(axis)])
        v = np.array([-u[1], u[0]])
        pts = [np.array([cx, cy]) + 1000 * (sl * half_l * u + sw * half_w * v)
               for sl, sw in ((1, 1), (1, -1), (-1, -1), (-1, 1))]
        cv2.fillPoly(mask, [np.rint(pts).astype(np.int32)], 1)
    return mask, col0, row0


class MaskPlanner(scripted.Scripted):
    """His planner chooses point and closing axis, our executor moves."""

    def __init__(self, params=None):
        base = scripted.load_tuned('yaw_aligned').p
        super().__init__('yaw_aligned', dict(base, **(params or {})))
        self.name = 'christopher_mask'
        self.history = []
        self.stopped = False
        self._target = None

    def target_xy(self, ep):
        return self._target

    def propose(self, ep):
        """(x, y, closing_deg, width_mm, memory) in base_link, or None."""
        ax = ep.est_x - scene.MOUNT[0]
        mask, col0, row0 = render(ep.spec, ep.yaw, ax, ep.est_y)
        out = rt.decide([mask], self.history)
        if out is None:
            return None
        g, memory = out
        x = (g.xy[0] + col0) / 1000 + scene.MOUNT[0]
        y = (g.xy[1] + row0) / 1000
        return x, y, g.yaw, g.width, memory

    def run(self, sim):
        if self.stopped:
            return {'attempted': 0, 'reason': 'stop_unverified'}
        got = self.propose(sim.ep)
        if got is None:
            return {'attempted': 0, 'reason': 'no proposal from mask'}
        x, y, yaw_deg, width, memory = got
        self._target = (x, y)
        self.closing_deg = yaw_deg
        info = super().run(sim)
        info['plan_width_mm'] = round(width, 1)
        info['plan_yaw_deg'] = round(yaw_deg, 1)
        if info.get('attempted'):
            if sim.read()[-1] <= EMPTY_GRIP:     # closed on nothing: look again
                self.history.append(memory)
            else:
                self.stopped = True
        return info


def make(variant):
    """``christopher_mask`` (the only variant now)."""
    if variant != 'mask':
        raise SystemExit('unknown christopher variant %r' % variant)
    return MaskPlanner()


# --- small-litter case set ---------------------------------------------------
SMALL_SEED0 = 4000
SMALL_WIDTH_MM = (18, 22, 26, 30)
SMALL_LENGTH_MM = (32, 38, 44)
SMALL_HEIGHT_MM = (18, 24, 30)
SMALL_MU = (0.55, 0.85, 1.2)


def small_case(seed, reach):
    """One small-box case (dict) or None when the reach test fails.

    Sizes, mass and friction follow his ``world.library`` (box kind); pose,
    floor friction, servo lag and torque follow ours, since the case is run in
    our sim. His set had no unequal draws of the yaw (360 degrees), ours is
    uniform too.
    """
    rng = np.random.default_rng([seed, 4343])
    w = int(rng.choice(SMALL_WIDTH_MM))
    n = int(rng.choice(SMALL_LENGTH_MM))
    h = int(rng.choice(SMALL_HEIGHT_MM))
    mass = float(rng.uniform(5, 32)) / 1000
    mu = float(rng.choice(SMALL_MU))
    x = float(rng.uniform(*ob.ZONE_X))
    y = float(rng.uniform(-ob.ZONE_ABS_Y, ob.ZONE_ABS_Y))
    yaw = float(rng.uniform(-math.pi, math.pi))
    floor_mu = float(rng.uniform(0.4, 1.0))
    lag = float(rng.uniform(0.0, 0.12))
    torque = float(rng.uniform(0.7, 1.0))
    angle = float(rng.uniform(-math.pi, math.pi))
    frames = [float(a) for a in rng.uniform(-math.pi, math.pi, 5)]
    if not reach(x, y):
        return None
    half = (n / 2000, w / 2000, h / 2000)       # long side along x
    nominal = ob.OBJECTS['small_box']
    spec = replace(nominal, size=half, mass=mass)
    return {
        'id': '', 'seed': seed, 'reachable': True,
        'object': {
            'bench_name': 'small_box', 'type': 'other',
            'orientation': 'unknown', 'size_m': [n / 1000, w / 1000, h / 1000],
            'half_size_m': [round(v, 5) for v in half],
            'size_scale': 1.0, 'mass_kg': round(mass, 6),
            'friction': mu,
            'true_xyz_m': ex.to_arm_frame([x, y, spec.rest_z]),
            'true_xy_base_link': [round(x, 5), round(y, 5)],
            'yaw_rad': round(yaw, 5),
            'long_axis_rad': round(ex.wrap_pi(yaw), 5)},
        'floor_friction': round(floor_mu, 4), 'servo_lag_s': round(lag, 4),
        'torque_scale': round(torque, 4),
        'error': {'angle_rad': round(angle, 5),
                  'frame_angles_rad': [round(a, 5) for a in frames]}}


def make_small(n=150, reach=None):
    """The small case list (reachable only), ids s000..."""
    from grasp_bench import cases as cs
    reach = reach or cs.reachable
    out, seed = [], SMALL_SEED0
    while len(out) < n:
        c = small_case(seed, reach)
        seed += 1
        if c is not None:
            c['id'] = 's%03d' % len(out)
            out.append(c)
    return out


def write_small(path, n=150):
    """Write the small case file (same schema as the common set)."""
    from grasp_bench import cases as cs
    doc = cs.document(make_small(n), '%d small reachable cases (M4), SIM ONLY' % n)
    with open(path, 'w', encoding='utf-8') as fh:
        json.dump(doc, fh, indent=1)
        fh.write('\n')
    return path
