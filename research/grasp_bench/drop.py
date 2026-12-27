"""M7: carry a held item to a bag mouth, open the gripper, judge the drop (SIM ONLY).

Run 1 of M7. The grasp is the best scripted one (``scripted_yaw_aligned``,
unchanged); this module adds what comes after the lift: a bag model, a carry
to a release pose over the mouth, an opening of the gripper at a chosen speed,
and a judgement after the item has settled.

LAYOUT IS ILLUSTRATIVE. No bag position, rim height or hoop is in the CAD
notes on any branch (RESULTS.md M6). ``DropLayout`` is a default the agent
chose so the arm can reach it (M6 reach map: rim 0.22 m, mouth ahead of the
arm base). It stands inside the pick zone, so the bag geoms are PARKED 5 m
below the floor while the item is picked and moved into place when the carry
ends (``DropSim.show_bag``). Consequence: arm contacts with the bag during the
carry itself are not seen. TODO: Bryan to measure bag mouth centre, rim height
and hoop; then set ``DropLayout`` from them.

Bag variants (agent's assumptions, not measured):
* ``hard``: rigid plate and four walls, the v2 contact settings.
* ``soft``: same geometry with a thin soft liner: contact time constant
  0.03 s (v2 hard is 0.004 s) and friction 0.8.
* ``none``: nothing under the arm; the item falls to the floor. "In the bag"
  then only means it landed inside the mouth footprint.
"""
import math
from dataclasses import dataclass, replace

import mujoco
import numpy as np

from dev_snapshot import arm_logic as al
from grasp_bench import ik
from grasp_bench import scene
from grasp_bench import scripted as sc
from grasp_bench.sim import GraspSim, HARD_FLOOR_N, HELD_DIST

PARK_Z = -5.0              # the bag body waits this far below the floor until used
CONTACT_EVERY = 2          # drop contacts are checked every 4 ms
SETTLE_S = 2.0             # seconds the item is given to come to rest
SOFT_SOLREF = (0.03, 1.0)  # thin liner: 7x softer than the v2 contacts
SOFT_FRICTION = 0.8
HARD_FRICTION = 0.5
VARIANTS = ('none', 'hard', 'soft')
# Mast (CAD, shelf_tolerance/frame.py): 20 mm post + 40 mm camera cube.
MAST_XY = (0.248, -0.1575)
CAMERA_Z = 0.627
PAIR_NAMES = ('arm', 'shelf', 'mast', 'bag', 'floor', 'litter', 'other')


@dataclass(frozen=True)
class DropLayout:
    """Bag mouth in the base_link frame (x forward, y left, z up from floor).

    ILLUSTRATIVE, not from the CAD (see module doc). ``inner`` is the clear
    mouth width, ``rim_z`` the top of the walls above the floor, ``depth`` how
    far the bag bottom is below the rim.
    """

    mouth_x: float = 0.55
    mouth_y: float = 0.0
    inner: float = 0.30
    rim_z: float = 0.22
    depth: float = 0.18
    wall: float = 0.02


@dataclass(frozen=True)
class DropParams:
    """What the sweeps vary. Defaults are the agent's, not tuned."""

    variant: str = 'hard'
    above: float = 0.04         # gripper frame height above the rim at release
    aim_dx: float = 0.0         # release point offset from the mouth centre (m, x)
    open_units_s: float = 100.0  # gripper opening speed, units per second
    open_to: float = 100.0       # gripper value after opening
    carry_deg_s: float = sc.MOVE_DEG_S  # arm joint speed during the carry (run 2)
    via_up: float = 0.0          # m: go over the mouth this much higher first (run 2)
    pitch: float = 0.0           # forced release pitch in degrees; 0 = first that solves (run 3)
    bag_early: int = 0           # 1 = the bag is in place during the carry (run 3)


def bag_geoms(layout):
    """(name, centre xyz, half sizes) of the bag's boxes at their real place."""
    h = layout.inner / 2.0
    w = layout.wall / 2.0
    z0 = layout.rim_z - layout.depth
    zc = z0 + layout.depth / 2.0
    cx, cy = layout.mouth_x, layout.mouth_y
    return [
        # The bottom is a solid slab from the floor up to the bag bottom: a
        # thin plate lets a 2 m/s item tunnel through it (found in a test).
        ('bag_plate', (cx, cy, z0 / 2.0), (h + layout.wall, h + layout.wall, z0 / 2.0)),
        ('bag_front', (cx + h + w, cy, zc), (w, h + layout.wall, layout.depth / 2)),
        ('bag_rear', (cx - h - w, cy, zc), (w, h + layout.wall, layout.depth / 2)),
        ('bag_left', (cx, cy + h + w, zc), (h, w, layout.depth / 2)),
        ('bag_right', (cx, cy - h - w, zc), (h, w, layout.depth / 2)),
    ]


def make_extra(layout, variant):
    """MjSpec callback adding the mast and (unless 'none') the parked bag."""
    def extra(spec):
        spec.worldbody.add_geom(
            name='mast_post', type=mujoco.mjtGeom.mjGEOM_BOX,
            size=[0.01, 0.01, CAMERA_Z / 2],
            pos=[MAST_XY[0], MAST_XY[1], CAMERA_Z / 2])
        spec.worldbody.add_geom(
            name='mast_camera', type=mujoco.mjtGeom.mjGEOM_BOX,
            size=[0.02, 0.02, 0.02], pos=[MAST_XY[0], MAST_XY[1], CAMERA_Z])
        if variant == 'none':
            return
        # A mocap body, not static geoms: MuJoCo fixes the bounds of static
        # geoms at compile time, so moving them later would not collide.
        fr = SOFT_FRICTION if variant == 'soft' else HARD_FRICTION
        bag = spec.worldbody.add_body(name='bag', mocap=True,
                                      pos=[0.0, 0.0, PARK_Z])
        for name, c, half in bag_geoms(layout):
            bag.add_geom(
                name=name, type=mujoco.mjtGeom.mjGEOM_BOX, size=list(half),
                pos=list(c), friction=[fr, 0.004, 0.0002],
                condim=scene.CONDIM)
    return extra


class DropSim(GraspSim):
    """GraspSim plus a bag that appears on demand and a contact log by pair."""

    def __init__(self, ep, stow, layout, variant, contact_scale=1.0):
        if variant not in VARIANTS:
            raise ValueError('variant must be one of %s' % (VARIANTS,))
        self.layout, self.variant = layout, variant
        self.logging = False        # set before the base class settles the scene
        self.pairs = {}
        self.entered = False        # item went below the rim inside the mouth
        self.part = {}
        self.unstable = False       # MuJoCo reset itself after a NaN
        self.arm_links = {}         # 'linkA|linkB' -> [peak N, count] (run 2)
        self.lost_at = None         # carry progress (0-1) when the item let go (run 2)
        super().__init__(ep, stow, contact_scale=contact_scale,
                         extra=make_extra(layout, variant))
        m = self.model
        self.part = {}
        for i in range(m.ngeom):
            self.part[i] = self._classify(i)
        self.bag_ids = [i for i, p in self.part.items() if p == 'bag']
        if variant == 'soft':
            for i in self.bag_ids:
                m.geom_solref[i] = SOFT_SOLREF

    def _classify(self, gid):
        m = self.model
        name = m.geom(gid).name or ''
        if gid == self.floor:
            return 'floor'
        if gid in self.arm_geoms:
            return 'arm'
        if name == 'litter_geom':
            return 'litter'
        if name == 'shelf':
            return 'shelf'
        if name.startswith('mast'):
            return 'mast'
        if name.startswith('bag'):
            return 'bag'
        return 'other'

    def show_bag(self):
        """Move the parked bag into place (a no-op for the 'none' variant)."""
        if self.bag_ids:
            self.data.mocap_pos[0] = (0.0, 0.0, 0.0)
            mujoco.mj_forward(self.model, self.data)

    def start_log(self):
        """Begin recording contacts by pair (carry and drop only)."""
        self.pairs = {}
        self.logging = True

    def _steps(self, n):
        m, d = self.model, self.data
        tau = self.ep.servo_lag_s
        alpha = 1.0 if tau <= 0 else self.dt / (tau + self.dt)
        for _ in range(n):
            self.cmd += alpha * (self.target - self.cmd)
            d.ctrl[:6] = self.cmd
            before = d.time
            mujoco.mj_step(m, d)
            if d.time < before:
                # MuJoCo resets the state after a NaN or huge acceleration and
                # carries on from the start pose: everything after is garbage.
                self.unstable = True
            self.step_count += 1
            if self.step_count % CONTACT_EVERY == 0:
                self._monitor()

    def _monitor(self):
        super()._monitor()
        if self.logging:
            self._log_contacts()
            self._track_entry()

    def _log_contacts(self):
        m, d = self.model, self.data
        force = np.zeros(6)
        for i in range(d.ncon):
            c = d.contact[i]
            a, b = self.part[c.geom1], self.part[c.geom2]
            key = '-'.join(sorted((a, b)))
            if c.geom1 in self.arm_geoms and c.geom2 in self.arm_geoms:
                key = 'arm-arm'
                names = sorted(
                    m.body(m.geom_bodyid[g]).name for g in (c.geom1, c.geom2))
                mujoco.mj_contactForce(m, d, i, force)
                lk = self.arm_links.setdefault('|'.join(names), [0.0, 0])
                lk[0] = max(lk[0], float(force[0]))
                lk[1] += 1
            mujoco.mj_contactForce(m, d, i, force)
            rec = self.pairs.setdefault(key, [0.0, 0.0, 0])
            rec[0] = max(rec[0], float(force[0]))
            rec[1] = max(rec[1], float(-c.dist))
            rec[2] += 1

    def _track_entry(self):
        x, y, z = self.object_pos()
        lay = self.layout
        half = lay.inner / 2.0
        inside = (abs(x - lay.mouth_x) < half and abs(y - lay.mouth_y) < half)
        if inside and z < lay.rim_z:
            self.entered = True

    def in_mouth_xy(self):
        x, y, z = self.object_pos()
        half = self.layout.inner / 2.0
        return bool(abs(x - self.layout.mouth_x) < half
                    and abs(y - self.layout.mouth_y) < half)


def release_pose_pitch(layout, params, guess=None):
    """(joint pose of 5 values, pitch in degrees) over the mouth, or (None, None).

    Tries approach pitches 90, 75, 60, 45, 30 degrees and keeps the first that
    solves; the wrist roll stays at 0 (the item is already held). Run 3:
    ``params.pitch`` above 0 tries only that pitch.
    """
    target = np.array([layout.mouth_x + params.aim_dx, layout.mouth_y,
                       layout.rim_z + params.above])
    pitches = (params.pitch,) if params.pitch else (90, 75, 60, 45, 30)
    for pitch in pitches:
        q = ik.solve(target, pitch, 0.0, guess=guess)
        if q is not None:
            return q, pitch
    return None, None


def release_pose(layout, params, guess=None):
    """Joint pose (5 values) with the gripper frame over the mouth, or None."""
    return release_pose_pitch(layout, params, guess)[0]


def carry_move(sim, pose, deg_s):
    """Joint-space move like ``Scripted._move`` that also notes when the item lets go.

    ``sim.lost_at`` becomes the progress (0 to 1, over ALL carry moves so far
    counted per move) of the first step at which the item is more than the
    held distance from the gripper site. The default speed gives the same
    commands as ``Scripted._move`` (run 1).
    """
    cur = np.array(sim.last_command(), float)
    goal = np.array(pose, float)
    goal[5] = cur[5]
    n = max(1, int(math.ceil(
        np.max(np.abs(goal[:5] - cur[:5])) / deg_s / sc.STEP_S)))
    for i in range(1, n + 1):
        sim.write(list(cur + (goal - cur) * i / n))
        sim.sleep(sc.STEP_S)
        if sim.lost_at is None:
            gap = np.linalg.norm(sim.object_pos() - sim.data.site_xpos[sim.site])
            if gap > HELD_DIST:
                sim.lost_at = round(i / n, 2)


def classify_miss(sim, over_mouth_at_release):
    """Why an item is not in the bag: a short word."""
    if not over_mouth_at_release:
        return 'released_in_wrong_place'
    if sim.entered:
        return 'bounced_out'
    return 'rolled_out'


def run_drop(sim, policy, params):
    """Grasp, carry, release, settle. Returns the stage flags and details."""
    lay = sim.layout
    out = {'route': 0, 'held_lift': 0, 'held_carry': 0, 'in_bag': 0,
           'no_hard': 0, 'miss': '', 'reason': ''}
    q_rel, out['pitch_used'] = release_pose_pitch(lay, params)
    info = policy.run(sim)
    out['reason'] = info.get('reason', '')
    if not info.get('attempted'):
        return out
    out['route'] = int(q_rel is not None)
    if q_rel is None:
        out['reason'] = 'no IK for release pose'
        return out
    sim.sleep(0.5)
    lift = sim.score()
    out['held_lift'] = int(lift['success'])
    if not lift['success']:
        return out
    sim.start_log()
    if params.bag_early:
        sim.show_bag()
    if params.via_up > 0.0:
        q_via = release_pose(lay, replace(params, above=params.above + params.via_up))
        if q_via is not None:
            carry_move(sim, list(q_via) + [0.0], params.carry_deg_s)
    carry_move(sim, list(q_rel) + [0.0], params.carry_deg_s)
    sim.show_bag()
    sim.sleep(0.3)
    carry = sim.score()
    out['held_carry'] = int(carry['success'])
    over = sim.in_mouth_xy()
    out['released_xy'] = [round(float(v), 3) for v in sim.object_pos()[:2]]
    cur = np.array(sim.last_command(), float)
    _open(sim, cur, params)
    sim.sleep(SETTLE_S)
    x, y, z = [float(v) for v in sim.object_pos()]
    out['final_xyz'] = [round(x, 3), round(y, 3), round(z, 3)]
    low = z < (lay.rim_z if sim.variant != 'none' else 0.15)
    out['in_bag'] = int(sim.in_mouth_xy() and low)
    if not out['in_bag']:
        out['miss'] = classify_miss(sim, over)
    hard = [k for k, (f, dep, n) in sim.pairs.items()
            if f > HARD_FLOOR_N and k.split('-')[0] in ('arm', 'shelf', 'mast')
            and 'bag' not in k and 'litter' not in k and 'floor' not in k]
    out['hard_pairs'] = ';'.join(sorted(hard))
    out['no_hard'] = int(not hard)
    out['lost_at'] = sim.lost_at
    out['arm_links'] = {k: [round(f, 2), n]
                        for k, (f, n) in sorted(sim.arm_links.items())}
    out['pairs'] = {k: [round(f, 2), round(dep, 4), n]
                    for k, (f, dep, n) in sorted(sim.pairs.items())}
    out['time_s'] = round(sim.clock(), 2)
    if sim.unstable:
        out.update(held_carry=0, in_bag=0, no_hard=0, miss='unstable',
                   reason='simulation unstable (MuJoCo reset)')
    return out


def _open(sim, cur, params):
    """Open the gripper from its command to ``open_to`` at the set speed."""
    dist = abs(params.open_to - cur[5])
    n = max(1, int(math.ceil(dist / params.open_units_s / sc.STEP_S)))
    goal = cur.copy()
    goal[5] = params.open_to
    for i in range(1, n + 1):
        sim.write(list(cur + (goal - cur) * i / n))
        sim.sleep(sc.STEP_S)


def stow_pose():
    return al.DEFAULT_POSES['stow']
