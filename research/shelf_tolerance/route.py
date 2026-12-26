"""Collision checking and routing for the M6 study (MuJoCo, kinematic, SIM ONLY).

The arm (official SO-101 model, jaw hulls from grasp_bench) is posed with
``mj_kinematics``/``mj_collision`` only: no dynamics, so "held" is NOT
tested here (that is M7 and grasp_bench). Frame boxes come from ``frame.py``;
a sphere of ``frame.PAYLOAD_R`` at the gripper frame stands for the held item
once the gripper has closed.
"""
import math

import mujoco
import numpy as np

from grasp_bench import ik
from grasp_bench import objects as ob
from grasp_bench import scene
from grasp_bench.baseline_dev import JOINT_MAX, JOINT_MIN
from shelf_tolerance import frame as fr

STEP_DEG = 3.0             # joint-space check spacing (assumed)
PITCHES = (90, 75, 60, 45)  # pickup approach pitches tried, like M3's reach rule
RELEASE_PITCHES = (60, 45, 30, 15, 0, -15, -30)
PICK_Z = 0.03              # gripper frame height for the floor grasp (m)
PRE_UP = 0.10              # pre-grasp height above the grasp (m)
LIFT_UP = 0.15             # lift height above the grasp (m)
RRT_ITERS = 400
SKIP_BODY = 'base'         # the arm base sits on the shelf by design


class Checker:
    """Collision checks for one frame setting (shelf height, rail height)."""

    def __init__(self, params):
        self.params = params
        boxes = [b.inflate(params.margin) for b in fr.boxes(params)]
        self.boxes = boxes
        ep = ob.sample_episode(1000, 'can_lying', 0)
        mount = (fr.MOUNT_X, 0.0, params.shelf_z)

        def extra(spec):
            for b in boxes:
                spec.worldbody.add_geom(
                    name='fr_' + b.name, type=mujoco.mjtGeom.mjGEOM_BOX,
                    size=list(b.half), pos=list(b.center),
                    contype=1, conaffinity=1, group=4)
            spec.body('gripper').add_geom(
                name='payload', type=mujoco.mjtGeom.mjGEOM_SPHERE,
                size=[fr.PAYLOAD_R, 0, 0], pos=[0, 0, 0], contype=1,
                conaffinity=1, group=4, mass=0.0)

        self.model = scene.build(ep, mount, extra=extra)
        m = self.model
        self.data = mujoco.MjData(m)
        self.jadr = [m.joint(n).qposadr[0] for n in scene.JOINTS]
        self.site = m.site('gripperframe').id
        self.frame_ids = {m.geom('fr_' + b.name).id: b.name for b in boxes}
        self.part_of = {b.name: b.part for b in boxes}
        self.payload = m.geom('payload').id
        arm = {m.body(n).id for n in scene.ARM_BODIES if n != SKIP_BODY}
        self.arm_geoms = {i for i in range(m.ngeom) if m.geom_bodyid[i] in arm
                          and i != self.payload and i not in self.frame_ids}
        # the payload sphere is on the gripper body; its own body's geoms
        # never collide with it (same body).
        self.lo = np.array(JOINT_MIN[:5], float)
        self.hi = np.array(JOINT_MAX[:5], float)
        self._mount = mount

    # -- single configuration ------------------------------------------
    def hits(self, q_deg, payload):
        """Set of frame part names touched by the pose (empty = free)."""
        m, d = self.model, self.data
        d.qpos[self.jadr[:5]] = np.radians(q_deg[:5])
        mujoco.mj_kinematics(m, d)
        mujoco.mj_collision(m, d)
        found = set()
        for i in range(d.ncon):
            c = d.contact[i]
            a, b = int(c.geom1), int(c.geom2)
            for x, y in ((a, b), (b, a)):
                if x in self.frame_ids and (
                        x != y and (y in self.arm_geoms
                                    or (payload and y == self.payload))):
                    found.add(self.frame_ids[x])
        return found

    def parts(self, names):
        return sorted({self.part_of[n] for n in names})

    # -- paths -----------------------------------------------------------
    def path_hits(self, qa, qb, payload):
        """Frame parts touched on the straight joint-space segment qa -> qb."""
        qa, qb = np.asarray(qa, float)[:5], np.asarray(qb, float)[:5]
        n = max(1, int(math.ceil(np.max(np.abs(qb - qa)) / STEP_DEG)))
        found = set()
        for i in range(n + 1):
            found |= self.hits(qa + (qb - qa) * i / n, payload)
            if found:
                break
        return found

    def rrt_connect(self, qa, qb, rng, iters=RRT_ITERS):
        """Joint-space RRT-Connect with payload. Path (list of q) or None."""
        qa, qb = np.asarray(qa, float)[:5], np.asarray(qb, float)[:5]
        if self.hits(qa, True) or self.hits(qb, True):
            return None
        if not self.path_hits(qa, qb, True):
            return [qa, qb]
        trees = [([qa], [-1]), ([qb], [-1])]
        for it in range(iters):
            i = it % 2
            t, par = trees[i]
            o, opar = trees[1 - i]
            rnd = self.lo + (self.hi - self.lo) * rng.random(5)
            j = int(np.argmin([np.linalg.norm(q - rnd) for q in t]))
            new = self._extend(t[j], rnd)
            if new is None:
                continue
            t.append(new)
            par.append(j)
            k = int(np.argmin([np.linalg.norm(q - new) for q in o]))
            if not self.path_hits(o[k], new, True):
                pi = _trace(t, par, len(t) - 1)     # own root .. new
                po = _trace(o, opar, k)             # other root .. o[k]
                return pi + po[::-1] if i == 0 else po + pi[::-1]
        return None

    def _extend(self, q, target, step=15.0):
        d = target - q
        n = np.linalg.norm(d)
        new = target if n <= step else q + d / n * step
        new = np.clip(new, self.lo, self.hi)
        if self.path_hits(q, new, True):
            return None
        return new


def _trace(tree, parents, idx):
    out = []
    while idx != -1:
        out.append(tree[idx])
        idx = parents[idx]
    return out[::-1]          # root first


# --- the study -----------------------------------------------------------
def _pan_guess(x, y):
    """Pan (deg) that points at (x, y): the model's +pan turns toward -y."""
    return -math.degrees(math.atan2(y, x - fr.MOUNT_X))


def _solve(target, pitch, roll, guess=None):
    return ik.solve(target, pitch, roll, guess=guess)


def pick_plan(shelf_z, x, y):
    """(pitch, q_pre, q_grasp, q_lift) for a floor point, or None. IK only."""
    old = scene.MOUNT
    scene.MOUNT = (fr.MOUNT_X, 0.0, shelf_z)
    try:
        g = [_pan_guess(x, y), 60, 20, 10]
        for pitch in PITCHES:
            qg = _solve([x, y, PICK_Z], pitch, 0, guess=g)
            if qg is None:
                continue
            qp = _solve([x, y, PICK_Z + PRE_UP], pitch, 0, guess=qg)
            ql = _solve([x, y, PICK_Z + LIFT_UP], pitch, 0, guess=qg)
            if qp is not None and ql is not None:
                return pitch, qp, qg, ql
        return None
    finally:
        scene.MOUNT = old


def release_poses(chk, targets):
    """Collision-free release poses (with payload) for a list of points.

    Skips points beyond the pan limit before running IK. Returns a list of
    (target, pitch, q) and the number of points that had an IK solution.
    """
    old = scene.MOUNT
    scene.MOUNT = (fr.MOUNT_X, 0.0, chk.params.shelf_z)
    out, solved = [], 0
    try:
        for (x, y, z) in targets:
            pan = _pan_guess(x, y)
            if abs(pan) > JOINT_MAX[0]:
                continue
            got = False
            for pitch in RELEASE_PITCHES + (90, 75):
                q = _solve([x, y, z], pitch, 0, guess=[pan, 40, 40, 0])
                if q is None:
                    continue
                got = True
                if not chk.hits(q, True):
                    out.append(((x, y, z), pitch, np.array(q, float)))
                    break
            solved += got
    finally:
        scene.MOUNT = old
    return out, solved


def route(chk, plan, rel, rng, x, y):
    """One pickup-to-bag request through the four stages. ``plan`` from
    ``pick_plan`` (or None), ``rel`` from ``release_poses``."""
    p = chk.params
    res = fr.RouteResult(round(p.shelf_z * 1000, 1), p.rail_top_z, x, y)
    if plan is None:
        res.failed_step, res.contacts = 'pickup', 'no IK'
        return res
    pitch, qp, qg, ql = plan
    res.pitch = pitch
    hit = chk.hits(qp, False) | chk.hits(qg, False) | chk.path_hits(qp, qg, False)
    if hit:
        res.failed_step, res.contacts = 'pickup', ' '.join(chk.parts(hit))
        return res
    hit = chk.hits(ql, True) | chk.path_hits(qg, ql, True)
    if hit:
        res.failed_step, res.contacts = 'lift', ' '.join(chk.parts(hit))
        return res
    if not rel:
        res.failed_step, res.contacts = 'release', 'no free release pose'
        return res
    order = sorted(rel, key=lambda r: float(np.linalg.norm(r[2][:5] - np.asarray(ql)[:5])))
    for target, rp, q in order[:4]:
        path = chk.rrt_connect(ql, q, rng)
        if path is not None:
            res.ok, res.release = True, target
            return res
    res.failed_step, res.contacts = 'travel', 'no route found'
    return res
