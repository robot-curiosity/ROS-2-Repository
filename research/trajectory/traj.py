"""R8: four ways to generate an arm trajectory, and how to judge them (SIM ONLY).

Methods (all share one peak joint speed limit, see ``profiles``):

``joint_stepped``  joint interpolation at constant speed (what dev and the R4
                   mover do).
``joint_minjerk``  the same joint path with a minimum-jerk time profile.
``cartesian_minjerk``  the gripper frame follows a straight line (position
                   and pitch interpolated, IK at ``LINE_STEPS`` points,
                   spline through them), minimum-jerk time. No line = the IK
                   failed or a joint jumped more than ``MAX_JUMP_DEG``.
``rrt_minjerk``    the joint path if it is free; if the frame, shelf or mast
                   blocks it, RRT-Connect (collision checked, 400 iterations)
                   plus random shortcutting, then spline and minimum jerk.

Judged by (kinematic MuJoCo model, no contact dynamics): duration, peak speed
/ acceleration / jerk, gripper path length and its deviation from the
straight start-end line, collisions and smallest clearance to the frame boxes
(simplified frame, ``shelf_tolerance.frame``), and the joint torque that
``mj_inverse`` says the motion needs (the model's inertia and damping, an
ASSUMED 0.35 kg item on the gripper during the carry).
"""
import contextlib
import math
import time

import mujoco
import numpy as np

from grasp_bench import ik
from grasp_bench import scene
from shelf_tolerance import frame as fr
from shelf_tolerance import route as rt
from trajectory import profiles as pf

VMAX_DEG_S = 30.0       # dev's arm move speed (robot.yaml), as in R4
LINE_STEPS = 12         # IK points on a Cartesian line
LINE_TOL_M = 0.001      # IK tolerance on a line point (ik default 0.004 adds wiggle)
MAX_JUMP_DEG = 25.0     # joint change between two neighbouring line points
PAYLOAD_KG = 0.35       # ASSUMED mass of a full can in the gripper (carry only)
NEAR_M = 0.01           # "near miss": closer than this to a frame box
DIST_MAX = 0.10         # clearance is not measured beyond this (m)
METHODS = ('joint_stepped', 'joint_minjerk', 'cartesian_minjerk', 'rrt_minjerk')


@contextlib.contextmanager
def mount_for(shelf_z):
    """Point ``scene.MOUNT`` (used by ``ik``) at the shelf for the block."""
    old = scene.MOUNT
    scene.MOUNT = (fr.MOUNT_X, 0.0, shelf_z)
    try:
        yield
    finally:
        scene.MOUNT = old


class Judge:
    """Kinematic and inverse-dynamics measurements for one frame layout."""

    def __init__(self, params):
        # margin 0: clearance and contacts are against the exact boxes
        self.chk = rt.Checker(fr.FrameParams(
            shelf_z=params.shelf_z, rail_top_z=params.rail_top_z,
            rail_x=params.rail_x, hoop_rise=params.hoop_rise, margin=0.0))
        m = self.chk.model
        self.m = m
        self.d = mujoco.MjData(m)
        self.dof = [int(m.joint(n).dofadr[0]) for n in scene.JOINTS[:5]]
        self.grip_body = m.body('gripper').id
        self.frame_geoms = sorted(self.chk.frame_ids)
        self.fromto = np.zeros(6)

    # -- one pose ------------------------------------------------------------
    def _pose(self, q_deg):
        d = self.d
        d.qpos[self.chk.jadr[:5]] = np.radians(q_deg[:5])
        mujoco.mj_kinematics(self.m, d)

    def tool(self, q_deg):
        self._pose(q_deg)
        return self.d.site_xpos[self.chk.site].copy()

    def clearance(self, q_deg, payload):
        """(frame, shelf): smallest distance (m) from the arm (and payload)
        to the bin/rail/hoop/mast boxes, and to the shelf, capped at
        DIST_MAX; negative = penetration. The shelf is separate because the
        arm's own shoulder sits a fixed few cm above it by design."""
        self._pose(q_deg)
        geoms = set(self.chk.arm_geoms)
        if payload:
            geoms.add(self.chk.payload)
        best = {'frame': DIST_MAX, 'shelf': DIST_MAX}
        for b in self.frame_geoms:
            key = 'shelf' if self.chk.part_of[self.chk.frame_ids[b]] == 'shelf' else 'frame'
            for a in geoms:
                dist = mujoco.mj_geomDistance(self.m, self.d, a, b, DIST_MAX, self.fromto)
                if dist < best[key]:
                    best[key] = dist
        return best['frame'], best['shelf']

    # -- a trajectory ----------------------------------------------------------
    def torque(self, q, qd, qdd, carry):
        """Peak |tau| over the arm joints (N m): total, and the part beyond
        holding the same poses still (the dynamic part)."""
        m, d = self.m, self.d
        mass0 = m.body_mass[self.grip_body]
        if carry:
            m.body_mass[self.grip_body] = mass0 + PAYLOAD_KG
        peak_tot = peak_dyn = 0.0
        flags = m.opt.disableflags
        # no contact or limit forces: only what the motion itself needs
        m.opt.disableflags = flags | mujoco.mjtDisableBit.mjDSBL_CONTACT \
            | mujoco.mjtDisableBit.mjDSBL_LIMIT
        try:
            for k in range(len(q)):
                d.qpos[self.chk.jadr[:5]] = np.radians(q[k])
                d.qvel[self.dof] = np.radians(qd[k])
                d.qacc[self.dof] = np.radians(qdd[k])
                mujoco.mj_inverse(m, d)
                tau = np.array([d.qfrc_inverse[i] for i in self.dof])
                d.qvel[self.dof] = 0.0
                d.qacc[self.dof] = 0.0
                mujoco.mj_inverse(m, d)
                tau0 = np.array([d.qfrc_inverse[i] for i in self.dof])
                peak_tot = max(peak_tot, float(np.max(np.abs(tau))))
                peak_dyn = max(peak_dyn, float(np.max(np.abs(tau - tau0))))
        finally:
            m.opt.disableflags = flags
            m.body_mass[self.grip_body] = mass0
            d.qvel[:] = 0.0
            d.qacc[:] = 0.0
        return peak_tot, peak_dyn

    def evaluate(self, q, t, qd, qdd, qddd, payload, carry):
        """Metrics dict for sampled joint trajectory ``q`` (deg)."""
        lim_lo, lim_hi = self.chk.lo, self.chk.hi
        sm = pf.smoothness(t, qd, qdd, qddd)
        tip = np.array([self.tool(row) for row in q])
        straight = tip[-1] - tip[0]
        length = float(np.sum(np.linalg.norm(np.diff(tip, axis=0), axis=1)))
        sl = float(np.linalg.norm(straight))
        if sl > 1e-9:
            u = straight / sl
            rel = tip - tip[0]
            dev = float(np.max(np.linalg.norm(rel - np.outer(rel @ u, u), axis=1)))
        else:
            dev = 0.0
        clear = np.array([self.clearance(row, payload) for row in q])
        cf, cs = float(clear[:, 0].min()), float(clear[:, 1].min())
        worst = min(cf, cs)
        tot, dyn = self.torque(q, qd, qdd, carry)
        return {**sm,
                'tool_len_m': length, 'tool_dev_m': dev,
                'clear_frame_m': cf, 'clear_shelf_m': cs,
                'hit': int(worst < 0.0),
                'near': int(0.0 <= worst < NEAR_M),
                'out_of_limits': int(bool(np.any(q[:, :5] < lim_lo - 1e-6)
                                          or np.any(q[:, :5] > lim_hi + 1e-6))),
                'tau_peak_nm': tot, 'tau_dyn_nm': dyn,
                'tau_peak_frac': tot / scene.BASE_FORCE,
                'tau_dyn_frac': dyn / scene.BASE_FORCE}


# --- planners -------------------------------------------------------------------
def tool_pitch_deg(q_deg):
    """Approach-axis pitch below horizontal (90 = straight down)."""
    _, a, _ = ik.frame(list(q_deg))
    return math.degrees(math.asin(max(-1.0, min(1.0, -a[2]))))


def cartesian_waypoints(qa, qb, steps=LINE_STEPS):
    """(waypoints, why): joint waypoints (5 values each) along the straight
    gripper line qa -> qb, or (None, reason). Needs ``mount_for`` active."""
    pa, _, _ = ik.frame(list(qa))
    pb, _, _ = ik.frame(list(qb))
    pit_a, pit_b = tool_pitch_deg(qa), tool_pitch_deg(qb)
    out = [np.asarray(qa, float)[:5]]
    guess = list(qa)
    for k in range(1, steps + 1):
        s = k / steps
        if k == steps:
            q = list(np.asarray(qb, float)[:5])
        else:
            q = ik.solve(pa + (pb - pa) * s, pit_a + (pit_b - pit_a) * s,
                         qa[4] + (qb[4] - qa[4]) * s, tol=LINE_TOL_M, guess=guess)  # module value, read at call time
            if q is None:
                return None, 'IK failed on the line'
        q = np.asarray(q, float)[:5]
        if np.max(np.abs(q - out[-1])) > MAX_JUMP_DEG:
            return None, 'joint jump over %.0f deg' % MAX_JUMP_DEG
        out.append(q)
        guess = list(q)
    return out, ''


def rrt_path(chk, qa, qb, payload, rng, iters=rt.RRT_ITERS):
    """RRT-Connect (as ``Checker.rrt_connect`` but the payload is a choice),
    then shortcutting. Waypoint list or None."""
    qa, qb = np.asarray(qa, float)[:5], np.asarray(qb, float)[:5]
    if chk.hits(qa, payload) or chk.hits(qb, payload):
        return None
    if not chk.path_hits(qa, qb, payload):
        return [qa, qb]
    trees = [([qa], [-1]), ([qb], [-1])]

    def extend(q, target, step=15.0):
        dv = target - q
        n = np.linalg.norm(dv)
        new = target if n <= step else q + dv / n * step
        new = np.clip(new, chk.lo, chk.hi)
        return None if chk.path_hits(q, new, payload) else new

    for it in range(iters):
        i = it % 2
        tr, par = trees[i]
        ot, opar = trees[1 - i]
        rnd = chk.lo + (chk.hi - chk.lo) * rng.random(5)
        j = int(np.argmin([np.linalg.norm(q - rnd) for q in tr]))
        new = extend(tr[j], rnd)
        if new is None:
            continue
        tr.append(new)
        par.append(j)
        k = int(np.argmin([np.linalg.norm(q - new) for q in ot]))
        if not chk.path_hits(ot[k], new, payload):
            own = rt._trace(tr, par, len(tr) - 1)
            other = rt._trace(ot, opar, k)
            path = own + other[::-1] if i == 0 else other + own[::-1]
            return pf.shortcut(path, lambda a, b: not chk.path_hits(a, b, payload), rng)
    return None


def plan(method, judge, qa, qb, payload, rng):
    """Waypoints and notes for one method, or (None, notes) when it fails.

    ``notes`` is a dict: ``plan_s`` (wall time on the sim host, NOT the Pi),
    ``blocked`` (the straight joint path was not free), ``waypoints``.
    """
    chk = judge.chk
    qa5, qb5 = np.asarray(qa, float)[:5], np.asarray(qb, float)[:5]
    t0 = time.perf_counter()
    blocked = bool(chk.path_hits(qa5, qb5, payload))
    notes = {'blocked': int(blocked)}
    if method in ('joint_stepped', 'joint_minjerk'):
        wp = [qa5, qb5]
    elif method == 'cartesian_minjerk':
        wp, why = cartesian_waypoints(qa, qb)
        if wp is None:
            notes['why'] = why
    elif method == 'rrt_minjerk':
        wp = [qa5, qb5] if not blocked else rrt_path(chk, qa5, qb5, payload, rng)
        if wp is None:
            notes['why'] = 'no route found'
    else:
        raise ValueError(method)
    notes['plan_s'] = time.perf_counter() - t0
    notes['waypoints'] = 0 if wp is None else len(wp)
    return wp, notes


def run_method(method, judge, qa, qb, payload, carry, rng, vmax=VMAX_DEG_S):
    """Plan, sample and judge one trajectory. Returns a flat result dict."""
    wp, notes = plan(method, judge, qa, qb, payload, rng)
    row = {'method': method, 'planned': int(wp is not None),
           'blocked': notes['blocked'], 'plan_s': round(notes['plan_s'], 4),
           'waypoints': notes['waypoints'], 'why': notes.get('why', '')}
    if wp is None:
        return row
    profile = 'stepped' if method == 'joint_stepped' else 'minjerk'
    t, q, qd, qdd, qddd = pf.sample(wp, profile, vmax)
    row.update(judge.evaluate(q, t, qd, qdd, qddd, payload, carry))
    return row
