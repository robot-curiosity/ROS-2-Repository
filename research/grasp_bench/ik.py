"""Numerical inverse kinematics on the grasp_bench model (SIM ONLY).

Solves the four arm joints (pan, lift, elbow, wrist flex) for a gripper-frame
position and an approach pitch, with the wrist roll fixed by the caller. The
gripper frame's local x axis is the approach direction and its local z axis
the closing direction (checked against dev's vertical grasp pose, see
README). Joint limits are robot.yaml's, as in ``baseline_dev``.
"""
import functools
import math

import mujoco
import numpy as np
from scipy.optimize import least_squares

from grasp_bench import objects as ob
from grasp_bench import scene
from grasp_bench.baseline_dev import JOINT_MAX, JOINT_MIN


@functools.lru_cache(maxsize=4)
def _model_for(mount):
    ep = ob.sample_episode(1000, 'can_lying', 0)
    model = scene.build(ep, mount)
    return model, model.site('gripperframe').id


def _model():
    """Model for the CURRENT scene.MOUNT (cached per mount, so changing
    scene.MOUNT is picked up; v1 cached one model and kept the old mount)."""
    return _model_for(tuple(scene.MOUNT))


def frame(q_deg):
    """Forward kinematics: (site position, approach axis a, closing axis c)."""
    model, site = _model()
    data = mujoco.MjData(model)
    q = np.radians(np.asarray(q_deg, float))
    data.qpos[:len(q)] = q
    mujoco.mj_kinematics(model, data)
    rot = data.site_xmat[site].reshape(3, 3)
    return data.site_xpos[site].copy(), rot[:, 0].copy(), rot[:, 2].copy()


def solve(target, pitch_deg, roll_deg, tol=0.004, guess=None):
    """Joint angles (deg, 5 values) or None when out of reach / limits.

    ``target`` is the gripper-frame position in base_link. ``pitch_deg`` is
    the angle of the approach axis below horizontal (90 = straight down).
    """
    model, site = _model()
    data = mujoco.MjData(model)
    mount = np.array(scene.MOUNT)
    rel = np.asarray(target, float) - mount
    pan0 = math.degrees(math.atan2(rel[1], rel[0]))
    lo = np.radians(JOINT_MIN[:4])
    hi = np.radians(JOINT_MAX[:4])
    roll = math.radians(roll_deg)
    sin_p = math.sin(math.radians(pitch_deg))
    radial = rel[:2] / max(np.linalg.norm(rel[:2]), 1e-6)

    def resid(x):
        data.qpos[:4] = x
        data.qpos[4] = roll
        mujoco.mj_kinematics(model, data)
        pos = data.site_xpos[site]
        a = data.site_xmat[site].reshape(3, 3)[:, 0]
        return np.concatenate([pos - target, [0.5 * (a[2] + sin_p)],
                               [0.5 * (a[0] * -radial[1] + a[1] * radial[0])]])

    starts = []
    if guess is not None:
        starts.append(np.radians(np.asarray(guess, float)[:4]))
    for lift, elbow, wf in ((60, 0, 10), (30, 40, 30), (80, -30, 0),
                            (45, 20, -20), (90, -10, 30)):
        starts.append(np.radians([pan0, lift, elbow, wf]))
    best = None
    for x0 in starts:
        x0 = np.clip(x0, lo + 1e-3, hi - 1e-3)
        sol = least_squares(resid, x0, bounds=(lo, hi), xtol=1e-9, ftol=1e-9)
        r = resid(sol.x)
        if np.linalg.norm(r[:3]) < tol and abs(r[3]) < 0.01 and abs(r[4]) < 0.02:
            a = data.site_xmat[site].reshape(3, 3)[:, 0]
            if a[:2] @ radial >= -0.02:
                cost = float(np.linalg.norm(r))
                if best is None or cost < best[0]:
                    best = (cost, sol.x)
                break
    if best is None:
        return None
    q = list(np.degrees(best[1])) + [roll_deg]
    return q
