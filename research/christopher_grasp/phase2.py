"""Matched, simulation-only tests of a latched perception estimate."""
import json
import math
import shutil
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import mujoco
import numpy as np
from scipy.optimize import least_squares

from face_alignment import FaceEnv, FaceIK
from goals import Detection, FixedPlacement, CALIBRATION_ID, episode, reachable, sample

POSITION = [0, 1, 2, 5, 10, 15, 20]
ANGLE = [0, 5, 10, 15, 30, 45]
CONDITIONS = (["unknown"] + [f"xy{x}" for x in POSITION] +
              [f"yaw{x}" for x in ANGLE[1:]] +
              ["biasX5", "biasY5", "joint2_10", "delay80", "delay150", "loss50"])


def fold(yaw, period=90):
    return (yaw + period/2) % period - period/2


class YawIK(FaceIK):
    yaw_deg = 0

    def solve(self, target, start):
        theta = math.radians(self.yaw_deg)
        normal = np.array([math.cos(theta), math.sin(theta), 0.])

        def residual(q):
            self.data.qpos[:5] = q
            mujoco.mj_kinematics(self.model, self.data)
            axes = self.data.site_xmat[self.site].reshape(3, 3)
            return np.r_[self.data.site_xpos[self.site] - target,
                         .08 * (axes[:, 0] - [0, 0, -1]), .01 * (normal @ axes[:, 1])]

        result = least_squares(residual, np.clip(start[:5], self.low, self.high),
                               bounds=(self.low, self.high), max_nfev=25,
                               ftol=1e-5, xtol=1e-5, gtol=1e-5)
        return result.x, float(np.linalg.norm(residual(result.x)[:3]))


class TrialEnv(FaceEnv):
    truth_yaw = 0.

    def __init__(self):
        super().__init__()
        self.frozen = self.face_ik
        self.oriented = YawIK(self.model)

    def reset(self, seed=None, options=None):
        _, info = super().reset(seed=seed, options=options)
        # Only at reset. Rotating a settled level cube preserves support height.
        half = math.radians(self.truth_yaw)/2
        self.data.qpos[9:13] = [math.cos(half), 0, 0, math.sin(half)]
        mujoco.mj_forward(self.model, self.data)
        self._potential = self._state_potential()
        return self._obs(), info


def scenes(seed, n):
    env = FaceEnv()
    points, rejected = sample(env, seed, n)
    env.close()
    rng = np.random.default_rng(seed+10000)
    cases = []
    for i, p in enumerate(points):
        a = rng.uniform(0, 2*math.pi)
        cases.append(dict(id=i, center=p, yaw=float(rng.uniform(0, 360)),
                          direction=[math.cos(a), math.sin(a)], sign=int(rng.choice([-1, 1])),
                          drops=rng.random(4).tolist()))
    return cases, rejected


def observation(case, name):
    xy = np.array(case["center"][:2])
    yaw = case["yaw"]
    age = 0.
    if name == "unknown":
        yaw = None
    elif name.startswith("xy"):
        xy += np.array(case["direction"])*int(name[2:])/1000
    elif name.startswith("yaw"):
        yaw += case["sign"]*int(name[3:])
    elif name in ("gauss2_10", "gauss5_10"):
        dx, dy, angle = case["standard_normal"]
        xy += np.array([dx, dy])*int(name[5])/1000
        yaw += angle*10
    elif name in ("joint2_10", "joint1_5", "joint2_5"):
        radius, angle = map(int, name[5:].split("_"))
        xy += np.array(case["direction"])*radius/1000
        yaw += case["sign"]*angle
    elif name in ("biasX5", "biasY5"):
        xy[int(name == "biasY5")] += .005
    elif name.startswith("delay"):
        age = int(name[5:])/1000
    elif name == "loss50":
        age = next((.04*i for i,u in enumerate(case["drops"]) if u >= .5), None)
    else:
        raise ValueError(name)
    return [*xy, .012], yaw, age


def assess(env, case, name):
    estimate, yaw, age = observation(case, name)
    record = dict(id=case["id"], condition=name, center_m=case["center"],
                  estimate_m=estimate, estimate_yaw_deg=yaw, age_s=age, truth_yaw_deg=case["yaw"])
    reason = None
    if age is None:
        reason = "missing"
    elif age > .1:
        reason = "stale"
    else:
        try:
            placement = Detection(estimate, "arm_base", 0, CALIBRATION_ID).placement(age, CALIBRATION_ID)
        except ValueError:
            reason = "workspace"
        else:
            if not reachable(env.ik, placement):
                reason = "ik_rejected"
    if reason:
        return dict(record, success=False, reason=reason, collisions={}, elapsed_s=None,
                    error_mm=None, max_xy_drift_mm=None)
    env.truth_yaw = case["yaw"]
    env.face_ik = env.frozen if yaw is None else env.oriented
    if yaw is not None:
        env.oriented.yaw_deg = fold(yaw)
    record.update(episode(env, case["center"], estimate))
    return record


def worker(case):
    env = TrialEnv()
    rows = [assess(env, case, name) for name in CONDITIONS]
    env.close()
    return rows


def freeze(out, protocol, sources=()):
    out.mkdir(parents=True, exist_ok=False)
    for source in ("phase2.py", "face_alignment.py", "goals.py", *sources):
        shutil.copy(source, out)
    protocol.update(mujoco=mujoco.__version__, numpy=np.__version__, python=sys.version)
    (out/"protocol.json").write_text(json.dumps(protocol, indent=2))


def run(out):
    cases, rejected = scenes(232301, 64)
    freeze(out, dict(seed=232301, cases=cases, rejected=rejected, conditions=CONDITIONS,
                     criterion="highest consecutive level with >=90% including rejects; also Wilson lower 95%"))
    with ProcessPoolExecutor(6) as pool, (out/"episodes.jsonl").open("x") as f:
        for rows in pool.map(worker, cases):
            for row in rows:
                print(json.dumps(row), file=f)
            f.flush()


if __name__ == "__main__":
    run(Path(sys.argv[1]))
