"""Independent geometry ablation for a world-axis-aligned cube."""
import argparse
import json
from pathlib import Path
import shutil

import mujoco
import numpy as np
from scipy.optimize import least_squares

from goals import TableEnv, sample, episode
from so101_rl.control import CartesianIK


class FaceIK(CartesianIK):
    def solve(self, target, start):
        def residual(q):
            self.data.qpos[:5] = q
            mujoco.mj_kinematics(self.model, self.data)
            approach = self.data.site_xmat[self.site].reshape(3, 3)[:, 0]
            # Pinch site local Y is parallel to the fixed finger's local Y.
            tangent = self.data.site_xmat[self.site].reshape(3, 3)[:, 1]
            return np.r_[self.data.site_xpos[self.site] - target,
                         .08 * (approach - [0, 0, -1]), .01 * tangent[0]]

        result = least_squares(residual, np.clip(start[:5], self.low, self.high),
                               bounds=(self.low, self.high), max_nfev=25,
                               ftol=1e-5, xtol=1e-5, gtol=1e-5)
        return result.x, float(np.linalg.norm(residual(result.x)[:3]))


class FaceEnv(TableEnv):
    def __init__(self):
        super().__init__()
        self.face_ik = FaceIK(self.model)

    def step(self, action):
        # Keep identical reachability screening and home initialization.
        original = self.ik
        self.ik = self.face_ik
        try:
            return super().step(action)
        finally:
            self.ik = original


def run(out):
    out.mkdir(parents=True, exist_ok=False)
    for source in (__file__, "goals.py"):
        shutil.copy(source, out)
    base, face = TableEnv(), FaceEnv()
    seed = 231205
    cases, rejected = sample(base, seed, 50)
    protocol = dict(seed=seed, cases=cases, rejected=rejected, config=base.cfg.dict(),
                    comparison="paired pickups, collision episodes, preclosure error and time")
    (out/"protocol.json").write_text(json.dumps(protocol, indent=2))
    with (out/"episodes.jsonl").open("x") as f:
        for p in cases:
            for env in (base, face):
                row = episode(env, p, p)
                row["controller"] = type(env).__name__
                print(json.dumps(row), file=f, flush=True)
    base.close()
    face.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("out", type=Path)
    run(**vars(parser.parse_args()))
