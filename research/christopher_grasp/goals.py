"""Tabletop coordinate experiment. No transport or hardware dependencies."""
import argparse
from collections import Counter
from dataclasses import dataclass
import json
from pathlib import Path
import shutil

import mujoco
import numpy as np

from so101_feedback.controller import FixedController, FixedPlacement, BoundedResidual
from so101_feedback.simulation import FKBridge, CALIBRATION_ID
from so101_rl_v31.env import ControllerEnv


@dataclass(frozen=True)
class Detection:
    center_m: tuple
    frame: str
    captured_s: float
    calibration_id: str

    def placement(self, now, expected_id):
        p = np.asarray(self.center_m, float)
        if not expected_id or self.calibration_id != expected_id or self.frame != "arm_base":
            raise ValueError("Frame or calibration mismatch")
        if not 0 <= now - self.captured_s <= .1:
            raise ValueError("Stale or future detection")
        if (p.shape != (3,) or not np.isfinite(p).all() or
                not .14 <= p[0] <= .33 or abs(p[1]) > .095 or abs(p[2]-.012) > 1e-8):
            raise ValueError("Expected tabletop cube center in meters")
        return FixedPlacement(tuple(p))


def reachable(ik, placement):
    q = [0, -.5, .8, 1.2, 0]
    for t in (0, .5, 3.8):
        goal, _, _ = placement.reference(t)
        q, error = ik.solve(goal, q)
        axis = ik.data.site_xmat[ik.site].reshape(3, 3)[:, 0]
        limit, degrees = (.001, 3) if t == .5 else (.005, 9)
        if error > limit or axis[2] > -np.cos(np.deg2rad(degrees)):
            return False
    return True


class TableEnv(ControllerEnv):
    monitoring = False

    def reset(self, seed=None, options=None):
        self.monitoring = False
        if options and "center_m" in options:
            # The parent uses cfg XY for BOTH cube and arm. Override just
            # the first (home) IK call during reset using a separate adapter.
            center = options["center_m"]
            x, y, _ = Detection(center, "arm_base", 0, "sim").placement(0, "sim").object_center_m
        else:
            x, y = .25, 0.
        self.cfg.object_x, self.cfg.object_y = x, y
        original = self.ik

        class HomeIK:
            def solve(self, target, start):
                return original.solve([.25, 0, .10], start)

        self.ik = HomeIK()
        try:
            result = super().reset(seed=seed, options=options)
        finally:
            self.ik = original
        self.collisions = Counter()
        self.max_fingers = 0
        self.last_sample = self.data.time
        self.monitoring = True
        return result

    def contacts(self):
        result = super().contacts()
        if self.monitoring and self.data.time > self.last_sample:
            self.last_sample = self.data.time
            self.max_fingers = max(self.max_fingers, len(result[2]))
            pairs = set()
            for i, c in enumerate(self.data.contact):
                names = {self.model.geom(g).name or self.model.body(self.model.geom_bodyid[g]).name
                         for g in (c.geom1, c.geom2)}
                if "object_geom" in names and names & {"table", "fixed_pad", "moving_pad"}:
                    continue
                force = np.zeros(6)
                mujoco.mj_contactForce(self.model, self.data, i, force)
                if force[0] > 1e-6:
                    pairs.add("/".join(sorted(names)))
            self.collisions.update(sorted(pairs))
        return result


def episode(env, center, estimate, residual=(0, 0, 0)):
    goal = Detection(estimate, "arm_base", 0, CALIBRATION_ID).placement(0, CALIBRATION_ID)
    if not reachable(env.ik, goal):
        raise ValueError("Unreachable estimate")
    env.reset(options={"center_m": center})
    bridge = FKBridge(env.model)
    controller = FixedController(goal, calibration_id=CALIBRATION_ID)
    policy = BoundedResidual(controller)
    controller.reset(bridge.read(env), now=env.data.time)
    displacement = 0.
    error = None
    success = False
    peak = 0.
    while True:
        try:
            action, meta = policy.action(bridge.read(env), now=env.data.time, residual=residual)
        except ValueError as exc:
            if "Tracking guard" not in str(exc):
                raise
            reason = "tracking_guard"
            break
        if meta["stage"] == "closure" and error is None:
            error = (env.ee - center - [0, 0, .010]) * 1000
        _, _, done, _, info = env.step(action)
        displacement = max(displacement, float(np.linalg.norm(env.obj[:2] - center[:2])))
        peak = max(peak, info["lift_m"])
        if done:
            success = info["is_success"]
            reason = info["termination_reason"]
            if reason == "timeout":
                reason = ["no_pad", "one_pad_only", "bilateral_no_hold"][env.max_fingers]
            break
    return dict(center_m=center, estimate_m=estimate, residual=residual, success=success,
                reason=reason, elapsed_s=env.data.time-env.episode_start_time,
                error_xyz_mm=None if error is None else error.tolist(),
                error_mm=None if error is None else float(np.linalg.norm(error)),
                max_xy_drift_mm=1000*displacement, peak_lift_mm=1000*peak, max_fingers=env.max_fingers, collisions=env.collisions)


def sample(env, seed, count):
    rng = np.random.default_rng(seed)
    accepted, rejected = [], []
    for _ in range(count*20):
        p = [*rng.uniform([.14, -.095], [.33, .095]), .012]
        (accepted if reachable(env.ik, FixedPlacement(p)) else rejected).append(p)
        if len(accepted) == count:
            return accepted, rejected
    raise RuntimeError("Insufficient reachable candidates")


def run(out, seed, count):
    out.mkdir(parents=True, exist_ok=False)
    shutil.copy(__file__, out)
    env = TableEnv()
    cases, rejected = sample(env, seed, count)
    protocol = dict(seed=seed, cases=cases, rejected=rejected, config=env.cfg.dict(),
                    mujoco=mujoco.__version__, numpy=np.__version__)
    (out/"protocol.json").write_text(json.dumps(protocol, indent=2))
    with (out/"episodes.jsonl").open("x") as f:
        for p in cases:
            row = episode(env, p, p)
            print(json.dumps(row), file=f, flush=True)
            print(np.round(np.array(p)*1000), row["reason"], row["collisions"], flush=True)
    env.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("out", type=Path)
    parser.add_argument("seed", type=int)
    parser.add_argument("count", type=int)
    run(**vars(parser.parse_args()))
