"""Rigid object library, contact scoring and continuous manipulation."""

from collections import Counter
import math
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from object_study import ObjectEnv, model_xml
from phase2 import YawIK, FaceIK, scenes
from goals import (
    FixedPlacement,
    FixedController,
    FKBridge,
    CALIBRATION_ID,
    reachable,
    Detection,
)
from so101_rl.control import CartesianIK
from so101_rl.success import PickupTracker

KINDS = ("box", "clipped", "bottle", "taper", "elbow", "crumple")


def library(seed, count):
    cases, rejected = scenes(seed, count)
    rng = np.random.default_rng(seed + 71000)
    for c in cases:
        c.update(
            kind=KINDS[c["id"] % len(KINDS)],
            size_mm=[
                int(rng.choice(x))
                for x in ([18, 22, 26, 30], [32, 38, 44], [18, 24, 30])
            ],
            friction=float(rng.choice([0.55, 0.85, 1.2])),
            mass_g=float(rng.uniform(5, 32)),
            noise_seed=int(rng.integers(0, 2**31)),
        )
    return cases, rejected


def xml(cfg, c):
    kind = c["kind"]
    root = ET.fromstring(
        model_xml(cfg, dict(c, kind="clipped" if kind == "clipped" else "box"))
    )
    if kind in ("box", "clipped"):
        return ET.tostring(root, encoding="unicode")
    body = root.find(".//body[@name='object']")
    geom = body.find("geom")
    a, b, h = np.array(c["size_mm"]) / 2000
    if kind in ("bottle", "elbow"):
        # Two adjacent boxes on one free body, sharing a face, never welded to the hand.
        dims = (
            [(a, 0.68 * b, h, 0.0, -0.32 * b), (0.44 * a, 0.32 * b, h, 0.0, 0.68 * b)]
            if kind == "bottle"
            else [
                (a, 0.32 * b, h, 0.0, -0.68 * b),
                (0.45 * a, 0.68 * b, h, -0.55 * a, 0.32 * b),
            ]
        )
        second = ET.SubElement(body, "geom", dict(geom.attrib))
        second.set("name", "object_part")
        for g, (x, y, z, dx, dy) in zip((geom, second), dims):
            g.set("size", f"{x} {y} {z}")
            g.set("pos", f"{dx} {dy} 0")
            g.set(
                "mass",
                str(c["mass_g"] / 1000 * x * y / sum(u * v for u, v, *_ in dims)),
            )
    else:
        polygon = (
            [(-a, -b), (a, -b), (0.55 * a, b), (-0.55 * a, b)]
            if kind == "taper"
            else [
                (-a, -0.3 * b),
                (-0.55 * a, -b),
                (0.45 * a, -0.94 * b),
                (a, -0.28 * b),
                (0.72 * a, 0.6 * b),
                (-0.15 * a, b),
                (-0.91 * a, 0.44 * b),
            ]
        )
        vertices = [(x, y, -h) for x, y in polygon]
        vertices += [
            (x, y, h if kind == "taper" else h * (0.55 + 0.45 * (i % 2)))
            for i, (x, y) in enumerate(polygon)
        ]
        ET.SubElement(
            root.find("asset"),
            "mesh",
            name="rigid_hull",
            vertex=" ".join(map(str, np.ravel(vertices))),
        )
        del geom.attrib["size"]
        geom.set("type", "mesh")
        geom.set("mesh", "rigid_hull")
    return ET.tostring(root, encoding="unicode")


class World(ObjectEnv):
    def contacts(self):
        if not hasattr(self, "parts"):
            return super().contacts()
        supported = False
        fingers = set()
        pairs = set()
        for i, c in enumerate(self.data.contact):
            force = np.zeros(6)
            mujoco.mj_contactForce(self.model, self.data, i, force)
            if force[0] <= 1e-6:
                continue
            a, b = c.geom1, c.geom2
            if a in self.parts or b in self.parts:
                other = self.names[b if a in self.parts else a]
                if other in ("fixed_pad", "moving_pad"):
                    fingers.add(other)
                    continue
                supported = True
                if other == "table":
                    continue
            pairs.add("/".join(sorted([self.names[a], self.names[b]])))
        if self.monitoring and self.data.time > self.last_sample:
            self.last_sample = self.data.time
            self.max_fingers = max(self.max_fingers, len(fingers))
            self.collisions.update(pairs)
        return supported, len(fingers) == 2, fingers


def build(c):
    env = World()
    env.cfg.object_halfsize = c["size_mm"][2] / 2000
    m = env.model = mujoco.MjModel.from_xml_string(xml(env.cfg, c))
    env.data = mujoco.MjData(m)
    env.ik = CartesianIK(m)
    env.frozen = FaceIK(m)
    env.oriented = YawIK(m)
    env.bridge = FKBridge(m)
    env.parts = set(np.flatnonzero(m.geom_bodyid == m.body("object").id))
    env.names = [
        m.geom(i).name or m.body(m.geom_bodyid[i]).name for i in range(m.ngeom)
    ]
    return env


def start(env, case):
    env.truth_yaw = case["yaw"]
    env.reset(seed=case["id"], options={"center_m": case["center"]})
    env.home = env.data.ctrl.copy()
    env.park = env.home.copy()
    env.park[0] = -1.45
    # Common observation pose at episode reset only.
    env.data.qpos[:6] = env.data.ctrl[:] = env.park
    env.data.qvel[:6] = 0
    mujoco.mj_forward(env.model, env.data)
    env.target = env.ee.copy()
    env.origin = env.obj.copy()
    env.begin = env.data.time


def advance(env, tracker=None):
    for _ in range(env.cfg.frame_skip):
        mujoco.mj_step(env.model, env.data)
        mujoco.mj_forward(env.model, env.data)
        supported, both, _ = env.contacts()
        if tracker is not None:
            tracker.update(env.obj[2], env.origin[2], supported, both, env.cfg.timestep)


def transit(env, target):
    # Joint interpolation at lift height. No object state used.
    initial = env.data.ctrl.copy()
    n = max(1, math.ceil(max(abs(initial[:5] - target[:5])) / 0.035))
    for i in range(1, n + 11):
        if max(abs(env.data.qpos[:5] - env.data.ctrl[:5])) > 0.21:
            raise ValueError("tracking_guard")
        env.data.ctrl[:] = initial + (target - initial) * min(i / n, 1)
        advance(env)
    env.target = env.ee.copy()


def attempt(env, grasp):
    placement = Detection(grasp.point, "arm_base", 0, CALIBRATION_ID).placement(
        0, CALIBRATION_ID
    )
    if not reachable(env.ik, placement):
        raise ValueError("ik_rejected")
    transit(env, env.home)
    env.oriented.yaw_deg = grasp.yaw
    controller = FixedController(placement, calibration_id=CALIBRATION_ID)
    controller.reset(env.bridge.read(env), now=env.data.time)
    tracker = PickupTracker()
    env.max_fingers = 0
    error = None
    before = env.obj.copy()
    drift = 0.0
    # Always finish the same fixed window. Never gate a retry on simulator termination.
    for _ in range(250):
        action, meta = controller.action(env.bridge.read(env), now=env.data.time)
        if error is None and meta["stage"] == "closure":
            error = float(np.linalg.norm(env.ee - [*before[:2], 0.022]) * 1000)
        env.target = np.clip(
            env.target + action[:3].astype(float) * 0.004,
            [0.13, -0.10, 0.01],
            [0.34, 0.10, 0.23],
        )
        q, _ = env.oriented.solve(env.target, env.data.qpos[:5])
        env.data.ctrl[:5] = np.clip(
            q, env.data.ctrl[:5] - 0.05, env.data.ctrl[:5] + 0.05
        )
        env.data.ctrl[5] = -0.15 + (float(action[3]) + 1) * 0.525
        advance(env, tracker)
        drift = max(drift, float(np.linalg.norm(env.obj[:2] - before[:2]) * 1000))
    success = bool(tracker.held_seconds >= 0.5 - 1e-9)
    return dict(
        success=success,
        jaw=float(env.data.qpos[5]),
        error_mm=error,
        drift_mm=drift,
        reason=(
            "held" if success else ["no_pad", "one_pad", "lost_hold"][env.max_fingers]
        ),
        elapsed_s=float(env.data.time - env.begin),
        held_s=tracker.held_seconds,
    )


def retreat(env):
    opened = env.data.ctrl.copy()
    opened[5] = 0.8
    transit(env, opened)
    transit(env, env.home)
    transit(env, env.park)
