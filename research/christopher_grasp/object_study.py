"""Varied rigid objects and a one-step bandit over grasp orientation."""
import json
import math
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
import sys
import xml.etree.ElementTree as ET

import mujoco
import numpy as np


from phase2 import TrialEnv, YawIK, FaceIK, assess, scenes, freeze, fold
from phase2_stats import save, stats
from so101_rl.scene import scene_xml
from so101_rl.control import CartesianIK

ACTIONS = ("short", "fixed", "cross")
SPLITS = {"train": (232310, 60), "validation": (232311, 40), "test": (232312, 100)}
SHAPES = ("box", "cylinder", "clipped")


def objects(seed, count):
    cases, rejected = scenes(seed, count)
    rng = np.random.default_rng(seed+20000)
    for c in cases:
        kind = SHAPES[c["id"] % 3]
        width = int(rng.choice([18, 22, 26, 30]))
        length = width if kind == "cylinder" else int(rng.choice([32, 38, 44]))
        height = int(rng.choice([18, 24, 32]))
        # Nominal material density in g/cm^3. Mass is a fraction of bounding volume.
        volume = width*length*height/1000
        volume *= {"cylinder": math.pi/4, "clipped": .92, "box": 1}[kind]
        c.update(kind=kind, size_mm=[width,length,height],
                 mass_g=round(volume*rng.uniform(.45, 1.15), 3),
                 friction=float(rng.choice([.55, .85, 1.2])),
                 observed_wh_mm=(np.array([width,length])+rng.normal(0,1,2)).tolist())
    return cases, rejected


def model_xml(cfg, case):
    root = ET.fromstring(scene_xml(cfg))
    ET.SubElement(root.find("option"), "flag", multiccd="enable")
    obj = root.find(".//geom[@name='object_geom']")
    a,b,h = np.array(case["size_mm"])/2000
    if case["kind"] == "box":
        obj.set("size", f"{a} {b} {h}")
    elif case["kind"] == "cylinder":
        obj.set("type", "cylinder")
        obj.set("size", f"{a} {h}")
    else:
        # Convex pentagonal extrusion with one corner cut off.
        polygon = [(-a,-b), (a,-b), (a,.2*b), (.2*a,b), (-a,b)]
        verts = " ".join(f"{x} {y} {z}" for z in [-h,h] for x,y in polygon)
        ET.SubElement(root.find("asset"), "mesh", name="clipped_mesh", vertex=verts)
        del obj.attrib["size"]
        obj.set("type", "mesh")
        obj.set("mesh", "clipped_mesh")
    obj.set("mass", str(case["mass_g"]/1000))
    for name in ("object_geom", "fixed_pad", "moving_pad"):
        root.find(f".//geom[@name='{name}']").set("friction", f"{case['friction']} .005 .0001")
    return ET.tostring(root, encoding="unicode")


class ObjectEnv(TrialEnv):
    planned = None

    def reset(self, seed=None, options=None):
        obs, info = super().reset(seed=seed, options=options)
        if hasattr(self, 'frozen'):
            # Start the varied geometry level at its own support height.
            self.data.qpos[6:9] = [self.cfg.object_x, self.cfg.object_y, self.cfg.object_halfsize+.0002]
            self.data.qvel[6:] = 0.
            self.monitoring = False
            for _ in range(100):
                mujoco.mj_step(self.model, self.data)
            mujoco.mj_forward(self.model, self.data)
            self.initial_height = float(self.obj[2])
            self.target = self.ee.copy()
            self._potential = self._state_potential()
            self.last_sample = self.episode_start_time = self.data.time
            self.monitoring = True
            obs = self._obs()
            self.face_ik = self.frozen if self.planned is None else self.oriented
            if self.planned is not None:
                self.oriented.yaw_deg = self.planned
        return obs, info


def object_env(case):
    env = ObjectEnv()
    env.cfg.object_halfsize = case["size_mm"][2]/2000
    env.model = mujoco.MjModel.from_xml_string(model_xml(env.cfg, case))
    env.data = mujoco.MjData(env.model)
    env.ik = CartesianIK(env.model)
    env.face_ik = env.frozen = FaceIK(env.model)
    env.oriented = YawIK(env.model)
    return env


def context(observed_wh_mm):
    w,h = observed_wh_mm
    return "elongated" if h/w >= 1.35 else "compact"


def plan(action, observed_yaw):
    if action == "fixed":
        return None
    return fold(observed_yaw + (90 if action == "cross" else 0), 180)


def evaluate(job):
    case, policy = job
    env = object_env(case)
    key = context(case["observed_wh_mm"])
    actions = ACTIONS if policy is None else ("short", "fixed", policy[key])
    rows = []
    for i, action in enumerate(actions):
        # Pass only the measured orientation to the wrist planner.
        observed = 0. if case["kind"] == "cylinder" else (case["yaw"] + case["sign"]*10) % 360
        planned = plan(action, observed)
        # assess uses the cube fold by default. Substitute the rectangular
        # normal after planning and before the first control step.
        env.planned = planned
        row = assess(env, case, "joint2_10")
        row.update(action=action, arm=i, context=key, kind=case["kind"], estimate_yaw_deg=observed,
                   condition="xy2_yaw10" if case["kind"] != "cylinder" else "xy2_round",
                   initial_z_mm=1000*env.initial_height if row["elapsed_s"] is not None else None,
                   planned_yaw=planned, observed_yaw=observed)
        rows.append(row)
    env.close()
    return rows


def learn(rows):
    policy, scores = {}, {}
    for key in ("compact", "elongated"):
        scores[key] = {}
        for a in ACTIONS:
            rewards = [int(r["success"])-int(bool(r["collisions"])) for r in rows
                       if r["context"] == key and r["action"] == a]
            scores[key][a] = sum(rewards)/len(rewards) if rewards else 0.
        policy[key] = max(ACTIONS, key=scores[key].get)
    return policy, scores


def run(out):
    freeze(out, dict(splits=SPLITS, actions=ACTIONS, shapes=SHAPES,
                     gate="must beat both controls on validation with no more collision episodes; test frozen anyway"),
           ["object_study.py", "phase2_stats.py"])
    policy = None
    with ProcessPoolExecutor(6) as pool:
        for split, (seed, count) in SPLITS.items():
            cases, rejected = objects(seed, count)
            (out/f"{split}-cases.json").write_text(json.dumps(dict(cases=cases, rejected=rejected)))
            rows = []
            with (out/f"{split}.jsonl").open("x") as f:
                for batch in pool.map(evaluate, [(case, policy) for case in cases]):
                    for row in batch:
                        print(json.dumps(row), file=f)
                    rows.extend(batch)
                    f.flush()
            labels = ACTIONS if policy is None else ("short", "fixed", "learned")
            groups = {label: rows[i::3] for i,label in enumerate(labels)}
            if split == "train":
                policy, scores = learn(rows)
                (out/"policy.json").write_text(json.dumps(dict(policy=policy, scores=scores), indent=2))
            if split == "validation":
                a,b,c = [stats(group) for group in groups.values()]
                passed = (c["pickups"] > max(a["pickups"], b["pickups"]) and
                          c["collisions"] <= min(a["collisions"], b["collisions"]))
                (out/"decision.json").write_text(json.dumps(dict(promote=passed)))
            if split == "test":
                for label,group in list(groups.items()):
                    for kind in SHAPES:
                        groups[label+"_"+kind] = [r for r in group if r["kind"] == kind]
            save(out/f"{split}.csv", groups)


if __name__ == "__main__":
    run(Path(sys.argv[1]))
