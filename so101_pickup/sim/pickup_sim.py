#!/usr/bin/env python3
"""The whole pickup in physics (MuJoCo), with the real program: tag calibration, surface measurement, planner and executor.
SIMULATION ONLY. The arm stands on a box as high as you say, the sheet and the item lie on the floor in front of it.

  bash sim/fetch_arm_model.sh; pip install mujoco                     # once
  $PY sim/pickup_sim.py --jaw fork_lip --raise-cm 5 --item ball       # jaws: stock, fork_lip
  $PY sim/pickup_sim.py --table                                       # every jaw, flat and raised, several items
  $PY sim/pickup_sim.py --jaw fork_lip --raise-cm 5 --picture out.png # what the scene looks like

What each run does: a tip held on the printed spots by hand (2 mm off) gives the height and the sheet's place (surface.py); the
camera sees the tags (0.3 px noise) and is calibrated from them (tag_sheet.py); the item's pixel gives the target; planner.py plans;
executor.py drives the simulated servos. The arm's joint zeros are taken as right, the camera's place on its mount is a guess,
items are rigid, and friction is a guess: compare rows with each other, do not read them as success rates.
"""
import argparse
import copy
import json
import math
from multiprocessing import Pool
from pathlib import Path
import sys
import types

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent), str(HERE.parent / "scripts")]
from so101_pickup import executor, planner, surface as sf, tag_sheet as ts  # noqa: E402
from so101_pickup.config import ARM_JOINTS, JOINT_ORDER, fit_jaw, load_config  # noqa: E402
from so101_pickup.joints import RAD_PER_TICK, ArmCalibration, GripperCal, JointCal  # noqa: E402
from so101_pickup.kinematics import SO101Kinematics  # noqa: E402
from so101_pickup.pickup_checks import limit_to_calibration  # noqa: E402
import aim_session  # noqa: E402

ARM_XML = HERE / "SO-ARM100/Simulation/SO101/so101_new_calib.xml"
URDF = HERE.parent / "upstream/SO101/so101_new_calib.urdf"
SIZE = (640, 480)
STEP_S = 0.001
OPEN_DEG = 65.0                 # about 9 cm between the tips, as seen on Dec 24 (never measured)
CLOSED_DEG = {"stock": -10.0, "fork_lip": -9.0}      # the low lip touches the fixed jaw at -10
SERVO_NM = 2.94                 # full torque in the arm model; settings.toml limits it
# name -> (kind, half sizes in metres, kg, height as it lies)
ITEMS = {"ball": ("ellipsoid", (0.026, 0.026, 0.019), 0.005, 0.038),        # the crumpled paper ball of Dec 30
         "round ball": ("ellipsoid", (0.019, 0.019, 0.019), 0.005, 0.038),
         "can, lying": ("cylinder", (0.033, 0.061), 0.014, 0.066),          # pointing away from the arm: the jaws close across it
         "can, crosswise": ("cylinder", (0.033, 0.061), 0.014, 0.066),      # they close along it, and it is longer than they open
         "can, standing": ("cylinder", (0.033, 0.061), 0.014, 0.122),
         "bottle cap": ("cylinder", (0.015, 0.007), 0.0025, 0.014)}


LYING = {"can, lying": np.array([[0, 0, 1], [0, 1, 0], [-1, 0, 0]]), "can, crosswise": np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]])}


class Camera:
    """Pinhole camera on its mount: about 60 degrees down (Bryan, Dec 30). The place is a guess."""

    def __init__(self, floor_z, down=60.0, pos=(-0.05, 0.02, 0.45), f=627.0):
        d = math.radians(down)
        self.R = np.array([[0, -1, 0], [-math.sin(d), 0, -math.cos(d)], [math.cos(d), 0, -math.sin(d)]])    # right, down, forward
        self.C, self.f, self.centre = np.array(pos) + [0, 0, floor_z], f, np.array(SIZE) / 2 - 0.5

    def px(self, p):
        q = (np.reshape(p, (-1, 3)) - self.C) @ self.R.T
        return self.f * q[:, :2] / q[:, 2:] + self.centre


def arm_cal(jaw):
    joints = {n: JointCal(n, i + 1, 2048, 1, 900, 3200, True) for i, n in enumerate(ARM_JOINTS)}
    closed, opened = (int(round(2048 + math.radians(d) / RAD_PER_TICK)) for d in (CLOSED_DEG[jaw], OPEN_DEG))
    return ArmCalibration(joints, GripperCal(6, closed, opened, True), "simulation", "")


def build(jaw, floor_z, edge_x, item, xy, yaw, mu, camera, sheet):
    spec = mujoco.MjSpec.from_file(str(ARM_XML))
    spec.option.timestep, spec.option.impratio = STEP_S, 10
    spec.option.cone, spec.option.integrator = mujoco.mjtCone.mjCONE_ELLIPTIC, mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec.visual.global_.offwidth, spec.visual.global_.offheight = 1600, 1200
    shapes = json.loads((HERE / "jaw_shapes.json").read_text())
    mesh_geom, box = mujoco.mjtGeom.mjGEOM_MESH, mujoco.mjtGeom.mjGEOM_BOX
    for body, key, old in (("gripper", "fixed", "wrist_roll_follower_so101_v1"), ("moving_jaw_so101_v1", jaw, "moving_jaw_so101_v1")):
        b = spec.body(body)
        for g in b.geoms:
            if g.meshname == old and (g.group == 3 or (key == jaw and jaw != "stock")):
                g.contype = g.conaffinity = 0
                g.group = 4
        for i, v in enumerate(shapes[key]):
            spec.add_mesh(name=f"{key}{i}", uservert=np.ravel(v))
            b.add_geom(name=f"{key}{i}", type=mesh_geom, meshname=f"{key}{i}", group=3, friction=[mu, 0.003, 0.0001], condim=4)
        if key == jaw and jaw != "stock":
            spec.add_mesh(name="jaw_cad", file=str(HERE.parent / "cad" / f"{jaw}.stl"), scale=[0.001] * 3)
            b.add_geom(name="jaw_cad", type=mesh_geom, meshname="jaw_cad", pos=[0, 0, 0.0189], group=2, contype=0, conaffinity=0,
                       rgba=[0.9, 0.34, 0.18, 1])
    w = spec.worldbody
    w.add_light(pos=[0.3, -0.5, 1.2], dir=[-0.1, 0.4, -1])
    w.add_light(pos=[0.6, 0.6, 1.0], dir=[-0.4, -0.4, -1])
    w.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[1, 1, 0.1], pos=[0, 0, floor_z], friction=[0.4, 0.003, 0.0001],
               rgba=[0.45, 0.33, 0.24, 1])
    h = (sf.TABLE_Z - floor_z) / 2
    if h > 0.001:
        w.add_geom(name="stand", type=box, size=[(edge_x + 0.09) / 2, 0.09, h], pos=[(edge_x - 0.09) / 2, 0, floor_z + h],
                   rgba=[0.2, 0.35, 0.6, 1])
    for i in ts.TAGS:           # the tags, only to look at
        c = sheet.to_base(ts.corners_m(i)).mean(0)
        w.add_geom(type=box, size=[ts.TAG_M / 2, ts.TAG_M / 2, 0.0002], pos=[*c, floor_z + 0.0002], contype=0, conaffinity=0,
                   euler=[0, 0, sheet.yaw_rad], rgba=[0.95, 0.95, 0.95, 1])
    axis = camera.R[2]
    w.add_geom(type=box, size=[0.0125, 0.012, 0.005], pos=list(camera.C), contype=0, conaffinity=0, rgba=[0.05, 0.4, 0.15, 1],
               quat=_quat(np.c_[camera.R[1], -camera.R[0], axis]))
    w.add_geom(type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[0.008, (camera.C[2] - floor_z) / 2, 0], contype=0, conaffinity=0,
               pos=[camera.C[0] - 0.02, camera.C[1], (camera.C[2] + floor_z) / 2], rgba=[0.6, 0.6, 0.62, 1])
    kind, size, kg, tall = ITEMS[item]
    b = w.add_body(name="item", pos=[*xy, floor_z + tall / 2 + 0.0005])
    b.quat = _quat(_rz(yaw) @ LYING.get(item, np.eye(3)))
    b.add_freejoint()
    b.add_geom(type=getattr(mujoco.mjtGeom, "mjGEOM_" + kind.upper()), size=[*size, *[0] * (3 - len(size))], mass=kg, condim=4,
               friction=[mu, 0.003, 0.0001], rgba=[0.97, 0.95, 0.9, 1])
    m = spec.compile()
    m.geom_solref[:], m.geom_solimp[:, :3] = [0.002, 1], [0.95, 0.99, 0.001]
    return m


def _rz(a):
    return np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])


def _quat(R):
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.ravel(R).astype(float))
    return q


class PhysicsIO:
    """Simulated servos behind the same interface as arm_io.ServoIO, and the clock the executor waits on."""

    def __init__(self, m, cal, cfg):
        self.m, self.d, self.cal, self.peak = m, mujoco.MjData(m), cal, -1.0
        self.q = [m.joint(n).qposadr[0] for n in JOINT_ORDER]
        self.act = [m.actuator(n).id for n in JOINT_ORDER]
        for n, a in zip(JOINT_ORDER, self.act):
            lim = SERVO_NM * cfg["motion"]["gripper_torque_limit" if n == "gripper" else "arm_torque_limit"] / 1000
            m.actuator_forcerange[a] = [-lim, lim]
        self.item, self.floor = m.body("item").id, m.geom("floor").id
        self.stand = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "stand")
        self.hits = set()
        self.clock = types.SimpleNamespace(monotonic=lambda: self.d.time, sleep=self.sleep, time=lambda: self.d.time)

    def _rad(self, ticks):
        return [(ticks[n] - 2048) * RAD_PER_TICK for n in JOINT_ORDER]

    def start(self, ticks):
        self.d.qpos[self.q] = self._rad(ticks)
        self.write_goals(ticks)
        mujoco.mj_forward(self.m, self.d)

    def sleep(self, s):
        for i in range(max(1, int(round(s / STEP_S)))):
            mujoco.mj_step(self.m, self.d)
        for c in self.d.contact:
            for a, b in ((c.geom1, c.geom2), (c.geom2, c.geom1)):
                if a in (self.floor, self.stand) and self.m.geom_bodyid[b] not in (0, self.item) and c.dist < 0:
                    self.hits.add("stand" if a == self.stand else "floor")

    def item_z(self):
        return float(self.d.xipos[self.item][2])

    def read_ticks(self):
        return {n: int(round(2048 + self.d.qpos[a] / RAD_PER_TICK)) for n, a in zip(JOINT_ORDER, self.q)}

    def write_goals(self, goals):
        self.d.ctrl[self.act] = self._rad(goals)

    def hold(self):
        t = self.read_ticks()
        self.write_goals(t)
        return t


def prepare(jaw, raise_cm, item, seed=0, spot=(18.0, 0.0), edge_cm=2.0, mu=0.4, yaw=None, use_surface=True, pickup=None):
    """Everything up to the plan: (config, kinematics, calibration, io, plan, details)."""
    rng = np.random.default_rng(seed)
    cfg = fit_jaw(copy.deepcopy(load_config()), jaw)
    cfg["pickup"].update(pickup or {})
    kin, cal = SO101Kinematics(URDF), arm_cal(jaw)
    limit_to_calibration(kin, cal)
    # The real scene. A raised arm's sheet cannot lie on the outline of its feet, so it is somewhere in front of it.
    true = sf.Surface(z_m=sf.TABLE_Z - raise_cm / 100, edge_x_m=sf.BASE_FRONT_X + edge_cm / 100, created="true")
    if raise_cm:
        true.x_m, true.y_m, true.yaw_rad = rng.uniform(-0.01, 0.02), rng.uniform(-0.015, 0.015), rng.uniform(-0.1, 0.1)
    s = sf.Surface()
    if use_surface and raise_cm:                                     # what the program finds out about it
        spots = aim_session.SURFACE_SPOTS
        s = sf.fit(spots, [[*true.spot(p), true.z_m] + rng.normal(0, 0.002, 3) for p in spots])
        s.edge_x_m = true.edge_x_m
    s.apply(cfg)
    height = ITEMS[item][3]
    camera = Camera(true.z_m)
    tags = {i: camera.px(np.c_[true.to_base(ts.corners_m(i)), np.full(4, true.z_m)]) + rng.normal(0, 0.3, (4, 2)) for i in ts.TAGS}
    tags = {i: c for i, c in tags.items() if (c > 0).all() and (c < SIZE).all()}
    seen, info = ts.calibrate(tags, SIZE, s.z_m + height / 2, height, s)
    xy = np.array([spot[0] / 100 + sf.PAN_AXIS_X, spot[1] / 100])
    px = camera.px([*xy, true.z_m + height / 2])[0] + rng.normal(0, 1.5, 2)
    x, y, z = seen.pixel_to_table(*px)
    cfg["pickup"]["object_height_m"] = height
    cfg["pickup"]["grasp_height_offset_m"] = -min(0.01, height / 2 - cfg["pickup"]["min_tip_m"])
    cfg["deposit"] = {"x_m": 0.16 + sf.PAN_AXIS_X, "y_m": -0.10, "z_m": s.z_m + 0.015}
    m = build(jaw, true.z_m, true.edge_x_m, item, xy, rng.uniform(-0.3, 0.3) if yaw is None else yaw, mu, camera, true)
    io = PhysicsIO(m, cal, cfg)
    start = np.radians([0, -60, 30, 60, -90])                        # tip high enough to clear a can, wrist as on Dec 30
    plan = planner.plan_pickup([x, y, z], start, 0.0, kin, cal, cfg)
    io.start(plan.legs[0].waypoints_ticks[0])
    return cfg, kin, cal, io, plan, {"aim_mm": float(np.hypot(*(np.array([x, y]) - xy)) * 1000), "surface": s, "camera": info}


def run(kw, on_leg=None):
    out = dict(kw, gripped=False, lifted=False, hits="", gap_deg=None, why="", aim_mm=None)
    try:
        cfg, kin, cal, io, plan, info = prepare(**kw)
    except (planner.PlanError, ts.TagError, sf.SurfaceError) as exc:
        return dict(out, why=f"no plan: {exc}")
    out["aim_mm"] = info["aim_mm"]
    io.sleep(0.3)
    z0 = io.item_z()

    def done(leg, res):
        if on_leg:
            on_leg(leg.name, io)
        if leg.name == "lift":
            io.sleep(1.0)
            out["lifted"] = io.item_z() - z0 > 0.7 * cfg["pickup"]["lift_height_m"]
        if leg.name == "to_deposit":
            out["gripped"] = out["lifted"] and io.item_z() - z0 > 0.04
        return True
    real, executor.time = executor.time, io.clock
    try:
        res = executor.Executor(io, cal, cfg, on_leg_done=done, log=lambda _: None).run(plan)
    finally:
        executor.time = real
    drop = io.d.xipos[io.item][:2] - [cfg["deposit"]["x_m"], cfg["deposit"]["y_m"]]
    return dict(out, gap_deg=res.grip_gap_deg, why="" if res.stopped_in is None else f"stopped in {res.stopped_in}: {res.reason}",
                hits=" ".join(sorted(io.hits)), drop_cm=float(np.hypot(*drop) * 100))


def picture(kw, path):
    from PIL import Image
    shots = []

    def shot(name, io):
        if name not in ("approach", "close", "lift"):
            return
        with mujoco.Renderer(io.m, 900, 800) as r:
            cam = mujoco.MjvCamera()
            cam.lookat[:], cam.distance, cam.azimuth, cam.elevation = [0.12, 0, 0.08], 0.75, 125, -18
            opt = mujoco.MjvOption()
            opt.geomgroup[:] = [1, 1, 1, 0, 0, 0]
            r.update_scene(io.d, cam, opt)
            shots.append(r.render())
    print(run(kw, shot))
    Image.fromarray(np.hstack(shots)).save(path)


def table(a):
    spots = [(16.0, 5.0), (18.0, 0.0), (18.0, -6.0), (20.0, 3.0)]
    jobs = [dict(pickup=a.set, jaw=j, raise_cm=h, item=i, seed=n, spot=s, mu=mu) for j in a.jaws for h in a.heights for i in a.items
            for n, (s, mu) in enumerate((s, mu) for s in spots for mu in (0.25, 0.4))]
    with Pool() as p:
        rows = p.map(run, jobs, chunksize=1)
    print("| Jaw | Arm above the item | Item | Carried | Worst aim | Jaw gap when carried | Gap when missed | Touched |\n|---|---|---|---|---|---|---|---|")
    for j in a.jaws:
        for h in a.heights:
            for i in a.items:
                r = [x for x in rows if (x["jaw"], x["raise_cm"], x["item"]) == (j, h, i)]

                def gaps(ok):
                    g = [x["gap_deg"] for x in r if x["gripped"] is ok and x["gap_deg"] is not None]
                    return f"{min(g):.0f} to {max(g):.0f}" if g else "-"
                aim = [x["aim_mm"] for x in r if x["aim_mm"] is not None]
                print(f"| {j} | {h:g} cm | {i} | {sum(x['gripped'] for x in r)}/{len(r)} | {max(aim, default=math.nan):.0f} mm | {gaps(True)} | "
                      f"{gaps(False)} | {', '.join(sorted({x['hits'] for x in r} - {''})) or '-'} |")
    for why in sorted({x["why"] for x in rows} - {""}):
        print("  ", sum(x["why"] == why for x in rows), "x", why)
    if a.json:
        Path(a.json).write_text(json.dumps(rows))


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--jaw", choices=list(CLOSED_DEG), default="stock")
    ap.add_argument("--raise-cm", type=float, default=0.0)
    ap.add_argument("--item", choices=list(ITEMS), default="ball")
    ap.add_argument("--picture", metavar="PNG")
    ap.add_argument("--table", action="store_true")
    ap.add_argument("--jaws", nargs="+", default=list(CLOSED_DEG))
    ap.add_argument("--heights", nargs="+", type=float, default=[0, 5])
    ap.add_argument("--items", nargs="+", default=["ball", "can, lying", "can, crosswise", "bottle cap"])
    ap.add_argument("--set", type=json.loads, metavar="JSON", help='other [pickup] settings, such as \'{"min_tip_m": 0.012}\'')
    ap.add_argument("--json", metavar="FILE", help="with --table: every run")
    a = ap.parse_args()
    kw = dict(jaw=a.jaw, raise_cm=a.raise_cm, item=a.item, pickup=a.set)
    table(a) if a.table else picture(kw, a.picture) if a.picture else print(run(kw))
