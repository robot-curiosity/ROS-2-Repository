"""Build the MuJoCo scene: SO-101 on the shelf, floor, one litter object.

World frame = Curiosity's base_link projected on the floor (x forward, y
left, z up). The official SO-101 model (research/fetch_models.sh) is attached
with its base at the arm mount. What is NOT modelled: chassis, bag hoop, camera
mast (R8 adds clearance checks). The shelf size is an assumption.

Stock jaw collision geoms are replaced by convex pieces (jaw_hulls.json,
made by tools/make_jaw_hulls.py) because MuJoCo collides a mesh as one convex
hull, which would fill the gap between the jaws.
"""
import json
import math
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
SCENE_XML = ROOT / 'models/SO-ARM100/Simulation/SO101/scene.xml'
HULLS = Path(__file__).with_name('jaw_hulls.json')

# Arm base in base_link (x, y) and above the floor (z), v2: from
# docs/ROBOT_GEOMETRY.md (Dec 23, CAD, not measured): 0.267 m ahead of
# base_link, shelf top 0.2005 m above the floor (90 mm wheels). v1 used
# 0.115 m / 0.2155 m (a different robot, 120 mm wheels): do not cite v1 rows.
MOUNT = (0.267, 0.0, 0.2005)
# Shelf 0.124 m wide (y) x 0.115 m deep (x), docs/ROBOT_GEOMETRY.md. Assumed
# centred under the arm base (agent's assumption, not in the CAD notes).
SHELF_HALF = (0.0575, 0.062)
SHELF_THICK = 0.02
# v2 contacts (research/notes/2026-12-23-contact-stiffness.md): v1's default
# solref (0.02 s) was far too soft for light litter. solref time constant
# 0.004 s needs a step of at most 0.002 s (MuJoCo clamps it to 2 steps).
CONTACT_SOLREF = (0.004, 1.0)
CONTACT_SOLIMP = (0.95, 0.99, 0.001, 0.5, 2.0)
ARM_BODIES = ('base', 'shoulder', 'upper_arm', 'lower_arm', 'wrist',
              'gripper', 'moving_jaw_so101_v1')
JOINTS = ('shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex',
          'wrist_roll', 'gripper')
GRIPPER_FORCE_FRACTION = 0.5   # README: gripper limited to 50 percent torque
BASE_FORCE = 3.35              # N m per STS3215 in the model
TIMESTEP = 0.002
# Solver settings, module constants so research/grasp_bench/audit.py can vary
# them one at a time (defaults = v2 values, unchanged).
IMPRATIO = 10.0
CONE = mujoco.mjtCone.mjCONE_ELLIPTIC
CONDIM = 4
NOSLIP_ITER = 0
# LeRobot's gripper value runs 0 (jaws closed) to 100 (fully open) over the
# calibrated range of the jaw; here that range is the model joint range
# -10..100 degrees. Assumption of the agent (TODO: Bryan, real calibration).
GRIPPER_MIN_DEG = -10.0
GRIPPER_MAX_DEG = 100.0


def gripper_deg(units):
    """Gripper value 0-100 to jaw joint degrees."""
    return GRIPPER_MIN_DEG + units / 100.0 * (GRIPPER_MAX_DEG - GRIPPER_MIN_DEG)


def gripper_units(deg):
    """Jaw joint degrees to gripper value 0-100."""
    return (deg - GRIPPER_MIN_DEG) / (GRIPPER_MAX_DEG - GRIPPER_MIN_DEG) * 100.0


def available():
    """True when the SO-101 model has been fetched."""
    return SCENE_XML.exists()


def _add_hulls(spec, body_name, key, source_geom_name_hint):
    """Replace the collision mesh of a jaw body with convex pieces."""
    body = spec.body(body_name)
    data = json.loads(HULLS.read_text())[key]
    originals = [g for g in body.geoms if g.group == 3
                 and g.type == mujoco.mjtGeom.mjGEOM_MESH
                 and g.meshname == source_geom_name_hint]
    if len(originals) != 1:
        raise RuntimeError('jaw geom %s not found on %s' % (key, body_name))
    src = originals[0]
    pos, quat = list(src.pos), list(src.quat)
    src.contype = 0
    src.conaffinity = 0
    for i, verts in enumerate(data['hulls']):
        name = '%s_hull%d' % (key, i)
        spec.add_mesh(name=name, uservert=np.asarray(verts, float).ravel())
        body.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_MESH,
                      meshname=name, pos=pos, quat=quat, group=3)


def build(ep, mount=None, contact_scale=1.0, extra=None):
    """Compile the model for one Episode (see objects.sample_episode).

    ``mount`` defaults to the module's MOUNT read at call time (not frozen as
    a default argument, which v1 did). ``contact_scale`` 2 gives twice the
    contact stiffness for the robustness check: the solref time constant is
    divided by it and the step is shortened to stay at least 2 steps long.
    ``extra`` (default None, so v2 episodes are unchanged) is called with the
    MjSpec just before compiling, so a study can add static geoms (M6 frame).
    """
    if not available():
        raise RuntimeError('run research/fetch_models.sh first')
    mount = tuple(MOUNT if mount is None else mount)
    timeconst = CONTACT_SOLREF[0] / contact_scale
    spec = mujoco.MjSpec.from_file(str(SCENE_XML))
    spec.option.timestep = min(TIMESTEP, timeconst / 2.0)
    spec.option.cone = CONE
    spec.option.impratio = IMPRATIO
    spec.option.noslip_iterations = NOSLIP_ITER
    arm = spec.body('base')
    arm.pos = list(mount)
    _add_hulls(spec, 'gripper', 'fixed_jaw', 'wrist_roll_follower_so101_v1')
    _add_hulls(spec, 'moving_jaw_so101_v1', 'moving_jaw',
               'moving_jaw_so101_v1')
    # Jaw and link friction: 0 so a contact uses the object's value (MuJoCo
    # takes the larger of the two geoms). condim 4 adds torsional friction.
    for name in ARM_BODIES:
        for g in spec.body(name).geoms:
            if g.group == 3:
                g.friction = [0.0, 0.004, 0.0002]
                g.condim = CONDIM
    floor = [g for g in spec.worldbody.geoms if g.name == 'floor'][0]
    floor.friction = [ep.floor_friction, 0.004, 0.0002]
    floor.condim = CONDIM
    # Shelf: 0.124 x 0.115 m, centred under the arm base.
    spec.worldbody.add_geom(
        name='shelf', type=mujoco.mjtGeom.mjGEOM_BOX,
        size=[SHELF_HALF[0], SHELF_HALF[1], SHELF_THICK / 2],
        pos=[mount[0], mount[1], mount[2] - SHELF_THICK / 2],
        friction=[0.5, 0.004, 0.0002], rgba=[0.5, 0.5, 0.5, 1])
    # Litter object on the floor.
    s = ep.spec
    kinds = {'cylinder': mujoco.mjtGeom.mjGEOM_CYLINDER,
             'box': mujoco.mjtGeom.mjGEOM_BOX,
             'sphere': mujoco.mjtGeom.mjGEOM_SPHERE}
    quat = object_quat(s.lying, ep.yaw)
    body = spec.worldbody.add_body(
        name='litter', pos=[ep.x, ep.y, s.rest_z + 0.0005], quat=quat)
    body.add_freejoint()
    body.add_geom(name='litter_geom', type=kinds[s.kind],
                  size=list(s.size) + [0.0] * (3 - len(s.size)),
                  mass=s.mass, friction=[ep.obj_friction, 0.004, 0.0002],
                  condim=CONDIM, rgba=[0.9, 0.2, 0.2, 1])
    if extra is not None:
        extra(spec)
    model = spec.compile()
    set_contacts(model, timeconst)
    return model


def set_contacts(model, timeconst=CONTACT_SOLREF[0]):
    """Give every geom of a compiled model the v2 contact settings."""
    model.geom_solref[:] = [timeconst, CONTACT_SOLREF[1]]
    model.geom_solimp[:] = CONTACT_SOLIMP


def object_quat(lying, yaw):
    """Quaternion (w x y z): cylinder axis horizontal if lying, then yaw."""
    half = yaw / 2.0
    qz = np.array([math.cos(half), 0.0, 0.0, math.sin(half)])
    if not lying:
        return qz
    qx = np.array([math.cos(math.pi / 4), math.sin(math.pi / 4), 0.0, 0.0])
    return _qmul(qz, qx)


def _qmul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
                     w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
                     w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])
