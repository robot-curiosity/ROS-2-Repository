"""One grasp episode in MuJoCo (SIM ONLY). See README.md for the protocol.

``GraspSim`` gives a policy the same three things dev's arm code uses: a
backend with ``read()`` / ``write(pose)`` (joint values in degrees, gripper
0-100 mapped linearly onto the jaw joint range) and a simulated ``clock`` / ``sleep`` so
dev's ``arm_safety.run_moves`` runs unchanged on simulated time.
"""
import math

import mujoco
import numpy as np

from grasp_bench import scene

LIFT_GOAL = 0.10        # m the object must rise
HOLD_S = 2.0            # s the final command is held before judging
HELD_DIST = 0.10        # m max object-to-gripper distance to count as held
HARD_FLOOR_N = 5.0      # N, a floor contact harder than this is "hard"
CONTACT_EVERY = 10      # check contacts every N physics steps (0.02 s)
SETTLE_S = 0.5


class GraspSim:
    """MuJoCo scene plus bookkeeping for one episode."""

    def __init__(self, ep, stow, mount=None, contact_scale=1.0, extra=None):
        self.ep = ep
        self.mount = tuple(scene.MOUNT if mount is None else mount)
        self.model = scene.build(ep, self.mount, contact_scale, extra)
        self.dt = float(self.model.opt.timestep)
        self.data = mujoco.MjData(self.model)
        m = self.model
        self.jadr = [m.joint(n).qposadr[0] for n in scene.JOINTS]
        self.site = m.site('gripperframe').id
        self.obj_adr = m.joint(m.body('litter').jntadr[0]).qposadr[0]
        self.floor = m.geom('floor').id
        arm = {m.body(n).id for n in scene.ARM_BODIES}
        self.arm_geoms = {i for i in range(m.ngeom)
                          if m.geom_bodyid[i] in arm}
        scale = ep.torque_scale
        for i, name in enumerate(scene.JOINTS):
            f = scene.BASE_FORCE * scale
            if name == 'gripper':
                f *= scene.GRIPPER_FORCE_FRACTION
            m.actuator_forcerange[i] = [-f, f]
        self.target = self._to_rad(stow)
        self.cmd = self.target.copy()
        self.step_count = 0
        self.floor_contacts = 0
        self.floor_force_max = 0.0
        self.max_rise = 0.0
        d = self.data
        d.qpos[self.jadr] = self.cmd
        d.ctrl[:6] = self.cmd
        mujoco.mj_forward(m, d)
        self.rest_z = float(d.qpos[self.obj_adr + 2])
        self._steps(int(SETTLE_S / self.dt))
        self.rest_z = float(d.qpos[self.obj_adr + 2])
        self.rest_xy = d.qpos[self.obj_adr:self.obj_adr + 2].copy()
        self._quat0 = d.qpos[self.obj_adr + 3:self.obj_adr + 7].copy()
        self.floor_contacts = 0
        self.floor_force_max = 0.0
        self.t0 = d.time

    # retries (M3) ---------------------------------------------------------
    def begin_attempt(self, ep):
        """Start a new attempt on the object where it lies now.

        ``ep`` is the episode the policy will read (new estimate); the counters
        of the last attempt are cleared and the rise is measured from the
        object's current height.
        """
        self.ep = ep
        self.max_rise = 0.0
        self.floor_contacts = 0
        self.floor_force_max = 0.0
        self.rest_z = self.object_z()
        self.rest_xy = self.object_pos()[:2].copy()
        self.t0 = self.data.time

    def object_state(self):
        """(x, y, z, tilt_cos, yaw_change) of the object now.

        ``tilt_cos`` is 1 when it has the posture it started with (any yaw),
        less when it tipped; ``yaw_change`` is the turn about the vertical axis
        since the start (rad). Only meaningful while the posture is kept.
        """
        a = self.obj_adr
        pos = self.data.qpos[a:a + 3]
        quat = self.data.qpos[a + 3:a + 7]
        rot = np.zeros(9)
        mujoco.mju_quat2Mat(rot, quat)
        rot = rot.reshape(3, 3)
        rot0 = np.zeros(9)
        mujoco.mju_quat2Mat(rot0, self._quat0)
        rel = rot @ rot0.reshape(3, 3).T
        return (float(pos[0]), float(pos[1]), float(pos[2]),
                float(rel[2, 2]), math.atan2(rel[1, 0], rel[0, 0]))

    # direct state setting (positive control only) -------------------------
    def set_arm(self, pose_deg):
        """Put the arm at a pose instantly (used only by the control)."""
        q = self._to_rad(pose_deg)
        self.data.qpos[self.jadr] = q
        self.data.qvel[:] = 0.0
        self.target = q.copy()
        self.cmd = q.copy()
        self.data.ctrl[:6] = q
        mujoco.mj_forward(self.model, self.data)

    def set_object(self, pos, quat):
        """Put the object at pos with quaternion quat (w x y z)."""
        a = self.obj_adr
        self.data.qpos[a:a + 3] = pos
        self.data.qpos[a + 3:a + 7] = quat
        self.data.qvel[:] = 0.0
        mujoco.mj_forward(self.model, self.data)
        self.rest_z = float(pos[2])
        self.rest_xy = np.asarray(pos[:2], float)

    # backend used by arm_safety.run_moves ---------------------------------
    def read(self):
        """Joint values in degrees; gripper as 0-100 (scene.gripper_deg)."""
        out = [math.degrees(self.data.qpos[a]) for a in self.jadr]
        out[-1] = scene.gripper_units(out[-1])
        return out

    def write(self, pose):
        """Command a pose (degrees); the servo lag filter follows it."""
        self.target = self._to_rad(pose)

    def last_command(self):
        """The last pose written (degrees, gripper 0-100), NOT the measured
        one. A move must start from this, or a stalled gripper's command
        jumps back to its measured value and the squeeze drops (TODO item 56)."""
        out = list(np.degrees(self.target))
        out[-1] = scene.gripper_units(out[-1])
        return out

    def gripper_load(self):
        """Gripper servo load, 0-1: the torque the servo is applying as a
        fraction of its limit (what an STS3215 reports as present load, in
        magnitude). Not part of any score; feedback policies (R6) read it."""
        lim = float(self.model.actuator_forcerange[5][1])
        return abs(float(self.data.actuator_force[5])) / lim if lim else 0.0

    @staticmethod
    def _to_rad(pose):
        pose = np.asarray(pose, float).copy()
        pose[-1] = scene.gripper_deg(pose[-1])
        return np.radians(pose)

    def clock(self):
        """Simulated time in seconds."""
        return float(self.data.time)

    def sleep(self, seconds):
        """Advance the physics by `seconds` of simulated time."""
        self._steps(max(1, int(round(seconds / self.dt))))

    # physics --------------------------------------------------------------
    def _steps(self, n):
        m, d = self.model, self.data
        tau = self.ep.servo_lag_s
        alpha = 1.0 if tau <= 0 else self.dt / (tau + self.dt)
        for _ in range(n):
            self.cmd += alpha * (self.target - self.cmd)
            d.ctrl[:6] = self.cmd
            mujoco.mj_step(m, d)
            self.step_count += 1
            if self.step_count % CONTACT_EVERY == 0:
                self._monitor()

    def _monitor(self):
        m, d = self.model, self.data
        for i in range(d.ncon):
            c = d.contact[i]
            a, b = c.geom1, c.geom2
            if self.floor in (a, b):
                other = b if a == self.floor else a
                if other in self.arm_geoms:
                    force = np.zeros(6)
                    mujoco.mj_contactForce(m, d, i, force)
                    self.floor_contacts += 1
                    self.floor_force_max = max(self.floor_force_max,
                                               float(force[0]))
        self.max_rise = max(self.max_rise, self.object_z() - self.rest_z)

    # measurements ---------------------------------------------------------
    def object_pos(self):
        return self.data.qpos[self.obj_adr:self.obj_adr + 3].copy()

    def object_z(self):
        return float(self.data.qpos[self.obj_adr + 2])

    def judge(self):
        """Hold the last command for HOLD_S, then score (README protocol)."""
        self.sleep(HOLD_S)
        return self.score()

    def score(self):
        """Score the current state (judge() calls this after the hold)."""
        self._monitor()
        pos = self.object_pos()
        site = self.data.site_xpos[self.site]
        rise = float(pos[2] - self.rest_z)
        dist = float(np.linalg.norm(pos - site))
        held = rise >= LIFT_GOAL and dist <= HELD_DIST
        return {
            'success': int(held),
            'lifted': int(self.max_rise >= LIFT_GOAL),
            'rise_final_m': round(rise, 4),
            'max_rise_m': round(self.max_rise, 4),
            'obj_to_gripper_m': round(dist, 4),
            'moved_m': round(float(np.linalg.norm(
                pos[:2] - self.rest_xy)), 4),
            'floor_contact': int(self.floor_contacts > 0),
            'floor_hard': int(self.floor_force_max > HARD_FLOOR_N),
            'floor_force_max_n': round(self.floor_force_max, 2),
            'time_s': round(self.data.time - self.t0 - HOLD_S, 2),
        }
