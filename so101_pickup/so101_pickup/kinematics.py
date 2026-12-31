"""SO-101 forward/inverse kinematics straight from the pinned upstream URDF (numpy only).

Frames and units
- Base frame = URDF `base_link`. Metres. Joint angles in radians, URDF sign/zero
  convention of `so101_new_calib.urdf` (zero = mid-range pose).
- Tool centre point (TCP) = URDF `gripper_frame_link`.
- The "approach axis" is +Z of the TCP frame, pointing out along the fingers. A top-down grasp means approach == -Z_base.

The arm has 5 DOF, so a TCP position plus an approach direction lying in the
vertical plane through the base is the most that can be specified; yaw of the jaw
about the approach axis is set by wrist_roll alone.
"""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import numpy as np

ARM_JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
TCP_LINK = "gripper_frame_link"
# IK solutions stay this far inside the URDF limits, so interpolation round-off and
# small calibration error cannot push a planned waypoint past a limit.
IK_LIMIT_MARGIN_RAD = math.radians(2.0)
_EYE4 = np.eye(4)


def rpy_to_matrix(r: float, p: float, y: float) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def axis_angle(axis: np.ndarray, angle: float) -> np.ndarray:
    a = axis / np.linalg.norm(axis)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * (k @ k)


@dataclass
class UrdfJoint:
    name: str
    type: str
    parent: str
    child: str
    T_origin: np.ndarray
    axis: np.ndarray
    lower: float
    upper: float


@dataclass
class IKResult:
    q: np.ndarray            # 5 arm joints, rad
    ok: bool
    pos_err_m: float
    dir_err_rad: float
    tilt_rad: float          # approach tilt from straight-down that was used
    message: str


class SO101Kinematics:
    def __init__(self, urdf_path: str | Path):
        root = ET.parse(str(urdf_path)).getroot()
        joints: dict[str, UrdfJoint] = {}
        for j in root.findall("joint"):
            o = j.find("origin")
            xyz = np.array([float(v) for v in (o.get("xyz", "0 0 0").split())]) if o is not None else np.zeros(3)
            rpy = [float(v) for v in (o.get("rpy", "0 0 0").split())] if o is not None else [0, 0, 0]
            T = np.eye(4)
            T[:3, :3] = rpy_to_matrix(*rpy)
            T[:3, 3] = xyz
            ax = j.find("axis")
            axis = np.array([float(v) for v in ax.get("xyz").split()]) if ax is not None else np.zeros(3)
            lim = j.find("limit")
            lo = float(lim.get("lower")) if lim is not None else 0.0
            hi = float(lim.get("upper")) if lim is not None else 0.0
            joints[j.get("name")] = UrdfJoint(j.get("name"), j.get("type"), j.find("parent").get("link"),
                                              j.find("child").get("link"), T, axis, lo, hi)
        by_child = {j.child: j for j in joints.values()}
        chain = []
        link = TCP_LINK
        while link in by_child:
            j = by_child[link]
            chain.append(j)
            link = j.parent
        self.base_link = link
        self.chain = list(reversed(chain))
        names = [j.name for j in self.chain if j.type == "revolute"]
        if names != ARM_JOINTS:
            raise ValueError(f"unexpected revolute chain {names}")
        self.joints = joints
        self.lower = np.array([joints[n].lower for n in ARM_JOINTS])
        self.upper = np.array([joints[n].upper for n in ARM_JOINTS])
        self.gripper_limits = (joints["gripper"].lower, joints["gripper"].upper)
        # Approach axis: +Z of gripper_frame_link (upstream flips gripper_link by pi about
        # y, so +Z points out along the fingers; verified: at q=0 it is +X_base).
        self.approach_local = np.array([0.0, 0.0, 1.0])

        self._fk_parts = self._fixed_parts()

    def _fixed_parts(self):
        """[(fixed transform up to the first turning axis,)], then per turning joint (name, K, K squared, fixed transform after it)."""
        first, parts = np.eye(4), []
        for j in self.chain:
            if parts:
                parts[-1][3] = parts[-1][3] @ j.T_origin
            else:
                first = first @ j.T_origin
            if j.type == "revolute":
                a = j.axis / np.linalg.norm(j.axis)
                k = np.zeros((4, 4))
                k[:3, :3] = [[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]]
                parts.append([j.name, k, k @ k, np.eye(4)])
        return [(first,), *map(tuple, parts)]

    # -- forward ---------------------------------------------------------------------
    def frames(self, q: np.ndarray) -> dict[str, np.ndarray]:
        """4x4 transform of every link on the chain, in the base frame."""
        q = np.asarray(q, dtype=float)
        T = np.eye(4)
        out = {self.base_link: T.copy()}
        i = 0
        for j in self.chain:
            T = T @ j.T_origin
            if j.type == "revolute":
                R = np.eye(4)
                R[:3, :3] = axis_angle(j.axis, q[i])
                T = T @ R
                i += 1
            out[j.child] = T.copy()
        return out

    def fk(self, q: np.ndarray) -> np.ndarray:
        """The same as frames(q)[TCP_LINK], about 5 times faster: IK calls it thousands of times per plan."""
        T = self._fk_parts[0][0]
        for (_, k, kk, after), a in zip(self._fk_parts[1:], np.asarray(q, dtype=float).tolist()):
            R = _EYE4 + math.sin(a) * k + (1 - math.cos(a)) * kk
            T = T @ R @ after
        return T

    def tcp_position(self, q) -> np.ndarray:
        return self.fk(q)[:3, 3]

    def approach_dir(self, q) -> np.ndarray:
        return self.fk(q)[:3, :3] @ self.approach_local

    def jaw_side(self, q) -> np.ndarray:
        """Horizontal unit vector from the fixed jaw (the TCP) towards the moving jaw."""
        d = -self.fk(q)[:3, 0]
        d[2] = 0.0
        return d / np.linalg.norm(d)

    def within_limits(self, q, margin_rad: float = 0.0) -> bool:
        q = np.asarray(q)[:5]
        eps = 1e-9
        return bool(np.all(q >= self.lower + margin_rad - eps) and np.all(q <= self.upper - margin_rad + eps))

    # -- inverse ---------------------------------------------------------------------
    @staticmethod
    def desired_dir(target_xy: np.ndarray, tilt_rad: float) -> np.ndarray:
        """Approach direction tilted `tilt_rad` from straight down, leaning outward from the base."""
        heading = math.atan2(target_xy[1], target_xy[0])
        return np.array([math.cos(heading) * math.sin(tilt_rad),
                         math.sin(heading) * math.sin(tilt_rad), -math.cos(tilt_rad)])

    def _residual(self, q4, wrist_roll, p_star, d_star, w_dir):
        q = np.append(q4, wrist_roll)
        T = self.fk(q)
        e_p = T[:3, 3] - p_star
        e_d = (T[:3, :3] @ self.approach_local) - d_star
        return np.concatenate([e_p, w_dir * e_d])

    def solve(self, p_star, tilt_rad: float = 0.0, wrist_roll: float = 0.0, seed=None,
              pos_tol_m: float = 0.002, dir_tol_rad: float = math.radians(3.0)) -> IKResult:
        p_star = np.asarray(p_star, dtype=float)
        d_star = self.desired_dir(p_star[:2], tilt_rad)
        w_dir = 0.05  # metres per unit direction error: balances mm against degrees
        lo, hi = self.lower[:4] + IK_LIMIT_MARGIN_RAD, self.upper[:4] - IK_LIMIT_MARGIN_RAD

        def evaluate(q4):
            q = np.append(q4, wrist_roll)
            pe = float(np.linalg.norm(self.tcp_position(q) - p_star))
            de = float(math.acos(np.clip(self.approach_dir(q) @ d_star, -1, 1)))
            return q, pe, de

        if seed is not None:
            # Fast path for path-following: start from the neighbouring waypoint only.
            q, pe, de = evaluate(self._dls(np.clip(np.asarray(seed, float)[:4], lo, hi), wrist_roll,
                                           p_star, d_star, w_dir, iters=60))
            if pe <= pos_tol_m and de <= dir_tol_rad and self.within_limits(q):
                return IKResult(q, True, pe, de, tilt_rad, "ok")
        pan = math.atan2(p_star[1], p_star[0])
        best = None
        # Sign of pan vs. atan2 is resolved numerically: try both and a few elbow seeds.
        for pan_s in (pan, -pan):
            for lift, elbow, wf in ((0.0, 0.0, 0.8), (-0.6, 0.6, 1.0), (0.3, 0.9, 0.2)):
                s0 = np.clip(np.array([pan_s, lift, elbow, wf]), lo, hi)
                q, pe, de = evaluate(self._dls(s0, wrist_roll, p_star, d_star, w_dir, iters=200))
                score = pe + 0.05 * de
                if best is None or score < best[0]:
                    best = (score, q, pe, de)
        _, q, pe, de = best
        ok = pe <= pos_tol_m and de <= dir_tol_rad and self.within_limits(q)
        msg = "ok" if ok else f"unreachable: pos err {pe*1000:.1f} mm, dir err {math.degrees(de):.1f} deg"
        return IKResult(q, ok, pe, de, tilt_rad, msg)

    def _dls(self, q4, wrist_roll, p_star, d_star, w_dir, iters=200):
        lo, hi = self.lower[:4] + IK_LIMIT_MARGIN_RAD, self.upper[:4] - IK_LIMIT_MARGIN_RAD
        lam = 1e-2
        r = self._residual(q4, wrist_roll, p_star, d_star, w_dir)
        for _ in range(iters):
            if np.linalg.norm(r) < 1e-7:
                break
            J = np.empty((6, 4))
            h = 1e-6
            for k in range(4):
                dq = q4.copy()
                dq[k] += h
                J[:, k] = (self._residual(dq, wrist_roll, p_star, d_star, w_dir) - r) / h
            step = np.linalg.solve(J.T @ J + lam * np.eye(4), -J.T @ r)
            q_new = np.clip(q4 + step, lo, hi)
            r_new = self._residual(q_new, wrist_roll, p_star, d_star, w_dir)
            if np.linalg.norm(r_new) < np.linalg.norm(r):
                q4, r, lam = q_new, r_new, max(lam / 3, 1e-6)
            else:
                lam *= 4
            if np.linalg.norm(step) < 1e-9:
                break
        return q4

    def solve_with_tilt_fallback(self, p_star, tilts_deg=(0, 10, 20, 30, 40, 50), **kw) -> IKResult:
        """Prefer straight-down; tilt outward only as far as needed (5-DOF limitation)."""
        last = None
        for t in tilts_deg:
            r = self.solve(p_star, tilt_rad=math.radians(t), **kw)
            if r.ok:
                return r
            last = r
        return last
