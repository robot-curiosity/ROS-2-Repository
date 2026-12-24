"""Camera blind spot and positioning error study. SIMULATION AND GEOMETRY ONLY: nothing measured, no hardware.

Run with any Python that has numpy (add matplotlib for the plots):  python study.py [--plots]
Writes results.json (and the PNGs) next to this file. Extends research/camera_gap (R3) with the corrected geometry
(docs/ROBOT_GEOMETRY.md), the arm's real reach, other lenses and mounts, and errors R3 left out.

Frame: x forward, y left from base_link, z up from the FLOOR. Pinhole camera, no lens distortion. Units: metres, degrees.
"""
import json
import math
import sys
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, replace
from functools import lru_cache
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))
from so101_pickup.kinematics import SO101Kinematics  # noqa: E402

URDF = HERE.parents[1] / "upstream/SO101/so101_new_calib.urdf"
ARM_X, SHELF_Z = 0.267, 0.2005 + 0.0024      # arm model origin; its base bottom is 2.4 mm below the origin
PAN_X = ARM_X + 0.0388
SHELF_FRONT = ARM_X + 0.115 / 2              # if the shelf is centred on the arm base
NEAR_X = 0.36                                # dev's near limit: shelf front + a can radius
M_BOTTOM, M_OTHER = 0.10, 0.05               # image margins, as in R3
T = lambda d: math.tan(math.radians(d) / 2)  # noqa: E731


def fov(tan_h, tan_v):
    return 2 * math.degrees(math.atan(tan_h)), 2 * math.degrees(math.atan(tan_v))


STD = (66.0, 41.0)                           # published, full sensor, landscape
WIDE = (102.0, 67.0)
CROP43 = fov(T(66) * (3072 / 4608) * 0.75, T(41) * (1728 / 2592))   # 1536x864 mode, then 4:3


@dataclass(frozen=True)
class Cam:
    name: str
    x: float = 0.248
    y: float = -0.1575
    h: float = 0.627
    pitch: float = 35.0
    yaw: float = 0.0
    roll: float = 0.0
    hfov: float = STD[0]
    vfov: float = STD[1]

    def portrait(self):
        return replace(self, hfov=self.vfov, vfov=self.hfov)


def axes(pitch, yaw, roll):
    """Camera forward, right, down unit vectors (3, N) for arrays of degrees."""
    p, w, r = (np.radians(np.asarray(a, float)) for a in (pitch, yaw, roll))
    f = np.stack(np.broadcast_arrays(np.cos(p) * np.cos(w), np.cos(p) * np.sin(w), -np.sin(p)))
    rt = np.stack(np.broadcast_arrays(np.sin(w), -np.cos(w), 0 * p))
    dn = np.stack(np.broadcast_arrays(-np.sin(p) * np.cos(w), -np.sin(p) * np.sin(w), -np.cos(p)))
    return f, np.cos(r) * rt + np.sin(r) * dn, -np.sin(r) * rt + np.cos(r) * dn


def project(P, c, d=None):
    """Points (3, N) -> normalized image (u, v), NaN behind the camera. d: added errors per parameter."""
    d = d or {}
    g = lambda k: getattr(c, k) + d.get(k, 0.0)  # noqa: E731
    f, r, dn = axes(g("pitch"), g("yaw"), g("roll"))
    f, r, dn = (a.reshape(3, -1) for a in (f, r, dn))
    v = P - np.stack(np.broadcast_arrays(g("x"), g("y"), g("h"))).reshape(3, -1)
    z = (f * v).sum(0)
    z = np.where(z > 1e-6, z, np.nan)
    s = 1 + d.get("focal", 0.0)
    return 0.5 + s * (r * v).sum(0) / z / (2 * T(c.hfov)), 0.5 + s * (dn * v).sum(0) / z / (2 * T(c.vfov))


def to_floor(u, v, c, z=0.0):
    f, r, dn = axes(c.pitch, c.yaw, c.roll)
    ray = f.reshape(3, 1) + (u - .5) * 2 * T(c.hfov) * r.reshape(3, 1) + (v - .5) * 2 * T(c.vfov) * dn.reshape(3, 1)
    t = (z - c.h) / np.where(ray[2] < -1e-9, ray[2], np.nan)
    return c.x + t * ray[0], c.y + t * ray[1]


def visible(xy, c, mb=M_BOTTOM, mo=M_OTHER):
    u, v = project(np.vstack([xy.T, np.zeros(len(xy))]), c)
    with np.errstate(invalid="ignore"):
        return (u >= mo) & (u <= 1 - mo) & (v >= mo) & (v <= 1 - mb)


def x_range(c, y=0.0, **kw):
    xs = np.arange(0, 6, 0.0025)
    ok = np.flatnonzero(visible(np.c_[xs, 0 * xs + y], c, **kw))
    return (float(xs[ok[0]]), float(xs[ok[-1]])) if len(ok) else (None, None)


# ---------------------------------------------------------------- arm reach
def reach(job):
    """(min, max) distance from the pan axis the tip can reach, from IK at pan 0, 5 mm steps out from the middle."""
    tip_z, tilt = job
    kin, xs, good = SO101Kinematics(URDF), np.arange(0.06, 0.46, 0.005), []
    mid = int(np.argmin(abs(xs - (0.20 if tilt < 20 else 0.26))))
    for order in (range(mid, len(xs)), range(mid - 1, -1, -1)):
        seed, missed = None, 0
        for i in order:
            r = kin.solve([xs[i], 0.0, tip_z - SHELF_Z], tilt_rad=math.radians(tilt), seed=seed)
            if r.ok:
                good.append(xs[i] - 0.0388)
                seed, missed = r.q[:4], 0
            else:
                missed += 1
                if missed == 2:
                    break
    return round(min(good), 4), round(max(good), 4)


def reach_grid(rng, step=0.005, near=NEAR_X):
    gx, gy = np.meshgrid(np.arange(near, 0.80, step), np.arange(-0.45, 0.4501, step))
    r = np.hypot(gx - PAN_X, gy)
    ok = (r >= rng[0]) & (r <= rng[1])
    return np.c_[gx[ok], gy[ok]]


def hover_arm(kin, xy, tip_above=0.08):
    """Points along the arm (K, 3) while it hovers straight above each target; None where it cannot."""
    out, names = [], ["shoulder_link", "upper_arm_link", "lower_arm_link", "wrist_link", "gripper_link", "gripper_frame_link"]
    solve = lru_cache(None)(lambda mm: kin.solve([mm / 1000 + 0.0388, 0, 0.03 + tip_above - SHELF_Z], tilt_rad=0.0))
    for x, y in xy:
        r = solve(5 * round(math.hypot(x - PAN_X, y) * 200))       # the arm's shape changes little within 5 mm
        if not r.ok:
            out.append(None)
            continue
        fr, a = kin.frames(r.q), math.atan2(y, x - PAN_X)
        p = np.array([fr[n][:3, 3] for n in names])
        lx = p[:, 0] - 0.0388
        p = np.c_[PAN_X + lx * math.cos(a) - p[:, 1] * math.sin(a), lx * math.sin(a) + p[:, 1] * math.cos(a), p[:, 2] + SHELF_Z]
        out.append(np.concatenate([np.linspace(q, w, 15) for q, w in zip(p[:-1], p[1:])]))
    return out


def occluded(arms, xy, c, radius=0.035):
    """Share of targets whose line of sight passes within `radius` (assumed arm half-width) of the hovering arm."""
    o, hit = np.array([c.x, c.y, c.h]), []
    for (x, y), arm in zip(xy, arms):
        if arm is not None:
            ray = np.linspace(0, 0.97, 80)[:, None] * (np.array([x, y, 0.02]) - o) + o
            hit.append(np.linalg.norm(ray[:, None] - arm[None], axis=2).min() < radius)
    return float(np.mean(hit))


# ---------------------------------------------------------------- error budget
POSE = ("x", "y", "h", "pitch", "yaw", "roll")
SCALE = dict(x=1e-3, y=1e-3, h=1e-3, pitch=0.1, yaw=0.1, roll=0.1)


@lru_cache(None)
def calib_cov(c, mark=0.0015, px=0.5, width=2304, far=1.3):
    """Covariance of the 6 pose values fitted from 16 floor marks (tape error `mark`, corner error `px`)."""
    lo, hi = x_range(c)
    xs, fr = np.linspace(lo + .02, min(hi, far) - .02, 4), []
    for x in xs:
        ys = np.arange(-1.5, 1.5, .01)
        ys = ys[visible(np.c_[0 * ys + x, ys], c)]
        fr += [(x, y) for y in np.linspace(ys[0], ys[-1], 4)]
    P = np.vstack([np.array(fr).T, np.zeros(16)])
    f0 = lambda d: np.concatenate([a.ravel() * s for a, s in zip(project(P, c, d), (width, width * 9 / 16))])  # noqa
    J = np.stack([(f0({k: SCALE[k]}) - f0({k: -SCALE[k]})) / 2 for k in POSE], 1)
    # marks: propagate tape error into pixels
    W = np.zeros((32, 32))
    for ax in (0, 1):
        e = np.zeros_like(P)
        e[ax] = 1e-4
        g = (np.concatenate([a * s for a, s in zip(project(P + e, c), (width, width * 9 / 16))]) - f0({})) / 1e-4
        gm = np.vstack([np.diag(g[:16]), np.diag(g[16:])])
        W += mark**2 * gm @ gm.T
    W += px**2 * np.eye(32)
    return np.linalg.inv(J.T @ np.linalg.solve(W, J))


@dataclass(frozen=True)
class Case:
    """One way of finding and picking an object. Every sigma is an ASSUMPTION unless the report says otherwise."""
    name: str
    cam: Cam
    grasp_x: float = 0.45
    calibrated: bool = True
    det_px: float = 4.0            # position noise in pixels of a 2304-wide image
    lens_px: float = 1.5           # remaining lens-model error, same pixels
    focal: float = 0.003           # focal length error (fraction)
    mount_deg: float = 0.2         # mast angle change since calibration
    radius_bias: float = 0.0       # object radius not corrected for (0.033 = can)
    radius_sd: float = 0.005       # error of the assumed radius after correction
    height_sd: float = 0.003       # floor unevenness / chassis tilt under the object
    odo_bias: float = 0.0
    odo_sd: float = 0.01
    drift: float = 1.0             # deg per metre
    heading: float = 0.5           # deg, direction of travel against the camera
    speed: float = 0.0             # m/s while the used image was taken
    delay: float = 0.0             # s, uncorrected image age
    delay_sd: float = 0.0
    frames_bias: float = 0.0       # gripper point G against K
    frames_sd: float = 0.0015      # camera frame to arm frame, robot offsets
    joint_sd: float = 0.3          # deg per joint, after gravity and zero correction
    joint_bias: float = 0.0
    corrected: bool = False        # gripper and object seen together, one correction before closing


@lru_cache(None)
def arm_jacobian(kin, x):
    """Horizontal tip motion (radial, sideways) in metres per degree of each joint, straight-down at floor point x."""
    r = kin.solve([x - ARM_X, 0, 0.02 - SHELF_Z], tilt_rad=0.0)
    p0 = kin.tcp_position(r.q)
    J = []
    for i in range(4):
        q = r.q.copy()
        q[i] += math.radians(1)
        J.append((kin.tcp_position(q) - p0))
    return np.array(J).T, r.ok


GROUPS = ("calibration", "lens", "detection", "object shape/height", "odometry", "timing", "frame offsets", "arm")


def simulate(k: Case, kin, only=None, n=40000, seed=7):
    """Horizontal error vectors (2, N) of gripper against object, metres. only: one error group."""
    rng = np.random.default_rng(seed)
    N = lambda s=1.0: s * rng.standard_normal(n)  # noqa: E731
    on = lambda g: 1.0 if only in (None, g) else 0.0  # noqa: E731
    near, _ = x_range(k.cam)
    look = max(near, k.grasp_x)
    drive = look - k.grasp_x
    P = np.vstack([np.full(n, look), np.zeros(n), np.zeros(n)])
    if k.calibrated:
        L = np.linalg.cholesky(calib_cov(k.cam))
        z = L @ rng.standard_normal((6, n))
        d = {p: z[i] * SCALE[p] for i, p in enumerate(POSE)}
        d["pitch"] = d["pitch"] + N(k.mount_deg)
        d["yaw"] = d["yaw"] + N(k.mount_deg)
    else:
        d = dict(x=N(.01), y=N(.01), h=N(.01), pitch=N(2.), yaw=N(2.), roll=N(1.))
    damp = 0.1 if k.corrected else 1.0            # shared by gripper and object, so mostly cancels
    d = {p: v * on("calibration") * damp for p, v in d.items()}
    d["focal"] = N(k.focal) * on("lens") * damp
    # what the camera sees: near edge of a lying cylinder, on a floor that is not quite where we think
    cot = (look - k.cam.x) / k.cam.h
    dist = math.hypot(look - k.cam.x, k.cam.y)
    tan_half = math.tan(math.atan2(k.cam.h, dist) / 2)
    toward = np.array([k.cam.x - look, k.cam.y]) / max(dist, 1e-9)
    s = on("object shape/height") * (k.radius_bias + N(k.radius_sd)) * tan_half
    hz = on("object shape/height") * N(k.height_sd)
    P[0] += toward[0] * (s - hz * dist / k.cam.h)
    P[1] += toward[1] * (s - hz * dist / k.cam.h)
    u, v = project(P, k.cam, d)
    pw = 1 / 2304
    m = math.sqrt(2) if k.corrected else 1.0
    u = u + on("detection") * m * N(k.det_px) * pw + on("lens") * damp * N(k.lens_px) * pw
    v = v + (on("detection") * m * N(k.det_px) + on("lens") * damp * N(k.lens_px)) * pw * T(k.cam.hfov) / T(k.cam.vfov)
    fx, fy = to_floor(u, v, k.cam)
    ex, ey = fx - look, fy
    o = on("odometry")
    ex = ex + o * drive * (k.odo_bias + N(k.odo_sd))
    ey = ey + o * drive * (np.radians(N(k.heading)) + np.radians(N(k.drift)) * drive / 2) * (drive > 0)
    ex = ex + on("timing") * k.speed * (k.delay + N(k.delay_sd))
    ey = ey + on("frame offsets") * (k.frames_bias + N(k.frames_sd * (0.5 if k.corrected else 1)))
    ex = ex + on("frame offsets") * N(k.frames_sd * (0.5 if k.corrected else 1))
    J, _ = arm_jacobian(kin, k.grasp_x)
    q = np.stack([N(k.joint_sd) + (k.joint_bias if i == 1 else 0) for i in range(4)])
    e = J[:2] @ q * on("arm")
    assert cot > 0
    return np.stack([ex + e[0], ey + e[1]])


def stats(e):
    r = np.hypot(*e) * 1000
    b = np.abs(e.mean(1)) * 1000
    return dict(rms=float(np.sqrt((r**2).mean())), bias=float(np.hypot(*b)), median=float(np.median(r)),
                p90=float(np.percentile(r, 90)), within5=float((r <= 5).mean()), within10=float((r <= 10).mean()))


NOW = Cam("current mount (CAD), full sensor")
CLOSE = Cam("low beside the arm", 0.30, -0.16, 0.40, 60, 40)
CASES = [
    Case("1. Today: CAD pose, blind drive", NOW, grasp_x=0.40, calibrated=False, det_px=11, lens_px=8, focal=0.03,
         radius_bias=0.033, radius_sd=0.012, height_sd=0.005, odo_bias=0.025, odo_sd=0.014, drift=2.7, heading=1.0,
         speed=0.2, delay=0.20, delay_sd=0.03, frames_bias=0.012, frames_sd=0.010, joint_sd=1.0),
    Case("2. Same mount, all errors corrected, blind drive", NOW, speed=0.12, delay_sd=0.02),
    Case("3. Standard lens at 45 deg, corrected, short drive", replace(NOW, pitch=45), speed=0.12, delay_sd=0.02),
    Case("4. One wide camera at 55 deg, stop and look", replace(NOW, pitch=55, hfov=WIDE[0], vfov=WIDE[1]), lens_px=3.0),
    Case("5. Second standard camera on the mast, 68 deg", replace(NOW, pitch=68)),
    Case("6. Second camera low beside the arm", CLOSE),
    Case("7. Case 6 plus one visual correction", CLOSE, corrected=True, joint_sd=0.15),
]


def self_check(kin):
    """Same numbers as dev's projection and ROBOT_GEOMETRY.md, and projection round trip."""
    lo, hi = x_range(NOW, y=NOW.y, mb=0, mo=0)
    assert abs(lo - 0.68) < 0.005 and abs(hi - 2.67) < 0.01, (lo, hi)
    rng = np.random.default_rng(0)
    c = Cam("t", 0.3, -0.1, 0.5, 48, 12, 3, 80, 50)
    xy = np.c_[rng.uniform(.5, 1, 50), rng.uniform(-.2, .3, 50)]
    u, v = project(np.vstack([xy.T, np.zeros(50)]), c)
    assert np.allclose(np.stack(to_floor(u, v, c)).T, xy)
    quiet = replace(CASES[3], calibrated=True, det_px=0, lens_px=0, focal=0, mount_deg=0, radius_sd=0, height_sd=0,
                    frames_sd=0, joint_sd=0)
    assert np.hypot(*simulate(quiet, kin, only="detection")).max() < 1e-9
    e = simulate(replace(quiet, speed=0.2, delay=0.2), kin, only="timing")
    assert np.allclose(np.hypot(*e), 0.04)


def _job(job):
    key, case, only = job
    global _KIN
    _KIN = globals().get("_KIN") or SO101Kinematics(URDF)
    return key, stats(simulate(case, _KIN, only=only))


def main():
    kin = SO101Kinematics(URDF)
    self_check(kin)
    R = {"fov_deg": {"standard": STD, "wide": WIDE, "standard, 1536x864 mode then 4:3": CROP43}}
    heights = [(z, t) for z in (0.015, 0.03) for t in (0, 15, 30)]
    with ProcessPoolExecutor(3) as ex:
        R["reach_from_pan_axis"] = {f"tip {int(z*1000)} mm, tilt {t}": r for (z, t), r in zip(heights, ex.map(reach, heights))}
    down = R["reach_from_pan_axis"]["tip 15 mm, tilt 0"]
    R["reach_x_ahead"] = {k: [round(PAN_X + a, 4) for a in v] for k, v in R["reach_from_pan_axis"].items() if v}
    W = reach_grid(down)
    R["workspace_area_m2"] = len(W) * 0.005**2
    cov = lambda c, **kw: float(visible(W, c, **kw).mean())  # noqa: E731

    crop = replace(NOW, hfov=CROP43[0], vfov=CROP43[1])
    rows = {}
    wide = replace(NOW, hfov=WIDE[0], vfov=WIDE[1])
    cands = {"standard 35 (current)": NOW, "standard 35, cropped 4:3 stream": crop,
             **{f"standard {p}": replace(NOW, pitch=p) for p in (45, 55, 65, 68, 70, 75)},
             **{f"standard portrait {p}": replace(NOW, pitch=p).portrait() for p in (45, 50, 55, 60)},
             **{f"wide {p}": replace(wide, pitch=p) for p in (35, 40, 45, 50, 55, 60)},
             **{f"standard 45, x {x}": replace(NOW, pitch=45, x=x) for x in (0.0, 0.1, 0.4)},
             **{f"wide 50, x {x}": replace(wide, pitch=50, x=x) for x in (0.15, 0.35, 0.45)},
             **{f"wide 50, height {h}": replace(wide, pitch=50, h=h) for h in (0.45, 0.8)},
             "close: beside shelf, std, h 0.40": CLOSE,
             "close: beside shelf, wide, h 0.30": Cam("c", 0.30, -0.16, 0.30, 55, 40, 0, *WIDE),
             "wrist: std, 0.25 m above centre": Cam("w", 0.46, 0, 0.25, 89.9),
             "wrist: wide, 0.20 m above centre": Cam("w", 0.46, 0, 0.20, 89.9, 0, 0, *WIDE)}
    occ_pts = W[:: max(1, len(W) // 60)]
    arms = hover_arm(kin, occ_pts)
    for n, c in cands.items():
        lo, hi = x_range(c)
        lo0, hi0 = x_range(c, mb=0, mo=0)
        mm = np.hypot(*(np.array(to_floor(*(a + s for a, s in zip(project(np.array([[max(lo or 1, .45)], [0], [0]]), c),
                      (1 / 2304, 0))), c)).ravel() - np.array([max(lo or 1, .45), 0]))) * 1000 if lo else None
        rows[n] = dict(near=lo, far=hi, near_bare=lo0, far_bare=hi0, reach_seen=cov(c), reach_seen_bare=cov(c, mb=0, mo=0),
                       blind_to_045=None if lo is None else max(0, lo - .45), mm_per_px2304=float(mm) if lo else None,
                       hidden_by_hovering_arm=None if n.startswith("wrist") else [round(occluded(arms, occ_pts, c, r), 2) for r in (.02, .035, .05)])
    R["cameras"] = rows

    pit, hts = np.arange(25, 91, 2.5), np.arange(0.35, 0.951, 0.05)
    R["sweep"] = {"pitch": pit.tolist(), "height": hts.round(2).tolist()}
    for lens, base in (("standard", NOW), ("wide", wide)):
        g = [[(cov(replace(base, pitch=p, h=h)), x_range(replace(base, pitch=p, h=h))[1]) for p in pit] for h in hts]
        R["sweep"][lens] = {"seen": [[a for a, _ in r] for r in g], "far": [[b for _, b in r] for r in g]}
    fine = np.arange(25, 90.1, 0.5)
    lim = {}
    for lens, base in (("standard", NOW), ("standard portrait", NOW.portrait()), ("wide", wide)):
        full = [(p, x_range(replace(base, pitch=p))[1]) for p in fine if cov(replace(base, pitch=p)) >= 0.95]
        lim[lens] = dict(best=max((cov(replace(base, pitch=p)), p) for p in fine),
                         pitch_for_95=(full[0][0], full[-1][0]) if full else None, far_at_first=full[0][1] if full else None)
    R["pitch_windows"] = lim

    # what one wrong field of view does: true cropped stream, projected as if 66 x 41
    bad = {}
    for x in (0.85, 1.0, 1.3, 1.6):
        u, v = project(np.array([[x], [0], [0.]]), crop)
        bx, by = to_floor(u, v, NOW)
        bad[x] = [round(float(bx[0]) - x, 3), round(float(by[0]), 3)]
    R["wrong_fov_error_m"] = bad

    # one-at-a-time: how much of each input alone gives 5 mm
    sens = {}
    for n, c, look in (("current, item at 0.76 m", NOW, 0.76), ("steep/wide, item at 0.45 m", replace(NOW, pitch=60), 0.45)):
        P = np.array([[look], [0], [0.]])
        shift = lambda **d: float(np.hypot(*(np.array(to_floor(*project(P, c, d), c)).ravel() - [look, 0]))) * 1000  # noqa
        dist = math.hypot(look - c.x, c.y)
        sens[n] = {"mm per deg pitch": shift(pitch=1.), "mm per deg yaw": shift(yaw=1.), "mm per deg roll": shift(roll=1.),
                   "mm per mm camera height": shift(h=.001), "mm per mm object height": dist / c.h,
                   "mm per 1 % focal": shift(focal=.01), "can radius (33 mm) ignored": 33 * math.tan(math.atan2(c.h, dist) / 2)}
    R["sensitivity"] = sens
    J, ok = arm_jacobian(kin, 0.45)
    R["arm_mm_per_deg"] = dict(ik_ok=ok, joints=["pan", "lift", "elbow", "wrist_flex"], forward=(J[0] * 1000).tolist(),
                               sideways=(J[1] * 1000).tolist(), up=(J[2] * 1000).tolist())

    rnd = ("det_px", "lens_px", "focal", "mount_deg", "radius_sd", "height_sd", "odo_sd", "drift", "heading", "delay_sd",
           "frames_sd", "joint_sd")
    k2 = CASES[1]
    steps = [("today", {}), ("match image time to odometry", dict(delay=0.0)),
             ("calibrate camera on the robot", dict(calibrated=True, lens_px=k2.lens_px, focal=k2.focal)),
             ("agree the gripper point, measure offsets", dict(frames_bias=0., frames_sd=.0015)),
             ("correct for object radius", dict(radius_bias=0., radius_sd=.005)),
             ("calibrate odometry, pick at 0.45 m", dict(odo_bias=0., odo_sd=.01, drift=1., heading=.5, grasp_x=.45)),
             ("refine the outline at full resolution", dict(det_px=4.)),
             ("correct joint zeros and gravity sag", dict(joint_sd=.3)),
             ("slow down before the last look", dict(speed=.12, delay_sd=.02, height_sd=.003))]
    jobs, k = [], CASES[0]
    for c in CASES:
        jobs += [(("budget", c.name, g), c, g) for g in (None, *GROUPS)]
        if c is not CASES[0]:
            jobs += [(("stress", f, c.name), replace(c, **{a: getattr(c, a) * f for a in rnd}), None) for f in (0.5, 1.5, 2.0)]
    for n, ch in steps:
        k = replace(k, **ch)
        jobs.append((("fix_order_from_today", n, None), k, None))
    with ProcessPoolExecutor(3) as ex:
        res = dict(ex.map(_job, jobs, chunksize=4))
    R["budget"] = {c.name: dict(blind_drive=max(0, x_range(c.cam)[0] - c.grasp_x), total=res["budget", c.name, None],
                                sources={g: res["budget", c.name, g]["rms"] for g in GROUPS}) for c in CASES}
    R["stress"] = {f: {c.name: res["stress", f, c.name] for c in CASES[1:]} for f in (0.5, 1.5, 2.0)}
    R["shrink_random_errors_to"] = {c.name: {"rms 5 mm": 5 / res["budget", c.name, None]["rms"],
                                             "90 % within 5 mm": 5 / res["budget", c.name, None]["p90"]} for c in CASES[1:]}
    R["fix_order_from_today"] = {n: res["fix_order_from_today", n, None] for n, _ in steps}
    # pixels across a 66 mm can 1.5 m ahead when the whole image is shrunk to 640 wide, and depth of field
    rng15 = math.hypot(1.5 - NOW.x, NOW.h)
    R["can_px_at_1.5m_in_640"] = {n: 0.066 / rng15 * 640 / (2 * T(f)) for n, f in (("standard", 66), ("wide", 102))}
    R["hyperfocal_m_2304_mode"] = {n: f * f / (N_ * 0.0028) / 1000 for n, f, N_ in (("standard", 4.74, 1.8), ("wide", 2.75, 2.2))}
    json.dump(R, open(HERE / "results.json", "w"), indent=1, default=float)
    if "--plots" in sys.argv:
        import plots
        plots.draw(R, W, NOW, crop, wide, CASES, kin)
    return R


if __name__ == "__main__":
    r = main()
    r.pop("sweep")
    rnd_ = lambda o: ({k: rnd_(v) for k, v in o.items()} if isinstance(o, dict) else [rnd_(v) for v in o]  # noqa: E731
                      if isinstance(o, (list, tuple)) else round(float(o), 3) if isinstance(o, (float, np.floating)) else o)
    for k_, v_ in r.items():
        print("##", k_)
        for a_, b_ in (v_.items() if isinstance(v_, dict) else [("", v_)]):
            print("  ", a_, json.dumps(rnd_(b_), default=float))
