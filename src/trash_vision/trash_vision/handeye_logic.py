"""Camera-to-arm calibration maths (pure Python, no ROS, no numpy).

Used by ``calibrate_handeye`` and ``arm_touch_test`` (handeye.py).

calibrate_handeye: Bryan puts a can at N positions he measured from the
ARM BASE (x forward, y left, metres) and the detector's normalized floor
point (u, v) is recorded for each. ``fit_camera_pose`` then finds the camera
pose (x, y, height, pitch, yaw) relative to the arm base that best maps the
image points onto the measured floor points (least squares on the ground
plane, Levenberg-Marquardt with a numeric Jacobian and several starting
guesses). The projection is ``frame_transform.image_to_arm_base`` (same
maths as the detector's ``ground_projection``); field of view is fixed to
the detector's ``camera_hfov_deg``/``camera_vfov_deg``.

The detector's ground projection has no yaw, so the fitted yaw is a check:
above ``YAW_WARN_DEG`` the camera should be turned to face along the arm's
x axis and the calibration re-run. The residuals are also reported with yaw
forced to 0 ("as the detector will use it").

arm_touch_test: the arm hovers above the projected point and Bryan types how
far off the gripper is; ``touch_summary`` reports the average error.
"""
from dataclasses import replace
import math
import statistics

from trash_vision import frame_transform as ft

PARAM_NAMES = ('x', 'y', 'height', 'pitch_deg', 'yaw_deg')
MIN_POINTS = 3          # 6 equations for 5 unknowns
RECOMMENDED_POINTS = 6
YAW_WARN_DEG = 2.0      # detector has no yaw: re-aim the camera above this
RMS_WARN_M = 0.015      # residual RMS above this: check the measurements
OUTLIER_M = 0.03        # single point residual above this is flagged
MIN_SPREAD_M = 0.08     # points should span at least this in x and in y
MISS_PENALTY_M = 5.0    # residual used when a point projects off the floor

# Starting guesses for the fit (pitch deg, height m); x, y, yaw start at 0.
_STARTS = [(p, h) for p in (20.0, 40.0, 60.0, 80.0)
           for h in (0.15, 0.4, 0.8)]


def arm_base_to_image(x, y, cam):
    """Floor point (x, y) in the arm base frame -> normalized image (u, v).

    Inverse of frame_transform.image_to_arm_base. Returns None if the point
    is behind the camera or the camera is invalid. (u, v) may fall outside
    0..1 (outside the picture); see ``in_image``.
    """
    if cam.height <= 0.0:
        return None
    px, py = ft.arm_base_to_camera_ground((x, y), cam)
    p = math.radians(cam.pitch_deg)
    along = px * math.cos(p) + cam.height * math.sin(p)
    if along <= 1e-9:
        return None
    below = (cam.height * math.cos(p) - px * math.sin(p)) / along
    right = -py / along
    u = 0.5 + right / (2.0 * math.tan(math.radians(cam.hfov_deg) / 2.0))
    v = 0.5 + below / (2.0 * math.tan(math.radians(cam.vfov_deg) / 2.0))
    return u, v


def in_image(uv):
    """True if a normalized (u, v) is inside the picture."""
    return uv is not None and 0.0 <= uv[0] <= 1.0 and 0.0 <= uv[1] <= 1.0


def parse_position(text):
    """'x y' or 'x, y' in metres -> (x, y); '' -> None (done).

    Raises ValueError for anything else.
    """
    text = (text or '').strip()
    if not text:
        return None
    parts = text.replace(',', ' ').split()
    if len(parts) != 2:
        raise ValueError('type two numbers: x y (metres from the arm base)')
    x, y = float(parts[0]), float(parts[1])
    if not (math.isfinite(x) and math.isfinite(y)):
        raise ValueError('not a finite number')
    return x, y


def median_uv(targets):
    """Median normalized floor point of detector /vision/target dicts.

    Returns ((u, v), n) or (None, 0) if no sample had a floor point.
    """
    us, vs = [], []
    for t in targets or []:
        if not isinstance(t, dict) or not t.get('detected'):
            continue
        fp = t.get('floor_point_normalized') or {}
        try:
            u, v = float(fp['x']), float(fp['y'])
        except (KeyError, TypeError, ValueError):
            continue
        if math.isfinite(u) and math.isfinite(v):
            us.append(u)
            vs.append(v)
    if not us:
        return None, 0
    return (statistics.median(us), statistics.median(vs)), len(us)


def _camera(params, base):
    x, y, h, pitch, yaw = params
    return replace(base, x=x, y=y, height=h, pitch_deg=pitch, yaw_deg=yaw)


def point_errors(samples, cam):
    """(dx, dy) predicted minus measured per sample, None if off the floor.

    samples: list of dicts with 'uv' (u, v) and 'xy' (x, y) in arm base m.
    """
    out = []
    for s in samples:
        pred = ft.image_to_arm_base(s['uv'][0], s['uv'][1], cam)
        if pred is None:
            out.append(None)
        else:
            out.append((pred[0] - s['xy'][0], pred[1] - s['xy'][1]))
    return out


def _residuals(params, samples, base):
    if params[2] <= 0.0:
        return [MISS_PENALTY_M] * (2 * len(samples))
    r = []
    for e in point_errors(samples, _camera(params, base)):
        r.extend((MISS_PENALTY_M, MISS_PENALTY_M) if e is None else e)
    return r


def _cost(r):
    return sum(v * v for v in r)


def _solve(a, b):
    """Solve a small linear system by elimination; None if singular."""
    n = len(b)
    m = [list(a[i]) + [b[i]] for i in range(n)]
    for col in range(n):
        piv = max(range(col, n), key=lambda i: abs(m[i][col]))
        if abs(m[piv][col]) < 1e-15:
            return None
        m[col], m[piv] = m[piv], m[col]
        for i in range(col + 1, n):
            f = m[i][col] / m[col][col]
            for j in range(col, n + 1):
                m[i][j] -= f * m[col][j]
    out = [0.0] * n
    for i in range(n - 1, -1, -1):
        s = m[i][n] - sum(m[i][j] * out[j] for j in range(i + 1, n))
        out[i] = s / m[i][i]
    return out


def _lm(start, samples, base, free, iterations=200):
    """Levenberg-Marquardt from one start. free: indices of fitted params."""
    p = list(start)
    r = _residuals(p, samples, base)
    cost = _cost(r)
    lam = 1e-3
    for _ in range(iterations):
        cols = []
        for k in free:
            step = 1e-6 * max(1.0, abs(p[k]))
            q = list(p)
            q[k] += step
            rq = _residuals(q, samples, base)
            cols.append([(a - b) / step for a, b in zip(rq, r)])
        jtj = [[sum(ci * cj for ci, cj in zip(a, b)) for b in cols]
               for a in cols]
        jtr = [sum(ci * ri for ci, ri in zip(a, r)) for a in cols]
        improved = False
        while lam < 1e10:
            a = [[jtj[i][j] + (lam * jtj[i][i] + 1e-12 if i == j else 0.0)
                  for j in range(len(free))] for i in range(len(free))]
            delta = _solve(a, [-g for g in jtr])
            if delta is None:
                lam *= 10.0
                continue
            q = list(p)
            for idx, k in enumerate(free):
                q[k] += delta[idx]
            rq = _residuals(q, samples, base)
            cq = _cost(rq)
            if cq < cost:
                small = max(abs(d) for d in delta) < 1e-10
                p, r, cost = q, rq, cq
                lam = max(lam / 10.0, 1e-12)
                improved = True
                if small:
                    return p, cost
                break
            lam *= 10.0
        if not improved:
            break
    return p, cost


def fit_camera_pose(samples, hfov_deg=66.0, vfov_deg=41.0, fit_yaw=True):
    """Least-squares camera pose relative to the arm base.

    samples: list of {'xy': (x, y) measured from the arm base in metres,
    'uv': (u, v) normalized detector floor point}.
    Returns a RigCamera. Raises ValueError with fewer than MIN_POINTS
    samples or if no start gives a pose that keeps every point on the floor.
    """
    samples = list(samples or [])
    if len(samples) < MIN_POINTS:
        raise ValueError('need at least %d positions, got %d'
                         % (MIN_POINTS, len(samples)))
    base = ft.RigCamera(hfov_deg=float(hfov_deg), vfov_deg=float(vfov_deg))
    free = [0, 1, 2, 3, 4] if fit_yaw else [0, 1, 2, 3]
    best, best_cost = None, None
    for pitch, height in _STARTS:
        p, cost = _lm([0.0, 0.0, height, pitch, 0.0], samples, base, free)
        if best_cost is None or cost < best_cost:
            best, best_cost = p, cost
    cam = _camera(best, base)
    if any(e is None for e in point_errors(samples, cam)):
        raise ValueError('no camera pose puts every point on the floor: '
                         'check the typed positions and the detections')
    yaw = (cam.yaw_deg + 180.0) % 360.0 - 180.0
    return replace(cam, yaw_deg=yaw)


def residual_report(samples, cam):
    """Per-point residuals and summary for a fitted pose.

    Returns {'rows': [{i, xy, uv, error_m, dx, dy, outlier}], 'rms_m',
    'max_m'}. A point that projects off the floor has error_m None.
    """
    rows, sq = [], []
    for i, (s, e) in enumerate(zip(samples, point_errors(samples, cam))):
        row = {'i': i + 1, 'xy': tuple(s['xy']), 'uv': tuple(s['uv']),
               'dx': None, 'dy': None, 'error_m': None, 'outlier': True}
        if e is not None:
            err = math.hypot(e[0], e[1])
            row.update(dx=e[0], dy=e[1], error_m=err,
                       outlier=err > OUTLIER_M)
            sq.append(err * err)
        rows.append(row)
    finite = [r['error_m'] for r in rows if r['error_m'] is not None]
    return {
        'rows': rows,
        'rms_m': math.sqrt(sum(sq) / len(sq)) if sq else None,
        'max_m': max(finite) if finite else None,
    }


def warnings(samples, cam, report, report_no_yaw=None):
    """Plain-language problems with a calibration (empty list = good)."""
    out = []
    n = len(samples)
    if n < RECOMMENDED_POINTS:
        out.append('only %d positions: use %d or more for a reliable fit'
                   % (n, RECOMMENDED_POINTS))
    xs = [s['xy'][0] for s in samples]
    ys = [s['xy'][1] for s in samples]
    if xs and max(xs) - min(xs) < MIN_SPREAD_M:
        out.append('positions span only %.0f mm in x: spread them out '
                   'near and far' % (1000 * (max(xs) - min(xs))))
    if ys and max(ys) - min(ys) < MIN_SPREAD_M:
        out.append('positions span only %.0f mm in y: spread them left '
                   'and right' % (1000 * (max(ys) - min(ys))))
    if abs(cam.yaw_deg) > YAW_WARN_DEG:
        msg = ('camera yaw %.1f deg: the detector has no yaw, turn the '
               'camera to face straight along the arm x axis and re-run'
               % cam.yaw_deg)
        if report_no_yaw and report_no_yaw.get('rms_m') is not None:
            msg += ' (with yaw 0 the error is %.0f mm RMS)' % (
                1000 * report_no_yaw['rms_m'])
        out.append(msg)
    if report.get('rms_m') is not None and report['rms_m'] > RMS_WARN_M:
        out.append('residual %.0f mm RMS is large: re-measure the positions '
                   'or check the detector floor point' % (
                       1000 * report['rms_m']))
    bad = [r['i'] for r in report['rows'] if r['outlier']]
    if bad:
        out.append('check point(s) %s: off by more than %.0f mm'
                   % (', '.join(str(i) for i in bad), 1000 * OUTLIER_M))
    if not (5.0 <= cam.pitch_deg <= 89.0):
        out.append('pitch %.1f deg is implausible: check the positions'
                   % cam.pitch_deg)
    return out


def _num(value):
    text = ('%.4f' % value).rstrip('0').rstrip('.')
    if text in ('-0', ''):
        text = '0'
    return text + ('.0' if '.' not in text else '')


def yaml_lines(cam, mount_x=None, mount_y=None):
    """robot.yaml lines for the fitted pose.

    Returns {'rig': [...]} and, if the arm mount offset is given, also
    {'detector': [...]} for the robot (camera relative to base_link =
    camera relative to the arm base + mount offset; arm frame assumed
    parallel to base_link).
    """
    rig = ['camera_x_m: ' + _num(cam.x),
           'camera_y_m: ' + _num(cam.y),
           'camera_height_m: ' + _num(cam.height),
           'camera_pitch_deg: ' + _num(cam.pitch_deg),
           'camera_pose_measured: true']
    out = {'rig': rig}
    if mount_x is not None and mount_y is not None:
        out['detector'] = [
            'camera_x_m: ' + _num(cam.x + float(mount_x)),
            'camera_y_m: ' + _num(cam.y + float(mount_y)),
            'camera_height_m: ' + _num(cam.height),
            'camera_pitch_deg: ' + _num(cam.pitch_deg)]
    return out


def format_result(samples, cam, report, report_no_yaw, problems):
    """Terminal text for calibrate_handeye."""
    lines = ['camera pose relative to the arm base (fitted):',
             '  x %.3f m  y %+.3f m  height %.3f m  pitch %.1f deg  '
             'yaw %+.1f deg' % (cam.x, cam.y, cam.height, cam.pitch_deg,
                                cam.yaw_deg),
             '',
             '  #   measured x,y (m)     detector u,v     error (mm)']
    for r in report['rows']:
        err = ('off floor' if r['error_m'] is None
               else '%5.1f' % (1000 * r['error_m']))
        lines.append('  %-2d  %6.3f %+6.3f      %.3f %.3f      %s%s' % (
            r['i'], r['xy'][0], r['xy'][1], r['uv'][0], r['uv'][1], err,
            '  <- check' if r['outlier'] else ''))
    if report['rms_m'] is not None:
        lines.append('  RMS %.1f mm, max %.1f mm' % (
            1000 * report['rms_m'], 1000 * report['max_m']))
    if report_no_yaw and report_no_yaw.get('rms_m') is not None:
        lines.append('  with yaw forced to 0 (as the detector uses it): '
                     'RMS %.1f mm' % (1000 * report_no_yaw['rms_m']))
    lines.append('')
    if problems:
        lines.append('WARNINGS:')
        lines.extend('  - ' + p for p in problems)
    else:
        lines.append('fit looks good.')
    return '\n'.join(lines)


def calibrate(samples, hfov_deg=66.0, vfov_deg=41.0):
    """Fit, report and check. Returns a dict with everything to print."""
    cam = fit_camera_pose(samples, hfov_deg, vfov_deg)
    report = residual_report(samples, cam)
    report_no_yaw = residual_report(samples, replace(cam, yaw_deg=0.0))
    problems = warnings(samples, cam, report, report_no_yaw)
    return {'camera': cam, 'report': report, 'report_no_yaw': report_no_yaw,
            'problems': problems}


def samples_to_dict(samples, hfov_deg, vfov_deg):
    """JSON-ready dict of the recorded samples (to re-fit with --load)."""
    return {'hfov_deg': float(hfov_deg), 'vfov_deg': float(vfov_deg),
            'samples': [{'xy': [float(v) for v in s['xy']],
                         'uv': [float(v) for v in s['uv']],
                         'n': int(s.get('n', 0))} for s in samples]}


def samples_from_dict(data):
    """Inverse of samples_to_dict -> (samples, hfov_deg, vfov_deg)."""
    samples = []
    for s in data.get('samples') or []:
        xy, uv = s['xy'], s['uv']
        samples.append({'xy': (float(xy[0]), float(xy[1])),
                        'uv': (float(uv[0]), float(uv[1])),
                        'n': int(s.get('n', 0))})
    return (samples, float(data.get('hfov_deg', 66.0)),
            float(data.get('vfov_deg', 41.0)))


# ------------------------------------------------------------ touch test

def parse_miss(text):
    """Miss distance typed in millimetres -> metres.

    '' -> None (skip this point). Raises ValueError for anything else or a
    negative distance.
    """
    text = (text or '').strip().lower().replace('mm', '').strip()
    if not text:
        return None
    value = float(text)
    if not math.isfinite(value) or value < 0.0:
        raise ValueError('type the miss distance in mm (0 or more)')
    return value / 1000.0


def touch_summary(misses_m, good_m=0.015):
    """Average error of arm_touch_test misses (metres).

    Returns {'n', 'mean_m', 'rms_m', 'max_m', 'ok'} with ok True when the
    mean is within good_m. n == 0 gives None values and ok False.
    """
    vals = [float(m) for m in misses_m if m is not None]
    if not vals:
        return {'n': 0, 'mean_m': None, 'rms_m': None, 'max_m': None,
                'ok': False}
    mean = sum(vals) / len(vals)
    return {'n': len(vals), 'mean_m': mean,
            'rms_m': math.sqrt(sum(v * v for v in vals) / len(vals)),
            'max_m': max(vals), 'ok': mean <= good_m}
