"""Pure-Python go/no-go checks for `ros2 run trash_vision preflight` (no ROS).

Two targets:
  rig    arm and camera on the bench (rig.launch.py / rig_pick)
  robot  the full robot (bringup.launch.py with behavior enabled)

Each check returns a list of reasons; an empty list means it passed. The
verdict is READY only if every check has no reasons. Anything that was not
checked counts as a reason, so a skipped check never reads as READY.
"""
import math
import os
import tempfile

from trash_vision import config_logic as cl
from trash_vision import hardware_check_logic as hl
from trash_vision import record_result_logic as rr

READY = 'READY'
NOT_READY = 'NOT READY'

TARGETS = ('rig', 'robot')

# Subsystems whose robot.yaml section must pass hardware_check (SKIP = not
# filled in = not ready).
SUBSYSTEMS = {
    'rig': ['arm', 'camera'],
    'robot': ['drive', 'sonar', 'arm', 'camera'],
}

# Safety-critical rows of docs/HARDWARE_TESTS.md that must say PASS. Each
# entry is (label, text that appears in the row's "Change" cell, compared
# without case). Matched by text, not row number, so new rows can be added.
REQUIRED_TESTS = {
    'rig': [
        ('arm dry run', 'Arm safety: dry run'),
        ('rig dry-run plan', 'Rig: dry-run plan'),
        ('first pick path', 'first pick path'),
    ],
    'robot': [
        ('encoder sign', 'encoder sign'),
        ('motor pins on kill', 'motor pins when the node stops'),
        ('stopping distance', 'Review summary: stopping distance'),
        ('dead sonar', 'Review summary: dead sonar'),
    ],
}

# Relative tolerance for stream aspect ratio vs. the configured FOVs.
DEFAULT_ASPECT_TOLERANCE = 0.10


def check_target(target):
    """Raise ValueError for an unknown target."""
    if target not in TARGETS:
        raise ValueError('unknown target %r; choose rig or robot' % target)


def config_reasons(config, target):
    """Reasons the robot.yaml values for `target` are not ready."""
    check_target(target)
    reasons = []
    results = hl.run_checks(config, SUBSYSTEMS[target])
    for name, res in results.items():
        if res['status'] == hl.SKIP:
            reasons.append('config %s: not filled in (%s)'
                           % (name, '; '.join(res['notes']) or 'unset'))
        for err in res['errors']:
            reasons.append('config %s: %s' % (name, err))
    if target == 'rig':
        rig = cl.node_params(config, 'rig')
        if cl.is_unset(rig.get('camera_height_m')):
            reasons.append('config rig: unset rig.camera_height_m')
        if rig.get('camera_pose_measured') is not True:
            reasons.append('config rig: camera_pose_measured is not true')
    else:
        behavior = cl.node_params(config, 'behavior')
        overlap, text = hl.camera_blind_gap(config)
        if not overlap and behavior.get('blind_approach_enabled') is not True:
            reasons.append('config camera: %s; the robot can never pick '
                           '(set behavior.blind_approach_enabled: true)'
                           % text)
        required = [n for n in behavior.get('safety_required_sonars') or []
                    if str(n).strip()]
        if not required:
            reasons.append('config behavior: safety_required_sonars is '
                           'empty (bring-up only, not for driving)')
        if behavior.get('safety_require_sonars') is False:
            reasons.append('config behavior: safety_require_sonars is false')
    return reasons


def hardware_test_reasons(tests_text, target):
    """Reasons from HARDWARE_TESTS.md: each safety row must be PASS."""
    check_target(target)
    tests = rr.list_tests(tests_text or '')
    reasons = []
    for label, needle in REQUIRED_TESTS[target]:
        rows = [t for t in tests if needle.lower() in t['change'].lower()]
        if not rows:
            reasons.append('hardware test "%s": row not found' % label)
            continue
        for row in rows:
            result = row['result'].strip('*_ ').upper()
            if result.startswith('PASS'):
                continue
            state = 'FAIL' if result.startswith('FAIL') else (
                'not run' if not result else 'no PASS')
            reasons.append('hardware test %d "%s": %s'
                           % (row['number'], label, state))
    return reasons


def expected_sonars(config):
    """Names of the sonars with both pins set in robot.yaml, in order."""
    params = cl.node_params(config, 'ultrasonic')
    trig = list(params.get('trig_pins') or [])
    echo = list(params.get('echo_pins') or [])
    return [name for name, t, e in zip(hl.SONAR_NAMES, trig, echo)
            if isinstance(t, int) and isinstance(e, int)
            and t >= 0 and e >= 0]


def sonar_reasons(readings, expected, required=()):
    """Reasons from live sonar data.

    readings: {name: [range in metres, ...]} received during the window.
    expected: names that must report (configured sonars).
    required: names behavior needs (safety_required_sonars); each must also
    be configured.
    A sensor must send at least one message and at least one reading that
    is neither NaN nor 0.0 (0.0 is the ultrasonic node's "faulty" value).
    inf (no echo in range) counts as a working sensor.
    """
    reasons = []
    for name in required:
        if name and name not in expected:
            reasons.append('sonar %s: required by behavior but not '
                           'configured' % name)
    if not expected:
        reasons.append('sonar: no sonar configured')
    for name in expected:
        values = list((readings or {}).get(name) or [])
        if not values:
            reasons.append('sonar %s: no reading' % name)
            continue
        good = [v for v in values if not math.isnan(v) and v != 0.0]
        if not good:
            reasons.append('sonar %s: only faulty readings (0.0/NaN)' % name)
    return reasons


def expected_aspect(hfov_deg, vfov_deg):
    """Width/height a pinhole camera with these FOVs produces."""
    return (math.tan(math.radians(hfov_deg) / 2.0)
            / math.tan(math.radians(vfov_deg) / 2.0))


def camera_reasons(frame_sizes, hfov_deg, vfov_deg,
                   tolerance=DEFAULT_ASPECT_TOLERANCE):
    """Reasons from frames grabbed from the stream.

    frame_sizes: [(width, height), ...]. The aspect ratio must match the
    configured FOVs within `tolerance` (relative), since ground projection
    uses both FOVs.
    """
    if not frame_sizes:
        return ['camera: no frames from camera_source']
    if not (0 < vfov_deg < 180 and 0 < hfov_deg < 180):
        return ['camera: camera_hfov_deg/camera_vfov_deg out of range']
    want = expected_aspect(hfov_deg, vfov_deg)
    reasons = []
    for width, height in sorted(set(frame_sizes)):
        if width <= 0 or height <= 0:
            reasons.append('camera: empty frame %dx%d' % (width, height))
            continue
        got = float(width) / height
        if abs(got - want) / want > tolerance:
            reasons.append(
                'camera: stream %dx%d has aspect %.2f, FOVs %.0fx%.0f deg '
                'expect %.2f (cropped stream or wrong camera_vfov_deg)'
                % (width, height, got, hfov_deg, vfov_deg, want))
    return reasons


def log_dir(config, target):
    """Trial log folder for the target ('' means logging is off)."""
    check_target(target)
    node = 'rig' if target == 'rig' else 'behavior'
    value = cl.node_params(config, node).get('trial_log_dir')
    if value is None:
        value = '~/curiosity_trials'
    return str(value).strip()


def log_dir_reasons(folder):
    """Reasons the log folder cannot be used; creates it if missing."""
    if not folder:
        return ['log folder: trial_log_dir is empty (logging off)']
    path = os.path.expanduser(folder)
    try:
        os.makedirs(path, exist_ok=True)
        handle, name = tempfile.mkstemp(dir=path, prefix='.preflight_')
        os.close(handle)
        os.remove(name)
    except OSError as exc:
        return ['log folder %s: not writable (%s)' % (path, exc)]
    return []


def verdict(sections):
    """READY if no section has reasons, else NOT READY."""
    if any(reasons for _, reasons in sections):
        return NOT_READY
    return READY


def format_report(target, sections):
    """Plain text: one line per section, reasons indented, verdict last."""
    lines = ['preflight %s' % target]
    for name, reasons in sections:
        lines.append('[%s] %s' % ('ok' if not reasons else 'NO', name))
        lines += ['    - %s' % r for r in reasons]
    lines.append(verdict(sections))
    return '\n'.join(lines)


def find_tests_file(start_dirs):
    """First docs/HARDWARE_TESTS.md found walking up from each start dir."""
    for start in start_dirs:
        folder = os.path.abspath(start)
        while True:
            path = os.path.join(folder, 'docs', 'HARDWARE_TESTS.md')
            if os.path.isfile(path):
                return path
            parent = os.path.dirname(folder)
            if parent == folder:
                break
            folder = parent
    return None
