"""calibrate_handeye and arm_touch_test: camera-to-arm calibration.

Start the detector and arm first (rig on the bench, or the robot):

  ros2 launch trash_vision rig.launch.py
  ros2 run trash_vision calibrate_handeye          # type can positions
  ros2 run trash_vision calibrate_handeye --load samples.json   # re-fit
  ros2 run trash_vision arm_touch_test             # arm hovers, type miss

calibrate_handeye: put one can at a spot you measured from the ARM BASE
(x forward, y left, metres), type "x y", press Enter; the detector's floor
point is recorded. Repeat for 6 or more spots spread over the pick zone,
then press Enter on an empty line. It fits the camera pose (x, y, height,
pitch, yaw), prints the error per point and the robot.yaml lines to paste.

arm_touch_test: the arm moves to hover (pre-grasp height) above each
detected can; measure how far the gripper centre is from the can centre
and type it in mm. Prints the average error. Needs arm dry_run: false.

All maths is in handeye_logic.py (tested in CI); this wrapper only talks
to ROS topics and services.
"""
import argparse
import json
import os
import sys
import time

from trash_vision import calibrate
from trash_vision import handeye_logic as hl
from trash_vision import rig_pick


class _HistoryRos(rig_pick._RigRos):
    """rig_pick's ROS helper that also keeps every target it receives."""

    def __init__(self):
        self.history = []
        super().__init__()

    def _on_target(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(data, dict):
            self.history.append(data)
        super()._on_target(msg)


def _ros():
    return _HistoryRos()


def _collect(ros, seconds):
    import rclpy
    ros.history = []
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(ros.node, timeout_sec=0.05)
    return list(ros.history)


def _fov(config):
    det = calibrate._params(config, 'detector')
    return (float(det.get('camera_hfov_deg', 66.0)),
            float(det.get('camera_vfov_deg', 41.0)))


def _print_fit(samples, hfov, vfov, config):
    try:
        out = hl.calibrate(samples, hfov, vfov)
    except ValueError as exc:
        print('FAIL: %s' % exc)
        return 1
    print(hl.format_result(samples, out['camera'], out['report'],
                           out['report_no_yaw'], out['problems']))
    arm = calibrate._params(config, 'arm')
    lines = hl.yaml_lines(out['camera'], arm.get('ik_mount_x'),
                          arm.get('ik_mount_y'))
    print('\nPaste into robot.yaml under rig: ros__parameters '
          '(camera relative to the arm base):')
    for line in lines['rig']:
        print('    ' + line)
    if 'detector' in lines:
        print('\nOn the robot, paste into detector: ros__parameters '
              '(adds arm.ik_mount_x/y; assumes the arm faces straight '
              'ahead; ik_mount_x/y are placeholders until measured):')
        for line in lines['detector']:
            print('    ' + line)
    return 0 if not out['problems'] else 2


def handeye(argv=None):
    """Fit the camera pose relative to the arm base from known positions."""
    p = argparse.ArgumentParser(
        description='Camera-to-arm calibration: type known can positions '
                    '(from the arm base), fit the camera pose.')
    p.add_argument('--seconds', type=float, default=2.0,
                   help='seconds of detections averaged per position')
    p.add_argument('--load', default=None,
                   help='re-fit saved samples (JSON) without ROS')
    p.add_argument('--save', default=None,
                   help='where to save the samples (default '
                        '~/curiosity_trials/handeye_<date>.json)')
    p.add_argument('--config', default=None, help='robot.yaml path')
    a = p.parse_args(argv)
    config = calibrate._config(a.config)

    if a.load:
        with open(a.load, encoding='utf-8') as fh:
            samples, hfov, vfov = hl.samples_from_dict(json.load(fh))
        return _print_fit(samples, hfov, vfov, config)

    hfov, vfov = _fov(config)
    save = a.save or os.path.join(
        os.path.expanduser('~/curiosity_trials'),
        time.strftime('handeye_%Y%m%d_%H%M%S.json'))
    print('Detector must be running (rig.launch.py). Put ONE can at a spot '
          'you measured from the ARM BASE.\nUse %d+ spots spread near/far '
          'and left/right over the pick zone.' % hl.RECOMMENDED_POINTS)
    ros = _ros()
    samples = []
    try:
        while True:
            try:
                text = input('\ncan %d: x y in metres (empty = done): '
                             % (len(samples) + 1))
            except EOFError:
                break
            try:
                xy = hl.parse_position(text)
            except ValueError as exc:
                print(exc)
                continue
            if xy is None:
                break
            uv, n = hl.median_uv(_collect(ros, a.seconds))
            if uv is None:
                print('not detected: move the can or check the detector, '
                      'then type the position again')
                continue
            samples.append({'xy': xy, 'uv': uv, 'n': n})
            print('recorded %d detections, floor point u %.3f v %.3f'
                  % (n, uv[0], uv[1]))
    except KeyboardInterrupt:
        pass
    finally:
        ros.close()
    if not samples:
        print('no positions recorded')
        return 1
    try:
        os.makedirs(os.path.dirname(save) or '.', exist_ok=True)
        with open(save, 'w', encoding='utf-8') as fh:
            json.dump(hl.samples_to_dict(samples, hfov, vfov), fh, indent=1)
        print('samples saved to %s (re-fit with --load)' % save)
    except OSError as exc:
        print('cannot save samples to %s: %s' % (save, exc))
    return _print_fit(samples, hfov, vfov, config)


def touch_test(argv=None):
    """Hover the gripper above detected cans and report the miss distance."""
    p = argparse.ArgumentParser(
        description='Arm touch test: the arm hovers above each detected '
                    'can; type how far off it is (mm).')
    p.add_argument('--count', type=int, default=5,
                   help='points to test (0 = until q)')
    p.add_argument('--wait', type=float, default=10.0,
                   help='seconds to wait for a detection')
    p.add_argument('--good-mm', type=float, default=15.0,
                   help='mean miss counted as good')
    p.add_argument('--max-age', type=float, default=1.5,
                   help='max detection age in seconds')
    a = p.parse_args(argv)
    print('Detector and arm must be running (rig.launch.py) with arm '
          'dry_run: false. Hand on the power switch.')
    ros = rig_pick._RigRos()
    misses = []
    try:
        while a.count <= 0 or len(misses) < a.count:
            try:
                answer = input('\nPut a can in the pick zone, Enter '
                               '(q = finish): ')
            except EOFError:
                break
            if answer.strip().lower() == 'q':
                break
            target = ros.wait_detection(a.wait, a.max_age)
            if target is None:
                print('nothing detected')
                continue
            print('detector target: base_x %s  base_y %s' % (
                target.get('base_x'), target.get('base_y')))
            ok, msg = ros.call('touch')
            print('arm/touch: %s' % msg)
            if ok:
                while True:
                    try:
                        miss = hl.parse_miss(input(
                            'miss, gripper centre to can centre in mm '
                            '(empty = skip): '))
                        break
                    except ValueError as exc:
                        print(exc)
                    except EOFError:
                        miss = None
                        break
                if miss is not None:
                    misses.append(miss)
            _, smsg = ros.call('stow')
            print('arm/stow: %s' % smsg)
    except KeyboardInterrupt:
        try:
            ros.call('stow')
        except Exception:
            pass
    finally:
        ros.close()
    s = hl.touch_summary(misses, a.good_mm / 1000.0)
    if not s['n']:
        print('no misses recorded')
        return 1
    print('\n%d points: mean %.1f mm, RMS %.1f mm, max %.1f mm -> %s'
          % (s['n'], 1000 * s['mean_m'], 1000 * s['rms_m'],
             1000 * s['max_m'], 'GOOD' if s['ok'] else
             'TOO FAR: re-run calibrate_handeye'))
    return 0 if s['ok'] else 2


def _entry(func):
    def run():
        sys.exit(func())
    return run


main_handeye = _entry(handeye)
main_touch = _entry(touch_test)


if __name__ == '__main__':
    main_handeye()
