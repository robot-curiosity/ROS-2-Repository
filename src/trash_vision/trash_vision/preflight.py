"""Console script: ros2 run trash_vision preflight [rig|robot].

Go/no-go before a rig pick or a drive. Prints one line per check and
READY or NOT READY with the reasons; exit code 0 only when READY.

  config      robot.yaml values for the target pass hardware_check
  tests       safety rows in docs/HARDWARE_TESTS.md say PASS
  sonar       (robot) every configured sonar reports on /ultrasonic/<name>;
              start `ros2 launch trash_vision bringup_sonar.launch.py` first
  camera      camera_source streams frames at the aspect the FOVs expect;
              run before the detector holds the stream
  log folder  trial_log_dir exists or can be made, and is writable

A check skipped with --skip-* counts as NOT READY.
"""
import argparse
import os
import sys
import time

import yaml

from trash_vision import config_logic as cl
from trash_vision import preflight_logic as pl
from trash_vision.hardware_check import default_config_path


def read_sonars(names, wait_s):
    """{name: [ranges]} from /ultrasonic/<name> during wait_s seconds."""
    import rclpy
    from sensor_msgs.msg import Range
    readings = {n: [] for n in names}
    rclpy.init()
    node = rclpy.create_node('preflight')
    try:
        for name in names:
            node.create_subscription(
                Range, '/ultrasonic/' + name,
                lambda msg, n=name: readings[n].append(float(msg.range)), 10)
        end = time.monotonic() + wait_s
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return readings


def read_frame_sizes(source, count, wait_s):
    """[(width, height)] of up to `count` frames read within wait_s."""
    import cv2
    capture = cv2.VideoCapture(source)
    sizes = []
    try:
        end = time.monotonic() + wait_s
        while capture.isOpened() and len(sizes) < count \
                and time.monotonic() < end:
            ok, frame = capture.read()
            if ok and frame is not None:
                height, width = frame.shape[:2]
                sizes.append((width, height))
    finally:
        capture.release()
    return sizes


def build_parser():
    parser = argparse.ArgumentParser(
        description='Go/no-go check before a rig pick or a drive.')
    parser.add_argument('target', nargs='?', default='robot',
                        choices=pl.TARGETS)
    parser.add_argument('--config', default=None,
                        help='robot.yaml (default: installed one)')
    parser.add_argument('--tests', default=None,
                        help='HARDWARE_TESTS.md (default: found from the '
                        'current folder upward, e.g. run in the repo)')
    parser.add_argument('--wait', type=float, default=3.0,
                        help='seconds to listen for sonars / camera')
    parser.add_argument('--aspect-tolerance', type=float,
                        default=pl.DEFAULT_ASPECT_TOLERANCE)
    parser.add_argument('--skip-sonar', action='store_true')
    parser.add_argument('--skip-camera', action='store_true')
    return parser


def run_checks(args, config, tests_text, sonar_reader=read_sonars,
               frame_reader=read_frame_sizes):
    """List of (section name, reasons). Readers are injectable for tests."""
    target = args.target
    sections = [('config', pl.config_reasons(config, target))]
    if tests_text is None:
        sections.append(('tests', ['hardware tests: HARDWARE_TESTS.md not '
                                   'found; pass --tests']))
    else:
        sections.append(('tests',
                         pl.hardware_test_reasons(tests_text, target)))
    if target == 'robot':
        if args.skip_sonar:
            sections.append(('sonar', ['sonar: skipped']))
        else:
            names = pl.expected_sonars(config)
            behavior = cl.node_params(config, 'behavior')
            required = [str(n) for n in
                        behavior.get('safety_required_sonars') or []]
            try:
                readings = sonar_reader(names, args.wait) if names else {}
                sections.append(('sonar', pl.sonar_reasons(
                    readings, names, required)))
            except Exception as exc:  # no ROS, no node: not ready
                sections.append(('sonar', ['sonar: could not listen (%s)'
                                           % exc]))
    if args.skip_camera:
        sections.append(('camera', ['camera: skipped']))
    else:
        det = cl.node_params(config, 'detector')
        source = str(det.get('camera_source') or '').strip()
        if not source:
            sections.append(('camera', ['camera: camera_source unset']))
        else:
            try:
                sizes = frame_reader(source, 5, max(args.wait, 5.0))
                sections.append(('camera', pl.camera_reasons(
                    sizes, float(det.get('camera_hfov_deg', 66.0)),
                    float(det.get('camera_vfov_deg', 41.0)),
                    args.aspect_tolerance)))
            except Exception as exc:
                sections.append(('camera', ['camera: could not open (%s)'
                                            % exc]))
    sections.append(('log folder', pl.log_dir_reasons(
        pl.log_dir(config, target))))
    return sections


def main(argv=None):
    args = build_parser().parse_args(argv)
    path = args.config or default_config_path()
    with open(path) as fh:
        config = yaml.safe_load(fh) or {}
    tests_path = args.tests or pl.find_tests_file(
        [os.getcwd(), os.path.dirname(os.path.abspath(__file__))])
    tests_text = None
    if tests_path and os.path.isfile(tests_path):
        with open(tests_path, encoding='utf-8') as fh:
            tests_text = fh.read()
    sections = run_checks(args, config, tests_text)
    print('config: %s' % path)
    print('tests: %s' % (tests_path or 'not found'))
    print(pl.format_report(args.target, sections))
    return 0 if pl.verdict(sections) == pl.READY else 1


if __name__ == '__main__':
    sys.exit(main())
