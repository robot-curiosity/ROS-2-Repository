"""rig_pick: detect, show the planned pick, then pick, deposit and stow.

For the standalone arm and camera rig (arm and camera on the bench, not on
the base). Start the detector and arm first:

  ros2 launch trash_vision rig.launch.py
  ros2 run trash_vision rig_pick              # Enter to execute each pick
  ros2 run trash_vision rig_pick --auto       # no prompt
  ros2 run trash_vision rig_pick --dry-run    # print the plan only

The camera pose comes from the rig: group in config/robot.yaml (measured
from the ARM BASE). All maths is in rig_logic.py and frame_transform.py
(tested in CI); this wrapper only talks to ROS topics and services.
Each attempt is one line in <trial_log_dir>/rig_<date>_<time>.jsonl.
"""
import argparse
import json
import os
import sys
import time

from trash_vision import calibrate
from trash_vision import rig_logic as rl
from trash_vision import trial_log as tl


class _Quit(Exception):
    pass


def _prompt():
    try:
        answer = input('Enter = execute, s = skip, q = quit: ')
    except EOFError:
        raise _Quit()
    answer = answer.strip().lower()
    if answer == 'q':
        raise _Quit()
    return answer == ''


class _RigRos:
    """Latest /vision/target and the arm/<sequence> Trigger services."""

    def __init__(self):
        from std_msgs.msg import String
        from std_srvs.srv import Trigger
        self._trigger = Trigger
        self.node = calibrate._ros_node('rig_pick')
        self.target = None
        self.stamp = 0.0
        self.node.create_subscription(
            String, '/vision/target', self._on_target, 10)
        self._arm_clients = {}

    def _on_target(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(data, dict):
            self.target = data
            self.stamp = time.monotonic()

    def wait_detection(self, timeout, max_age):
        """Newest detected target received after this call, or None."""
        import rclpy
        start = time.monotonic()
        while time.monotonic() - start < timeout:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            fresh = (self.stamp > start
                     and time.monotonic() - self.stamp <= max_age)
            if fresh and rl.target_floor_uv(self.target) is not None:
                return self.target
        return None

    def call(self, sequence, timeout=60.0):
        """Call arm/<sequence>; return (ok, message)."""
        import rclpy
        client = self._arm_clients.get(sequence)
        if client is None:
            client = self.node.create_client(
                self._trigger, 'arm/' + sequence)
            self._arm_clients[sequence] = client
        if not client.wait_for_service(timeout_sec=5.0):
            return False, 'arm/%s service not available' % sequence
        future = client.call_async(self._trigger.Request())
        rclpy.spin_until_future_complete(
            self.node, future, timeout_sec=timeout)
        if not future.done() or future.result() is None:
            return False, 'arm/%s timed out' % sequence
        res = future.result()
        return bool(res.success), str(res.message)

    def close(self):
        import rclpy
        self.node.destroy_node()
        rclpy.shutdown()


def run(argv=None):
    """Console entry point."""
    p = argparse.ArgumentParser(
        description='Standalone arm and camera rig: detect, plan, pick, '
                    'deposit, stow, log.')
    p.add_argument('--auto', action='store_true',
                   help='execute without waiting for Enter')
    p.add_argument('--dry-run', action='store_true',
                   help='print the planned pick only, never call the arm')
    p.add_argument('--count', type=int, default=0,
                   help='attempts before exiting (0 = until q)')
    p.add_argument('--wait', type=float, default=10.0,
                   help='seconds to wait for a detection')
    p.add_argument('--config', default=None, help='robot.yaml path')
    a = p.parse_args(argv)

    config = calibrate._config(a.config)
    rig = rl.rig_params(config)
    problems = rl.rig_problems(rig)
    for problem in problems:
        print('rig: ' + problem)
    if problems and not a.dry_run:
        print('NOT READY: fix the rig: group in config/robot.yaml '
              '(or use --dry-run to see plans only).')
        return 1
    if rl.cl.is_unset(rig.get('camera_height_m')):
        print('rig.camera_height_m is unset: nothing can be projected.')
        return 1
    cam = rl.rig_camera(rig, calibrate._params(config, 'detector'))
    cfg = rl.pick_config(calibrate._params(config, 'arm'), rig)

    writer = None
    run_id = time.strftime('rig_%Y%m%d_%H%M%S')
    folder = str(rig.get('trial_log_dir') or '').strip()
    if folder:
        path = os.path.join(os.path.expanduser(folder), run_id + '.jsonl')
        try:
            writer = tl.JsonlWriter(path)
            print('logging attempts to %s' % path)
        except OSError as exc:
            print('cannot open trial log %s: %s' % (path, exc))

    ros = _RigRos()
    confirm = (lambda: True) if a.auto else _prompt
    done = 0
    try:
        while a.count <= 0 or done < a.count:
            print('\nwaiting for a detection (%.0f s)...' % a.wait)
            target = ros.wait_detection(
                a.wait, float(rig['target_max_age_s']))
            if target is None:
                print('nothing detected')
                if a.auto:
                    break
                _prompt()   # Enter or s = wait again, q = quit
                continue
            plan = rl.plan_pick(target, cam, cfg)
            print(rl.format_plan(plan, target))
            rec = rl.run_attempt(target, plan, ros.call, confirm,
                                 time.time, run_id, a.dry_run)
            print('result: %s' % ('SUCCESS' if rec['success']
                                  else rec['failure_reason']))
            if writer is not None:
                writer(rec)
            done += 1
    except (_Quit, KeyboardInterrupt):
        pass
    finally:
        if writer is not None:
            writer.close()
        ros.close()
    return 0


def main():
    """Entry point for ros2 run."""
    sys.exit(run())


if __name__ == '__main__':
    main()
