"""Arm node: SO101 pick service; motor code from so101_pickup or LeRobot."""

# Imports:
from dataclasses import replace
import threading
import time

# ROS:
from geometry_msgs.msg import PointStamped
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger

# Logic:
from trash_vision import arm_logic as al
from trash_vision import arm_safety as asf
from trash_vision import pickup_backend as pb


# Backend that only logs (used when no serial port is set):
class DryRunBackend:
    """Arm backend that only remembers the last pose."""

    def __init__(self, pose=None) -> None:
        """Start at the given pose (stow by default)."""
        self.pose = list(al.DEFAULT_POSES['stow'] if pose is None else pose)

    def read(self):
        """Return the stored pose."""
        return list(self.pose)

    def write(self, pose) -> None:
        """Store the commanded pose."""
        self.pose = list(pose)

    def close(self) -> None:
        """Nothing to release."""


# Backend using LeRobot SO101 follower (lazy import):
class LeRobotBackend:
    """Arm backend using the LeRobot SO101 follower."""

    def __init__(self, port, robot_id, use_degrees) -> None:
        """Connect to the arm."""
        try:                    # LeRobot 0.4.4 and newer
            from lerobot.robots.so_follower import (
                SO101Follower, SO101FollowerConfig)
        except ImportError:     # older versions
            from lerobot.robots.so101_follower import (
                SO101Follower, SO101FollowerConfig)
        # Their default lets the arm fall when the program closes.
        cfg = SO101FollowerConfig(
            port=port, id=robot_id, use_degrees=use_degrees,
            disable_torque_on_disconnect=False)
        self._robot = SO101Follower(cfg)
        # calibrate=True would wait for keys nobody can press in a node.
        self._robot.connect(calibrate=False)
        if not self._robot.is_calibrated:
            raise RuntimeError('arm not calibrated; run lerobot-calibrate')

    def read(self):
        """Return the joint positions."""
        obs = self._robot.get_observation()
        return [float(obs[j + '.pos']) for j in al.JOINT_NAMES]

    def write(self, pose) -> None:
        """Send a joint pose to the arm."""
        self._robot.send_action(
            {j + '.pos': v for j, v in zip(al.JOINT_NAMES, pose)})

    def close(self) -> None:
        """Disconnect from the arm."""
        self._robot.disconnect()


# Backend wrapper so state publishing never interleaves with a move:
class _LockedBackend:
    def __init__(self, backend, lock) -> None:
        self._backend = backend
        self._lock = lock

    def read(self):
        with self._lock:
            return self._backend.read()

    def write(self, pose) -> None:
        with self._lock:
            self._backend.write(pose)


# Arm node:
class ArmNode(Node):
    """Pick service and joint state publisher for the SO101 arm."""

    # Initialization:
    def __init__(self) -> None:
        """Declare parameters and set up the arm."""
        super().__init__('arm')
        # TODO: Bryan to fill in the serial port (e.g. /dev/ttyACM0).
        self.declare_parameter('port', '')
        # Folder of Christopher's motor code; empty = use LeRobot on `port`.
        self.declare_parameter('so101_pickup_dir', '')
        self.declare_parameter('robot_id', 'curiosity_follower')
        self.declare_parameter('use_degrees', True)
        # dry_run true: plan and log joint targets, never open the servos.
        self.declare_parameter('dry_run', True)
        # Joint limits default to the SO-101 URDF (arm_safety.py cites the
        # file). TODO: Bryan to check them against the calibrated arm.
        urdf_min, urdf_max = asf.urdf_limits(True)
        self.declare_parameter('joint_min', urdf_min)
        self.declare_parameter('joint_max', urdf_max)
        # TODO: Bryan to calibrate gripper values and poses.
        self.declare_parameter('gripper_open', 100.0)
        self.declare_parameter('gripper_closed', 0.0)
        self.declare_parameter('grasp_min_gap', 2.2)
        # Speed limits (agent defaults, not measured). TODO: Bryan to tune.
        self.declare_parameter('max_speed', 30.0)
        self.declare_parameter('max_accel', 60.0)
        self.declare_parameter('step_period_s', 0.05)
        self.declare_parameter('move_timeout_s', 10.0)
        self.declare_parameter('reach_tolerance', 6.0)
        self.declare_parameter('stow_tolerance', 5.0)
        self.declare_parameter('pick_requires_target', True)
        self.declare_parameter('state_rate_hz', 10.0)
        # IK pick waypoints (arm_kinematics.py). Off until Bryan has
        # calibrated joint_sign/offset and the mount position.
        self.declare_parameter('ik_enabled', False)
        self.declare_parameter('ik_mount_x', 0.267)
        self.declare_parameter('ik_mount_y', 0.0)
        self.declare_parameter('ik_mount_height', 0.2005)
        self.declare_parameter('ik_grasp_height', 0.012)
        self.declare_parameter('ik_clearance', 0.10)
        self.declare_parameter('ik_zone_min_x', 0.36)
        self.declare_parameter('ik_zone_max_x', 0.56)
        self.declare_parameter('ik_zone_max_abs_y', 0.30)
        self.declare_parameter('ik_approach_deg', [-90.0, -75.0, -60.0])
        self.declare_parameter('ik_joint_sign', [1.0, 1.0, 1.0, 1.0])
        self.declare_parameter('ik_joint_offset', [0.0, 0.0, 0.0, 0.0])
        self.declare_parameter('target_max_age_s', 1.5)
        for name, pose in al.DEFAULT_POSES.items():
            self.declare_parameter('pose_' + name, list(pose))

        overrides = {
            n: list(self.get_parameter('pose_' + n).value)
            for n in al.DEFAULT_POSES}
        self._poses, problems = al.build_poses(overrides)
        for problem in problems:
            self.get_logger().error(problem)

        self._limits, err = asf.limits_from_params(
            self.get_parameter('joint_min').value,
            self.get_parameter('joint_max').value)
        if err:
            self.get_logger().error(
                '%s; using the SO-101 URDF limits' % err)
            self._limits = list(zip(*asf.urdf_limits(True)))
        self._dry_run = bool(self.get_parameter('dry_run').value)

        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._not_ready = None      # why the real arm could not be opened
        self._backend = self._open_backend()
        self._busy = False
        self._target = None
        self._target_time = 0.0
        self.create_subscription(
            String, '/vision/target', self._on_target, 10)
        # Stored target position from the behavior node's blind approach:
        self._stored = None
        self._stored_time = 0.0
        self.create_subscription(
            PointStamped, 'arm/pick_target', self._on_pick_target, 10)

        group = ReentrantCallbackGroup()
        self._state_pub = self.create_publisher(
            JointState, 'arm/joint_states', 10)
        for seq in al.SEQUENCES:
            self.create_service(
                Trigger, 'arm/' + seq,
                lambda req, res, s=seq: self._run(s, res),
                callback_group=group)
        self.create_service(
            Trigger, 'arm/stop', self._on_stop, callback_group=group)
        rate = float(self.get_parameter('state_rate_hz').value)
        self.create_timer(
            1.0 / max(rate, 0.1), self._publish_state,
            callback_group=group)

    # Stop the running move and hold (arm/stop):
    def _on_stop(self, req, res):
        self._stop.set()
        res.success = True
        res.message = 'arm stopping, it holds where it is'
        self.get_logger().warning(res.message)
        return res

    # Latest detector target (base_x/base_y in base_link):
    def _on_target(self, msg) -> None:
        xy = al.parse_target_xy(msg.data)
        if xy is not None:
            self._target = xy
            self._target_time = time.monotonic()

    # Target position the behavior node stored (base_link metres):
    def _on_pick_target(self, msg) -> None:
        x, y = float(msg.point.x), float(msg.point.y)
        if x == x and y == y and abs(x) < 1e6 and abs(y) < 1e6:
            self._stored = (x, y)
            self._stored_time = time.monotonic()

    # Build the pose table for one pick (IK if enabled and target fresh):
    def _pick_poses(self, name='pick'):
        """Return (poses, error). error is None when poses can be used."""
        g = self.get_parameter
        ik = bool(g('ik_enabled').value)
        if ik or bool(g('pick_requires_target').value):
            now = time.monotonic()
            xy, age, source = al.choose_pick_target(
                self._target, now - self._target_time,
                self._stored, now - self._stored_time,
                float(g('target_max_age_s').value))
            self.get_logger().info('pick target source: %s' % source)
            why = asf.target_problem(
                xy, age,
                float(g('target_max_age_s').value),
                float(g('ik_zone_min_x').value),
                float(g('ik_zone_max_x').value),
                float(g('ik_zone_max_abs_y').value))
            if why:
                return None, why
        if not ik:
            return self._poses, None
        cfg = al.PickConfig(
            mount_x=float(g('ik_mount_x').value),
            mount_y=float(g('ik_mount_y').value),
            mount_height=float(g('ik_mount_height').value),
            grasp_height=float(g('ik_grasp_height').value),
            clearance=float(g('ik_clearance').value),
            zone_min_x=float(g('ik_zone_min_x').value),
            zone_max_x=float(g('ik_zone_max_x').value),
            zone_max_abs_y=float(g('ik_zone_max_abs_y').value),
            approach_deg=tuple(g('ik_approach_deg').value),
            use_degrees=bool(g('use_degrees').value),
            joint_sign=tuple(g('ik_joint_sign').value),
            joint_offset=tuple(g('ik_joint_offset').value),
            gripper_open=float(g('gripper_open').value))
        if name == 'touch':       # point AT the target, not beside it
            cfg = replace(cfg, jaw_offset=0.0)
        poses, why = al.plan_pick_poses(xy[0], xy[1], cfg)
        if poses is None:
            return None, why
        merged = dict(self._poses)
        merged.update(poses)
        return merged, None

    # Open backend:
    def _open_backend(self):
        if self._dry_run:
            self.get_logger().warning(
                'arm dry_run: planned joint targets are logged, nothing is '
                'sent to the servos. Set dry_run: false to move the arm.')
            return DryRunBackend(self._poses['stow'])
        folder = str(self.get_parameter('so101_pickup_dir').value).strip()
        if folder:
            try:
                return pb.PickupBackend.open(folder)
            except Exception as exc:
                self._not_ready = str(exc)
                self.get_logger().error('%s; picks will be refused' % exc)
                return DryRunBackend(self._poses['stow'])
        port = self.get_parameter('port').value
        if not port:
            self.get_logger().warning(
                'arm idle: set port in config/robot.yaml (dry-run, no '
                'motion). TODO: Bryan to fill in.')
            return DryRunBackend(self._poses['stow'])
        try:
            return LeRobotBackend(
                port, self.get_parameter('robot_id').value,
                bool(self.get_parameter('use_degrees').value))
        except Exception as exc:
            self._not_ready = 'cannot open arm on %s: %s' % (port, exc)
            self.get_logger().error('%s; picks will be refused'
                                    % self._not_ready)
            return DryRunBackend(self._poses['stow'])

    # Publish joint state:
    def _publish_state(self) -> None:
        with self._lock:
            try:
                pos = self._backend.read()
            except Exception as exc:
                self.get_logger().error('arm read failed: %s' % exc)
                return
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(al.JOINT_NAMES)
        msg.position = [float(p) for p in pos]
        self._state_pub.publish(msg)

    # Run a sequence (service callback):
    def _run(self, name, res):
        with self._lock:
            if self._busy:
                res.success = False
                res.message = 'arm busy'
                return res
            if self._not_ready:
                res.success = False
                res.message = self._not_ready
                return res
            self._stop.clear()
            self._busy = True
        try:
            grip_open = float(self.get_parameter('gripper_open').value)
            grip_closed = float(self.get_parameter('gripper_closed').value)
            poses = self._poses
            if name in al.TARGET_SEQUENCES:
                poses, error = self._pick_poses(name)
                if error:
                    res.success = False
                    res.message = name + ' rejected: ' + error
                    return res
            targets = al.plan_sequence(
                name, poses, grip_open, grip_closed)
            ok, message = self._execute(
                targets, poses['grasp'] if name == 'pick' else None)
            res.success = ok
            if ok:
                res.message = name + ' ' + message
            elif message.startswith('arm error'):
                res.message = message
            else:
                res.message = 'arm error: ' + message
            if not ok:
                self.get_logger().error(res.message)
                return res
            if name == 'pick' and self._dry_run:
                # Nothing was picked: do not report an item as held.
                res.success = False
                return res
            if name == 'pick':
                with self._lock:
                    grip = self._backend.read()[-1]
                held = al.grasp_held(
                    grip, grip_closed,
                    float(self.get_parameter('grasp_min_gap').value))
                res.success = held
                res.message = ('item held' if held
                               else 'pick finished, nothing in gripper')
                if not held:      # do not drive with the arm out in front
                    self._execute(al.plan_sequence(
                        'stow', self._poses, grip_open, grip_closed))
        except Exception as exc:
            res.success = False
            res.message = 'arm error: %s' % exc
            self.get_logger().error(res.message)
        finally:
            with self._lock:
                self._busy = False
            if name in al.TARGET_SEQUENCES:
                self._stored = None      # a stored position is used once
        return res

    # Execute targets with limits, hover, speed profile and stow-on-error:
    def _execute(self, targets, touch_pose=None):
        g = self.get_parameter
        cfg = asf.MotionConfig(
            limits=self._limits,
            stow=list(self._poses['stow']),
            hover=list(self._poses['hover']),
            max_speed=float(g('max_speed').value),
            max_accel=float(g('max_accel').value),
            period=float(g('step_period_s').value),
            move_timeout_s=float(g('move_timeout_s').value),
            reach_tolerance=float(g('reach_tolerance').value),
            stow_tolerance=float(g('stow_tolerance').value))
        return asf.run_moves(
            _LockedBackend(self._backend, self._lock), targets, cfg,
            self._dry_run, self.get_logger().info,
            touch_pose=touch_pose, should_stop=self._stop.is_set)

    # Shutdown:
    def close(self) -> None:
        """Release the backend."""
        try:
            self._backend.close()
        except Exception:
            pass


def main(args=None) -> None:
    """Run the arm node."""
    rclpy.init(args=args)
    node = ArmNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
