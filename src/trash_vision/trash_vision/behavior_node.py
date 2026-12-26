"""Behavior node: mission state machine and safety output stage."""

# Imports:
from collections import deque
import json
import math
import os
import time

# ROS:
from geometry_msgs.msg import PointStamped, Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Range
from std_msgs.msg import String
from std_srvs.srv import Trigger

# Logic:
from trash_vision import behavior_logic as bl
from trash_vision import safety_logic as sfl
from trash_vision import sonar_scheduler as ss
from trash_vision import trial_log as tl
from trash_vision import tuning_logic as tu
from trash_vision import ultrasonic_logic as ul

FRONT = ul.FRONT_NAMES
REAR = ul.REAR_NAMES
LEFT = ul.LEFT_NAMES
RIGHT = ul.RIGHT_NAMES


# Behavior node:
class BehaviorNode(Node):
    """Run the search/approach/pick/deposit mission and publish cmd_vel."""

    # Initialization:
    def __init__(self) -> None:
        """Declare parameters and wire topics."""
        super().__init__('behavior')
        self.declare_parameter('rate_hz', 10.0)
        self.declare_parameter('enabled', False)
        self.declare_parameter('trial_log_dir', '~/curiosity_trials')
        self.declare_parameter('trial_surface', '')
        self.declare_parameter('trial_lighting', '')
        for key, val in bl.DEFAULTS.items():
            self.declare_parameter(key, val)
        params = {k: self.get_parameter(k).value for k in bl.DEFAULTS}
        self._machine = bl.BehaviorMachine(params)
        for key, val in sfl.DEFAULTS.items():
            self.declare_parameter(key, val)
        self._safety = sfl.SafetyStage(
            {k: self.get_parameter(k).value for k in sfl.DEFAULTS})
        self._last_safety_reason = ''
        self._was_enabled = False
        known = set(FRONT + REAR + LEFT + RIGHT)
        for name in sfl.required_list(
                self._safety.cfg['safety_required_sonars']):
            if name not in known:
                self.get_logger().error(
                    'safety_required_sonars: unknown sonar %r; the robot '
                    'will not move' % name)

        self._recorder = self._make_recorder()
        self._target = None
        self._target_stamp = None
        self._pose = None
        self._pose_stamp = None
        self._poses = deque(maxlen=150)   # recent (time, pose), 3 s at 50 Hz
        self._ranges = {}
        self._range_stamps = {}
        self._stale_after = float(
            self.get_parameter('target_stale_timeout').value)

        self._cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self._state_pub = self.create_publisher(String, 'behavior/state', 10)
        self._safety_pub = self.create_publisher(String, 'behavior/safety', 10)
        # Stored target position for the arm (blind approach, item 54):
        self._pick_pub = self.create_publisher(
            PointStamped, 'arm/pick_target', 10)
        self.create_subscription(
            String, '/vision/target', self._on_target, 10)
        self.create_subscription(Odometry, 'odom', self._on_odom, 10)
        for name in FRONT + REAR + LEFT + RIGHT:
            self.create_subscription(
                Range, '/ultrasonic/' + name,
                lambda msg, n=name: self._on_range(n, msg.range), 10)
        self._arm_clients = {
            a: self.create_client(Trigger, 'arm/' + a)
            for a in ('pick', 'deposit', 'stow')}
        self._arm_stop = self.create_client(Trigger, 'arm/stop')
        rate = float(self.get_parameter('rate_hz').value)
        self.create_timer(1.0 / max(rate, 0.1), self._tick)
        # Watchdog runs faster than the tick so a stalled tick is caught:
        self.create_timer(0.1, self._watchdog)
        # Registered after the declarations so startup values are not checked:
        self.add_on_set_parameters_callback(self._on_set_parameters)
        if not self.get_parameter('enabled').value:
            self.get_logger().warning(
                "Behavior disabled (parameter 'enabled' false): robot will "
                'not move. Set enabled:=true to start searching.')

    # Live tuning: apply allowed changes to the running logic, refuse bad ones:
    def _on_set_parameters(self, params):
        changes = {p.name: p.value for p in params if p.name in tu.TUNABLES}
        current = dict(self._machine.p)
        current.update(self._safety.cfg)
        errors = tu.validate_changes(changes, current)
        if errors:
            return SetParametersResult(
                successful=False, reason='; '.join(errors))
        for name, value in changes.items():
            if name in self._safety.cfg:
                self._safety.cfg[name] = value
            else:
                self._machine.set_param(name, value)
            self.get_logger().info('%s set to %g' % (name, value))
        return SetParametersResult(successful=True)

    # Pickup attempt log (JSON Lines, one file per run); '' disables it:
    def _make_recorder(self):
        folder = str(self.get_parameter('trial_log_dir').value).strip()
        self._log_writer = None
        if not folder:
            return None
        run_id = time.strftime('run_%Y%m%d_%H%M%S')
        path = os.path.join(os.path.expanduser(folder), run_id + '.jsonl')
        try:
            self._log_writer = tl.JsonlWriter(path)
        except OSError as exc:
            self.get_logger().error('trial log disabled: %s' % exc)
            return None
        self.get_logger().info('logging pickup attempts to %s' % path)
        return tl.TrialRecorder(
            self._machine, self._log_writer, run_id,
            surface=self.get_parameter('trial_surface').value,
            lighting=self.get_parameter('trial_lighting').value)

    # True while enabled; on the switch to disabled publish zero once so the
    # last cmd_vel cannot keep the robot moving:
    def _check_enabled(self) -> bool:
        enabled = bool(self.get_parameter('enabled').value)
        if self._was_enabled and not enabled:
            self._cmd_pub.publish(Twist())
            self._safety.reset()
            if self._arm_stop.service_is_ready():
                self._arm_stop.call_async(Trigger.Request())
            self.get_logger().warning(
                'behavior disabled: sent zero velocity and arm stop')
        self._was_enabled = enabled
        return enabled

    # Time in seconds:
    def _now(self):
        return self.get_clock().now().nanoseconds / 1e9

    # Sonar callback (local receive time, so clock skew cannot hide a stall):
    def _on_range(self, name, value) -> None:
        self._ranges[name] = value
        self._range_stamps[name] = self._now()

    # Odometry callback (pose for the search pattern):
    def _on_odom(self, msg) -> None:
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        pos = msg.pose.pose.position
        self._pose = (pos.x, pos.y, yaw)
        self._pose_stamp = self._now()
        if all(math.isfinite(v) for v in self._pose):
            self._poses.append((self._pose_stamp, self._pose))

    # Target callback:
    def _on_target(self, msg) -> None:
        try:
            self._target = json.loads(msg.data)
        except ValueError:
            self._target = None
        if not isinstance(self._target, dict):
            self._target = None
        self._target_stamp = self._now()
        if self._target is not None:
            # Where the robot was when the picture was taken:
            age = self._target.get('frame_age_s')
            self._target['seen_pose'] = (
                bl.pose_at(self._poses, self._target_stamp - age)
                if isinstance(age, (int, float)) and math.isfinite(age)
                else None)

    # Main loop:
    def _tick(self) -> None:
        if not self._check_enabled():
            return
        now = self._now()
        # Never-heard sensors read 'inf' (not installed); sensors that went
        # silent read 0 (blocked). See sonar_scheduler.apply_staleness.
        stale = float(self.get_parameter('sonar_stale_timeout').value)

        def sonars(names):
            return ss.apply_staleness(
                names, self._ranges, self._range_stamps, now, stale)

        front = sonars(FRONT)
        # Finding #11: a rear sonar that never reported blocks reversing.
        rear = ss.apply_staleness(
            REAR, self._ranges, self._range_stamps, now, stale,
            missing_value=0.0 if self._machine.p['recover_requires_rear']
            else math.inf)
        target = bl.fresh_target(
            self._target, self._target_stamp, now, self._stale_after)
        left = sonars(LEFT)
        right = sonars(RIGHT)
        # Without fresh odometry (drive node off) SEARCH falls back to spinning.
        pose = self._pose
        if self._pose_stamp is None or now - self._pose_stamp > 1.0:
            pose = None
        cmd = self._machine.step(
            now, target, front, rear, left, right, pose=pose)
        if self._recorder:
            self._recorder.update(now, target or self._target)
        # Safety output stage is the last filter before cmd_vel:
        self._safety.note_update(now)
        sonars_ok = sfl.sonars_healthy(
            FRONT + REAR + LEFT + RIGHT, self._range_stamps, now, stale,
            bool(self.get_parameter('safety_require_sonars').value))
        required_ok = sfl.required_sonars_ok(
            self._safety.cfg['safety_required_sonars'], self._range_stamps,
            now, stale)
        lin, ang = self._safety.apply(
            now, float(cmd.linear), float(cmd.angular),
            sfl.front_minimum(front),
            sonars_ok, required_ok)
        self._log_safety()
        twist = Twist()
        twist.linear.x = float(lin)
        twist.angular.z = float(ang)
        self._cmd_pub.publish(twist)
        if cmd.target_xy is not None:
            self._publish_pick_target(cmd.target_xy)
        if cmd.arm_action:
            self._call_arm(cmd.arm_action)
        self._state_pub.publish(String(data=self._machine.state))

    # Tell the arm where the stored target is (every tick while it applies,
    # so the arm has it before the pick request arrives):
    def _publish_pick_target(self, xy) -> None:
        msg = PointStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.point.x = float(xy[0])
        msg.point.y = float(xy[1])
        self._pick_pub.publish(msg)

    # Publish zero if the main tick stopped running (enabled only):
    def _watchdog(self) -> None:
        if not self._check_enabled():
            return
        if self._safety.timed_out(self._now()):
            self._cmd_pub.publish(Twist())
            self._safety.apply(self._now(), 0.0, 0.0, 0.0, False)
            self._log_safety()

    # Log a safety intervention once per change of reason:
    def _log_safety(self) -> None:
        reason = self._safety.reason
        self._safety_pub.publish(String(data=reason))
        if reason != self._last_safety_reason:
            if reason and reason not in ('clamped', 'accel_limited'):
                self.get_logger().warning('safety stop: %s' % reason)
            self._last_safety_reason = reason

    # Call arm service:
    def _call_arm(self, action) -> None:
        client = self._arm_clients[action]
        if not client.service_is_ready():
            self.get_logger().error('arm/%s service not available' % action)
            self._machine.arm_result(False, self._now(), action)
            return
        future = client.call_async(Trigger.Request())
        future.add_done_callback(
            lambda f, a=action: self._on_arm_done(a, f))

    # Arm result:
    def _on_arm_done(self, action, future) -> None:
        try:
            res = future.result()
            ok = bool(res.success)
            self.get_logger().info('arm/%s: %s' % (action, res.message))
        except Exception as exc:
            self.get_logger().error('arm/%s failed: %s' % (action, exc))
            ok = False
        self._machine.arm_result(ok, self._now(), action)
        if self._recorder:
            self._recorder.update(self._now(), self._target)


# Main:
def main(args=None) -> None:
    """Run the behavior node."""
    # Python handles Ctrl-C itself: ROS would close the publisher before the
    # last stop command below is sent.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = BehaviorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node._cmd_pub.publish(Twist())
        if node._log_writer:
            node._log_writer.close()
        node.destroy_node()
        rclpy.try_shutdown()
