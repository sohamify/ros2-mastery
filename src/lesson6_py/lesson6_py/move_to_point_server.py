import math

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rcl_interfaces.msg import (FloatingPointRange, IntegerRange,
                                ParameterDescriptor, SetParametersResult)
from geometry_msgs.msg import Twist
from turtlesim.msg import Pose
from robot_interfaces.action import MoveToPoint

# name: (default, description, min, max). All are doubles and can change at runtime.
TUNABLE_PARAMS = {
    'world_min':         (0.5,  'smallest allowed goal coordinate (m)',       0.0, 11.0),
    'world_max':         (10.5, 'largest allowed goal coordinate (m)',        0.0, 11.0),
    'default_tolerance': (0.1,  'tolerance used when goal.tolerance is 0 (m)', 0.01, 1.0),
    'goal_timeout':      (30.0, 'abort a goal after this long (s)',           1.0, 300.0),
    'feedback_period':   (0.2,  'time between feedback messages (s)',         0.02, 5.0),
    'kp_linear':         (1.5,  'P gain: distance -> forward speed (1/s)',    0.0, 10.0),
    'kp_angular':        (6.0,  'P gain: heading error -> turn rate (1/s)',   0.0, 20.0),
    'max_linear_speed':  (2.0,  'forward speed limit (m/s)',                  0.0, 5.0),
    'max_angular_speed': (3.0,  'turn rate limit (rad/s)',                    0.0, 10.0),
}


class MoveToPointServer(Node):
    def __init__(self):
        super().__init__('move_to_point_server')

        # 1) Declare tunable doubles with description + allowed range
        self.cfg = {}
        for name, (default, description, lo, hi) in TUNABLE_PARAMS.items():
            descriptor = ParameterDescriptor(
                description=description,
                floating_point_range=[FloatingPointRange(from_value=lo, to_value=hi, step=0.0)],
            )
            self.declare_parameter(name, default, descriptor)
            self.cfg[name] = self.get_parameter(name).value   # value AFTER overrides

        # 2) A read-only integer: the loop rate is fixed once the node is running
        self.declare_parameter(
            'control_rate_hz', 20,
            ParameterDescriptor(
                description='control loop frequency (Hz), fixed at startup',
                read_only=True,
                integer_range=[IntegerRange(from_value=1, to_value=100, step=1)],
            ),
        )
        self.control_rate_hz = self.get_parameter('control_rate_hz').value

        # 3) Validate and apply runtime changes (register AFTER declaring)
        self.add_on_set_parameters_callback(self.on_set_parameters)

        self.pose = None
        self.busy = False
        self.cmd_pub = self.create_publisher(Twist, 'turtle1/cmd_vel', 10)
        self.pose_sub = self.create_subscription(Pose, 'turtle1/pose', self.on_pose, 10)
        self.action_server = ActionServer(
            self, MoveToPoint, 'move_to_point',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=ReentrantCallbackGroup(),
        )
        self.get_logger().info(
            f'move_to_point server ready: kp_linear={self.cfg["kp_linear"]}, '
            f'kp_angular={self.cfg["kp_angular"]}, rate={self.control_rate_hz} Hz')

    # ---------- parameters ----------
    def on_set_parameters(self, params):
        """Called BEFORE new values are applied. Return successful=False to reject."""
        candidate = dict(self.cfg)
        for p in params:
            if p.name in candidate:
                candidate[p.name] = p.value

        # Rules that involve SEVERAL parameters can't be expressed as ranges
        if candidate['world_min'] >= candidate['world_max']:
            return SetParametersResult(
                successful=False, reason='world_min must be smaller than world_max')

        self.cfg = candidate        # swap the whole dict at once: readers never see a half-update
        for p in params:
            self.get_logger().info(f'parameter {p.name} -> {p.value}')
        return SetParametersResult(successful=True)

    def on_pose(self, msg):
        self.pose = msg

    # ---------- action callbacks ----------
    def goal_callback(self, goal_request):
        x, y = goal_request.x, goal_request.y
        lo, hi = self.cfg['world_min'], self.cfg['world_max']
        if self.busy:
            self.get_logger().warn(f'Rejecting ({x:.2f}, {y:.2f}): already executing a goal')
            return GoalResponse.REJECT
        if not (lo <= x <= hi and lo <= y <= hi):
            self.get_logger().warn(f'Rejecting ({x:.2f}, {y:.2f}): outside [{lo}, {hi}]')
            return GoalResponse.REJECT
        self.busy = True
        self.get_logger().info(f'Accepted goal ({x:.2f}, {y:.2f})')
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        self.get_logger().info('Cancel requested, accepting')
        return CancelResponse.ACCEPT

    def execute_callback(self, goal_handle):
        goal = goal_handle.request
        start = self.get_clock().now()
        rate = self.create_rate(self.control_rate_hz)
        last_feedback = -1e9
        distance = float('nan')

        try:
            while rclpy.ok():
                cfg = self.cfg            # snapshot: one consistent set of values per cycle
                tolerance = goal.tolerance if goal.tolerance > 0.0 else cfg['default_tolerance']
                elapsed = (self.get_clock().now() - start).nanoseconds / 1e9

                if self.pose is None:
                    rate.sleep()
                    continue

                dx, dy = goal.x - self.pose.x, goal.y - self.pose.y
                distance = math.hypot(dx, dy)

                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    return self.make_result(False, distance, elapsed, 'canceled by client')
                if elapsed > cfg['goal_timeout']:
                    goal_handle.abort()
                    return self.make_result(False, distance, elapsed,
                                            f'timeout after {cfg["goal_timeout"]:.0f} s')
                if distance < tolerance:
                    goal_handle.succeed()
                    return self.make_result(True, distance, elapsed, 'reached goal')

                heading_error = math.atan2(dy, dx) - self.pose.theta
                heading_error = math.atan2(math.sin(heading_error), math.cos(heading_error))
                cmd = Twist()
                cmd.linear.x = min(cfg['kp_linear'] * distance * max(0.0, math.cos(heading_error)),
                                   cfg['max_linear_speed'])
                w_max = cfg['max_angular_speed']
                cmd.angular.z = max(-w_max, min(w_max, cfg['kp_angular'] * heading_error))
                self.cmd_pub.publish(cmd)

                if elapsed - last_feedback >= cfg['feedback_period']:
                    feedback = MoveToPoint.Feedback()
                    feedback.distance_remaining = distance
                    feedback.current_x = self.pose.x
                    feedback.current_y = self.pose.y
                    goal_handle.publish_feedback(feedback)
                    last_feedback = elapsed

                rate.sleep()

            goal_handle.abort()
            return self.make_result(False, distance, 0.0, 'server shutting down')
        finally:
            self.cmd_pub.publish(Twist())
            self.destroy_rate(rate)
            self.busy = False

    @staticmethod
    def make_result(success, distance, elapsed, message):
        result = MoveToPoint.Result()
        result.success = success
        result.final_distance = distance
        result.elapsed_sec = elapsed
        result.message = message
        return result


def main():
    rclpy.init()
    node = MoveToPointServer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()