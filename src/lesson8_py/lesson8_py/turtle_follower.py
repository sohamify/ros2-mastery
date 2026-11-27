import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import Twist
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from turtlesim.srv import Spawn


class TurtleFollower(Node):
    def __init__(self):
        super().__init__('turtle_follower')
        self.target_frame = self.declare_parameter('target_frame', 'turtle1').value
        self.follower = self.declare_parameter('follower_name', 'turtle2').value
        self.kp_linear = self.declare_parameter('kp_linear', 1.0).value
        self.kp_angular = self.declare_parameter('kp_angular', 4.0).value
        self.stop_distance = self.declare_parameter('stop_distance', 0.5).value

        # The buffer stores ~10 s of transforms; the listener fills it from /tf and /tf_static
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.cmd_pub = self.create_publisher(Twist, f'{self.follower}/cmd_vel', 10)
        self.spawn_client = self.create_client(Spawn, 'spawn')
        self.spawned = False
        self.spawn_pending = False
        self.timer = self.create_timer(0.05, self.on_timer)   # 20 Hz

    # ---------- spawn turtle2 once (async: we're inside a timer callback!) ----------
    def try_spawn(self):
        if self.spawn_pending or not self.spawn_client.service_is_ready():
            return
        request = Spawn.Request()
        request.x, request.y, request.theta = 2.0, 2.0, 0.0
        request.name = self.follower
        self.spawn_pending = True
        self.spawn_client.call_async(request).add_done_callback(self.on_spawned)

    def on_spawned(self, future):
        self.spawn_pending = False
        self.spawned = True
        result = future.result()
        if result is not None and result.name:
            self.get_logger().info(f'Spawned {result.name}')
        else:
            self.get_logger().warn(f'Spawn returned no name ({self.follower} may already exist)')

    # ---------- control loop ----------
    def on_timer(self):
        if not self.spawned:
            self.try_spawn()
            return

        try:
            # "Where is target_frame, as seen from the follower's frame, at the latest time?"
            t = self.tf_buffer.lookup_transform(
                self.follower,       # target: express the answer in turtle2's frame
                self.target_frame,   # source: the thing we want to locate
                Time())              # Time() == 0 == "latest available"
        except TransformException as ex:
            self.get_logger().info(
                f'Waiting for {self.follower} <- {self.target_frame}: {ex}',
                throttle_duration_sec=2.0)
            return

        x = t.transform.translation.x       # meters ahead of turtle2
        y = t.transform.translation.y       # meters to turtle2's left
        distance = math.hypot(x, y)
        heading_error = math.atan2(y, x)    # already in [-pi, pi]: no wrapping!

        cmd = Twist()
        if distance > self.stop_distance:
            cmd.linear.x = min(self.kp_linear * distance * max(0.0, math.cos(heading_error)), 2.0)
            cmd.angular.z = max(-3.0, min(3.0, self.kp_angular * heading_error))
        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    node = TurtleFollower()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()