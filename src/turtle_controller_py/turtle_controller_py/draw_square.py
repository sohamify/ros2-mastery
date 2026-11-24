import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from turtlesim.msg import Pose


def wrap_to_pi(angle):
    """Wrap an angle to [-pi, pi]."""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


class DrawSquare(Node):
    """Closed-loop square on a single turtle.

    Pose and cmd_vel are for the SAME turtle. Set the turtle name
    in __init__ (turtle1 by default).
    """

    FORWARD = 'FORWARD'
    TURN = 'TURN'
    DONE = 'DONE'

    def __init__(self):
        super().__init__('draw_square')

        # ---- pick the turtle you actually want to drive ----
        self.turtle_name = 'turtle1'

        pose_topic = f'/{self.turtle_name}/pose'
        cmd_topic  = f'/{self.turtle_name}/cmd_vel'

        self.publisher_ = self.create_publisher(Twist, cmd_topic, 10)
        self.subscription = self.create_subscription(
            Pose, pose_topic, self.pose_callback, 10)

        self.pose = None

        # Geometry
        self.side_length = 2.0          # meters
        self.turn_angle = math.pi / 2.0 # 90 degrees
        self.dist_tol = 0.02            # meters
        self.ang_tol = 0.02             # radians (~1.1 deg)

        # Speeds
        self.linear_speed = 1.0
        self.angular_speed = 1.5

        # State machine
        self.state = self.FORWARD
        self.sides_done = 0
        self.start_pose = None          # (x, y) at start of current FORWARD
        self.target_theta = 0.0         # for TURN state

        self.timer = self.create_timer(0.05, self.control_loop)
        self.get_logger().info(
            f'Draw-square started on {self.turtle_name} '
            f'(pose={pose_topic}, cmd={cmd_topic})')

    def pose_callback(self, msg):
        self.pose = msg

    # ---- helpers -------------------------------------------------
    def begin_forward(self):
        self.state = self.FORWARD
        self.start_pose = (self.pose.x, self.pose.y)
        self.get_logger().info(
            f'FORWARD side {self.sides_done + 1} '
            f'from ({self.pose.x:.2f}, {self.pose.y:.2f})')

    def begin_turn(self):
        self.state = self.TURN
        self.target_theta = wrap_to_pi(self.pose.theta + self.turn_angle)
        self.get_logger().info(
            f'TURN to {self.target_theta:.2f} rad '
            f'(current {self.pose.theta:.2f})')

    def _publish_stop(self):
        self.publisher_.publish(Twist())

    # ---- control loop -------------------------------------------
    def control_loop(self):
        if self.pose is None:
            return

        cmd = Twist()

        if self.state == self.FORWARD:
            if self.start_pose is None:
                self.begin_forward()

            dx = self.pose.x - self.start_pose[0]
            dy = self.pose.y - self.start_pose[1]
            travelled = math.sqrt(dx * dx + dy * dy)

            if travelled >= self.side_length - self.dist_tol:
                # Stop for this cycle, then begin turning next tick.
                self._publish_stop()
                self.begin_turn()
                return

            cmd.linear.x = self.linear_speed
            cmd.angular.z = 0.0

        elif self.state == self.TURN:
            err = wrap_to_pi(self.target_theta - self.pose.theta)

            if abs(err) < self.ang_tol:
                self._publish_stop()
                self.sides_done += 1
                if self.sides_done >= 4:
                    self.get_logger().info('Square complete!')
                    self.state = self.DONE
                    self.timer.cancel()
                else:
                    self.start_pose = None   # force re-init next tick
                    self.state = self.FORWARD
                    self.get_logger().info(
                        f'Turn done, next side {self.sides_done + 1}')
                return

            w = 2.0 * err
            if w >  self.angular_speed: w =  self.angular_speed
            if w < -self.angular_speed: w = -self.angular_speed
            cmd.linear.x = 0.0
            cmd.angular.z = w

        elif self.state == self.DONE:
            return

        self.publisher_.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = DrawSquare()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()