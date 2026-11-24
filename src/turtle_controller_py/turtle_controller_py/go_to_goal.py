import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from turtlesim.msg import Pose
import math

class GoToGoal(Node):
    def __init__(self):
        super().__init__('go_to_goal')
        self.publisher_ = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)
        self.subscriber = self.create_subscription(Pose, '/turtle1/pose', self.pose_callback, 10)
        
        self.current_pose = None
        
        # Goal parameters
        self.goal_x = 8.0
        self.goal_y = 8.0
        self.tolerance = 0.1
        
        # Controller gains
        self.Kp_lin = 1.5
        self.Kp_ang = 6.0
        
        # Create a timer to run the control loop
        self.timer = self.create_timer(0.05, self.control_loop) # 20 Hz

    def pose_callback(self, msg):
        self.current_pose = msg

    def control_loop(self):
        if self.current_pose is None:
            return

        # Calculate errors
        dx = self.goal_x - self.current_pose.x
        dy = self.goal_y - self.current_pose.y
        distance = math.sqrt(dx**2 + dy**2)
        
        # Check if goal is reached
        if distance < self.tolerance:
            self.get_logger().info('Goal reached!')
            self.stop_robot()
            self.timer.cancel()
            return

        # Calculate heading error
        desired_theta = math.atan2(dy, dx)
        angle_error = desired_theta - self.current_pose.theta
        
        # CRITICAL: Wrap angle error to [-pi, pi] to prevent spinning the long way
        while angle_error > math.pi:
            angle_error -= 2 * math.pi
        while angle_error < -math.pi:
            angle_error += 2 * math.pi

        # Proportional control
        cmd = Twist()
        cmd.linear.x = self.Kp_lin * distance
        cmd.angular.z = self.Kp_ang * angle_error
        
        # Limit max speeds (optional but recommended)
        cmd.linear.x = min(cmd.linear.x, 2.0)
        cmd.angular.z = min(cmd.angular.z, 3.0) if cmd.angular.z > 0 else max(cmd.angular.z, -3.0)

        self.publisher_.publish(cmd)

    def stop_robot(self):
        cmd = Twist()
        cmd.linear.x = 0.0
        cmd.angular.z = 0.0
        self.publisher_.publish(cmd)

def main(args=None):
    rclpy.init(args=args)
    node = GoToGoal()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()