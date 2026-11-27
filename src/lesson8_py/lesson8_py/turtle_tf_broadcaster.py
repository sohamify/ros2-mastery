import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from turtlesim.msg import Pose

from lesson8_py.transforms import quaternion_from_yaw


class TurtleTfBroadcaster(Node):
    """Publishes world -> <turtle_name> from the turtle's pose."""

    def __init__(self):
        super().__init__('turtle_tf_broadcaster')
        self.turtle_name = self.declare_parameter('turtle_name', 'turtle1').value
        self.broadcaster = TransformBroadcaster(self)
        self.pose_sub = self.create_subscription(
            Pose, f'{self.turtle_name}/pose', self.on_pose, 10)

    def on_pose(self, pose: Pose):
        t = TransformStamped()
        # Ideally this is the time the pose was MEASURED. turtlesim's Pose has
        # no header, so "now" is the best we can do (see nuance 6).
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'world'               # parent
        t.child_frame_id = self.turtle_name       # child
        t.transform.translation.x = pose.x
        t.transform.translation.y = pose.y
        t.transform.translation.z = 0.0
        t.transform.rotation = quaternion_from_yaw(pose.theta)
        self.broadcaster.sendTransform(t)


def main():
    rclpy.init()
    node = TurtleTfBroadcaster()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()