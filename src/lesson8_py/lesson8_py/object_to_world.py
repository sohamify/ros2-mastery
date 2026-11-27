import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import PointStamped
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
import tf2_geometry_msgs  # noqa: F401  (registers PointStamped & co. with tf2)


class ObjectToWorld(Node):
    def __init__(self):
        super().__init__('object_to_world')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.timer = self.create_timer(1.0, self.on_timer)

    def on_timer(self):
        # A pretend detection: 2 m straight ahead of the camera
        p = PointStamped()
        p.header.frame_id = 'turtle1_camera'
        p.header.stamp = Time().to_msg()      # "latest available" (see 8.10)
        p.point.x = 2.0

        try:
            p_world = self.tf_buffer.transform(p, 'world')
        except TransformException as ex:
            self.get_logger().info(f'Transform not available yet: {ex}', throttle_duration_sec=2.0)
            return

        self.get_logger().info(
            f'Object 2 m ahead of camera -> world '
            f'({p_world.point.x:.2f}, {p_world.point.y:.2f}, {p_world.point.z:.2f})')


def main():
    rclpy.init()
    node = ObjectToWorld()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()