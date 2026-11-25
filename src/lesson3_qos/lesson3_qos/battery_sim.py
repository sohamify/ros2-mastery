import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import (QoSProfile, ReliabilityPolicy, DurabilityPolicy,
                       HistoryPolicy, qos_profile_sensor_data)
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String


class BatterySim(Node):
    def __init__(self):
        super().__init__('battery_sim')

        # 1) Sensor stream: best effort, small queue. Old readings are useless.
        self.battery_pub = self.create_publisher(
            BatteryState, 'battery', qos_profile_sensor_data)

        # 2) Latched info: published ONCE, late subscribers still get it.
        latched_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.info_pub = self.create_publisher(String, 'robot_info', latched_qos)
        self.info_pub.publish(
            String(data='model=sim_bot; battery=4S LiPo; max_speed=0.5 m/s'))

        self.percentage = 1.0
        self.timer = self.create_timer(0.1, self.publish_battery)   # 10 Hz

    def publish_battery(self):
        self.percentage = max(0.0, self.percentage - 0.002)   # drains 2%/s
        msg = BatteryState()
        msg.header.stamp = self.get_clock().now().to_msg()     # WHEN was this measured
        msg.header.frame_id = 'base_link'                      # WHERE (matters with tf2)
        msg.percentage = self.percentage                       # 0.0–1.0, not 0–100!
        msg.voltage = 12.6 * (0.8 + 0.2 * self.percentage)
        msg.present = True
        self.battery_pub.publish(msg)


def main():
    rclpy.init()
    node = BatterySim()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()