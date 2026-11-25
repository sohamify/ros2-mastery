import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import (QoSProfile, ReliabilityPolicy, DurabilityPolicy,
                       qos_profile_sensor_data)
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String


class BatteryMonitor(Node):
    def __init__(self):
        super().__init__('battery_monitor')

        # QoS must be COMPATIBLE with each publisher
        self.battery_sub = self.create_subscription(
            BatteryState, 'battery', self.on_battery, qos_profile_sensor_data)

        latched_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.info_sub = self.create_subscription(
            String, 'robot_info', self.on_info, latched_qos)

        self.low_threshold = 0.20
        self.warned = False

    def on_info(self, msg: String):
        self.get_logger().info(f'Robot info: {msg.data}')

    def on_battery(self, msg: BatteryState):
        pct = msg.percentage * 100.0
        self.get_logger().info(
            f'Battery {pct:.1f}% ({msg.voltage:.2f} V)', throttle_duration_sec=2.0)
        if msg.percentage < self.low_threshold and not self.warned:
            self.get_logger().warn(f'LOW BATTERY {pct:.1f}% - return to dock!')
            self.warned = True   # warn once, don't spam the log at 10 Hz


def main():
    rclpy.init()
    node = BatteryMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()