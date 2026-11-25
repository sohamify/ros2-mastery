import math
import random

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from robot_interfaces.msg import RobotStatus, MotorStatus


class StatusPublisher(Node):
    def __init__(self):
        super().__init__('status_publisher')
        self.pub = self.create_publisher(RobotStatus, 'robot_status', 10)
        self.timer = self.create_timer(0.5, self.publish_status)   # 2 Hz
        self.t = 0.0
        self.battery = 1.0

    def publish_status(self):
        self.t += 0.5
        self.battery = max(0.0, self.battery - 0.01)

        msg = RobotStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.robot_name = 'sim_bot'
        msg.mode = RobotStatus.MODE_AUTONOMOUS          # constants live on the class
        msg.battery_percentage = self.battery

        for side in ('left', 'right'):
            motor = MotorStatus()
            motor.name = f'{side}_wheel'
            motor.velocity = 5.0 + math.sin(self.t)
            motor.temperature = 35.0 + 0.5 * self.t + random.uniform(-0.5, 0.5)  # heats up
            motor.fault = motor.temperature > 70.0
            msg.motors.append(motor)                    # array of messages = Python list

        if self.battery < 0.2:
            msg.active_warnings.append('LOW_BATTERY')
        if any(m.fault for m in msg.motors):
            msg.active_warnings.append('MOTOR_OVERHEAT')
            msg.mode = RobotStatus.MODE_ERROR

        self.pub.publish(msg)


def main():
    rclpy.init()
    node = StatusPublisher()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()