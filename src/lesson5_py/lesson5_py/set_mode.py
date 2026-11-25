import sys

import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from robot_interfaces.msg import RobotStatus
from robot_interfaces.srv import SetMode

NAME_TO_MODE = {
    'idle': RobotStatus.MODE_IDLE,
    'teleop': RobotStatus.MODE_TELEOP,
    'autonomous': RobotStatus.MODE_AUTONOMOUS,
    'error': RobotStatus.MODE_ERROR,
}


def main():
    rclpy.init()
    args = remove_ros_args(sys.argv)[1:]      # strip --ros-args ... so only OUR args remain
    if not args or args[0].lower() not in NAME_TO_MODE:
        print(f'usage: set_mode <{"|".join(NAME_TO_MODE)}> [reason...]')
        rclpy.try_shutdown()
        return 1

    node = Node('set_mode_client')            # a plain Node is fine for a short script
    client = node.create_client(SetMode, 'set_mode')
    try:
        # 1) Never call a service blindly: wait for it, WITH a timeout
        if not client.wait_for_service(timeout_sec=5.0):
            node.get_logger().error('service "set_mode" not available after 5 s')
            return 1

        request = SetMode.Request()
        request.mode = NAME_TO_MODE[args[0].lower()]
        request.reason = ' '.join(args[1:]) or 'cli'

        # 2) Send asynchronously, then spin until the answer arrives — or time out
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
        if not future.done():
            node.get_logger().error('no response within 5 s')
            return 1

        response = future.result()
        log = node.get_logger().info if response.success else node.get_logger().error
        log(f'success={response.success}: {response.message}')
        return 0 if response.success else 1    # exit code -> usable in shell scripts
    finally:
        node.destroy_node()
        rclpy.try_shutdown()