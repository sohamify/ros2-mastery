import math
import sys

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.utilities import remove_ros_args
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose

STATUS_NAMES = {
    GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
    GoalStatus.STATUS_ABORTED: 'ABORTED',
    GoalStatus.STATUS_CANCELED: 'CANCELED',
}


def make_pose(node: Node, x: float, y: float, yaw: float) -> PoseStamped:
    pose = PoseStamped()
    pose.header.frame_id = 'map'                          # goals are expressed in the MAP frame
    pose.header.stamp = node.get_clock().now().to_msg()   # sim time (see use_sim_time below)
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation.z = math.sin(yaw / 2.0)         # yaw -> quaternion (Lesson 8)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


def main():
    rclpy.init()
    args = remove_ros_args(sys.argv)[1:]
    if len(args) < 2:
        print('usage: nav_to <x> <y> [yaw_deg]')
        rclpy.try_shutdown()
        return 1
    x, y = float(args[0]), float(args[1])
    yaw = math.radians(float(args[2])) if len(args) > 2 else 0.0

    # use_sim_time: our goal's timestamp must be in SIMULATION time, or tf lookups
    # inside Nav2 fail with "extrapolation into the future" (Lesson 10, nuance 1)
    node = Node('nav_to_client',
                parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
    client = ActionClient(node, NavigateToPose, 'navigate_to_pose')

    try:
        if not client.wait_for_server(timeout_sec=10.0):
            node.get_logger().error('navigate_to_pose not available: is Nav2 active?')
            return 1

        # Wait for /clock so the stamp isn't 0
        while rclpy.ok() and node.get_clock().now().nanoseconds == 0:
            rclpy.spin_once(node, timeout_sec=0.1)

        goal = NavigateToPose.Goal()
        goal.pose = make_pose(node, x, y, yaw)

        def on_feedback(msg):
            fb = msg.feedback
            node.get_logger().info(
                f'{fb.distance_remaining:5.2f} m left | '
                f'ETA {fb.estimated_time_remaining.sec:3d} s | '
                f'recoveries {fb.number_of_recoveries}',
                throttle_duration_sec=1.0)

        send_future = client.send_goal_async(goal, feedback_callback=on_feedback)
        rclpy.spin_until_future_complete(node, send_future)
        goal_handle = send_future.result()
        if not goal_handle.accepted:
            node.get_logger().error('Goal rejected')
            return 1
        node.get_logger().info(f'Navigating to ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f} deg)')

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(node, result_future)
        status = result_future.result().status
        name = STATUS_NAMES.get(status, f'status {status}')
        if status == GoalStatus.STATUS_SUCCEEDED:
            node.get_logger().info(f'Navigation {name}')
            return 0
        node.get_logger().error(f'Navigation {name}')
        return 1
    finally:
        client.destroy()
        node.destroy_node()
        rclpy.try_shutdown()