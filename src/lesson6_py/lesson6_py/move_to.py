import sys

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from action_msgs.msg import GoalStatus
from robot_interfaces.action import MoveToPoint

STATUS_NAMES = {
    GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
    GoalStatus.STATUS_ABORTED: 'ABORTED',
    GoalStatus.STATUS_CANCELED: 'CANCELED',
}


def main():
    rclpy.init()
    args = remove_ros_args(sys.argv)[1:]
    if len(args) < 2:
        print('usage: move_to <x> <y> [cancel_after_sec]')
        rclpy.try_shutdown()
        return 1
    x, y = float(args[0]), float(args[1])
    cancel_after = float(args[2]) if len(args) > 2 else None

    node = Node('move_to_client')
    client = ActionClient(node, MoveToPoint, 'move_to_point')
    try:
        if not client.wait_for_server(timeout_sec=5.0):
            node.get_logger().error('move_to_point server not available')
            return 1

        goal = MoveToPoint.Goal()
        goal.x, goal.y, goal.tolerance = x, y, 0.1

        def on_feedback(feedback_msg):              # wrapper: .goal_id + .feedback
            fb = feedback_msg.feedback
            node.get_logger().info(
                f'{fb.distance_remaining:5.2f} m to go  @ ({fb.current_x:.2f}, {fb.current_y:.2f})')

        # Step 1: send the goal, wait for accept/reject
        send_future = client.send_goal_async(goal, feedback_callback=on_feedback)
        rclpy.spin_until_future_complete(node, send_future)
        goal_handle = send_future.result()
        if not goal_handle.accepted:
            node.get_logger().error('Goal REJECTED (see server log for why)')
            return 1
        node.get_logger().info('Goal accepted')

        # Step 2: wait for the result (optionally cancel partway)
        result_future = goal_handle.get_result_async()
        if cancel_after is not None:
            rclpy.spin_until_future_complete(node, result_future, timeout_sec=cancel_after)
            if not result_future.done():
                node.get_logger().warn(f'Cancelling after {cancel_after:.1f} s')
                cancel_future = goal_handle.cancel_goal_async()
                rclpy.spin_until_future_complete(node, cancel_future)
        rclpy.spin_until_future_complete(node, result_future)

        # Step 3: interpret the outcome
        wrapped = result_future.result()            # .status + .result
        result = wrapped.result
        status = STATUS_NAMES.get(wrapped.status, f'status {wrapped.status}')
        summary = (f'{status}: {result.message} '
                   f'(final distance {result.final_distance:.2f} m, {result.elapsed_sec:.1f} s)')
        if wrapped.status == GoalStatus.STATUS_SUCCEEDED:
            node.get_logger().info(summary)
            return 0
        node.get_logger().error(summary)
        return 1
    finally:
        client.destroy()
        node.destroy_node()
        rclpy.try_shutdown()