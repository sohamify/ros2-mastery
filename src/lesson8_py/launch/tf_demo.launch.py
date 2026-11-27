from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='turtlesim', executable='turtlesim_node', name='turtlesim'),

        # Dynamic frames: one broadcaster per turtle, same code, different parameters
        Node(package='lesson8_py', executable='turtle_tf_broadcaster', name='tf_turtle1',
             parameters=[{'turtle_name': 'turtle1'}]),
        Node(package='lesson8_cpp', executable='turtle_tf_broadcaster', name='tf_turtle2',
             parameters=[{'turtle_name': 'turtle2'}]),     # C++ version for turtle2

        # Static frame: camera mounted 0.3 m forward, 0.1 m up, pitched 0.2 rad (~11°) down
        Node(package='tf2_ros', executable='static_transform_publisher', name='camera_mount',
             arguments=['--x', '0.3', '--z', '0.1', '--pitch', '0.2',
                        '--frame-id', 'turtle1', '--child-frame-id', 'turtle1_camera']),

        Node(package='lesson8_py', executable='turtle_follower', name='turtle_follower',
             output='screen'),
        Node(package='lesson8_py', executable='object_to_world', name='object_to_world',
             output='screen'),
    ])