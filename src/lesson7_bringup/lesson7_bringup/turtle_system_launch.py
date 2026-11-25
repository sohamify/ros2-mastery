import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Find the INSTALLED config file (in install/, not src/)
    default_params = os.path.join(
        get_package_share_directory('lesson7_bringup'), 'config', 'turtle_system.yaml')

    # Launch arguments: user-settable at the command line, e.g. run_patrol:=false
    params_file = LaunchConfiguration('params_file')
    run_patrol = LaunchConfiguration('run_patrol')

    declare_params_file = DeclareLaunchArgument(
        'params_file', default_value=default_params,
        description='YAML file with parameters for all nodes')
    declare_run_patrol = DeclareLaunchArgument(
        'run_patrol', default_value='true',
        description='Start the patrol mission (true/false)')

    turtlesim = Node(
        package='turtlesim', executable='turtlesim_node',
        name='turtlesim', output='screen')

    server = Node(
        package='lesson6_py', executable='move_to_point_server',
        name='move_to_point_server', output='screen',
        parameters=[params_file])

    patrol = Node(
        package='lesson6_cpp', executable='patrol',
        name='patrol', output='screen',
        parameters=[params_file],
        condition=IfCondition(run_patrol))

    return LaunchDescription([
        declare_params_file,
        declare_run_patrol,
        turtlesim,
        server,
        patrol,
    ])