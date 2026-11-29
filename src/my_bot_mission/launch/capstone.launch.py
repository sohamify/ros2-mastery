import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    nav_share = get_package_share_directory('my_bot_navigation')
    args = {name: LaunchConfiguration(name) for name in
            ['runs', 'target_x', 'target_y', 'headless', 'rviz']}

    nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav_share, 'launch', 'nav.launch.py')),
        launch_arguments={'headless': args['headless'], 'rviz': args['rviz']}.items())

    mission = Node(
        package='my_bot_mission', executable='photo_mission', output='screen',
        ros_arguments=['-p', 'use_sim_time:=true'],          # global: covers BasicNavigator too
        parameters=[{'runs': args['runs'],
                     'target_x': args['target_x'], 'target_y': args['target_y']}])

    return LaunchDescription([
        DeclareLaunchArgument('runs', default_value='1'),
        DeclareLaunchArgument('target_x', default_value='2.0'),
        DeclareLaunchArgument('target_y', default_value='-1.5'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        nav, mission])