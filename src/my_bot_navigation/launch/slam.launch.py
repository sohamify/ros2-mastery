import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    nav_share = get_package_share_directory('my_bot_navigation')
    sim_share = get_package_share_directory('my_bot_gazebo')
    slam_share = get_package_share_directory('slam_toolbox')

    # 1) The whole simulation from Lesson 10, without its RViz (we use our own below)
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(sim_share, 'launch', 'sim.launch.py')),
        launch_arguments={'rviz': 'false'}.items(),
    )

    # 2) slam_toolbox, using ITS launch file (it handles the node's lifecycle for us)
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_share, 'launch', 'online_async_launch.py')),
        launch_arguments={
            'slam_params_file': os.path.join(nav_share, 'config', 'slam.yaml'),
            'use_sim_time': 'true',
        }.items(),
    )

    # 3) RViz with a SLAM-specific config
    rviz = Node(
        package='rviz2', executable='rviz2',
        arguments=['-d', os.path.join(nav_share, 'rviz', 'slam.rviz')],
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([sim, slam, rviz])