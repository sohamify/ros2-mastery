import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.conditions import IfCondition


def generate_launch_description():
    use_rviz = LaunchConfiguration('rviz')
    headless = LaunchConfiguration('headless')
    nav_share = get_package_share_directory('my_bot_navigation')
    sim_share = get_package_share_directory('my_bot_gazebo')
    bringup_share = get_package_share_directory('nav2_bringup')

    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')

    declare_map = DeclareLaunchArgument(
        'map', default_value=os.path.join(nav_share, 'maps', 'room.yaml'),
        description='Map YAML to localize in')
    declare_params = DeclareLaunchArgument(
        'params_file', default_value=os.path.join(nav_share, 'config', 'nav2_params.yaml'),
        description='Nav2 parameters')

    # 1) Simulation (Lesson 10), without its own RViz
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(sim_share, 'launch', 'sim.launch.py')),
        launch_arguments={'rviz': 'false'}.items(),
    )

    # 2) Nav2: map_server + amcl + all navigation servers + lifecycle managers
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup_share, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': map_yaml,
            'params_file': params_file,
            'use_sim_time': 'true',
            'autostart': 'true',
            'use_composition': 'False',   # separate processes: clearer logs while learning
        }.items(),
    )

    # 3) RViz with Nav2's ready-made view (map, costmaps, paths, particles, Nav2 panel)
    rviz = Node(
        package='rviz2', executable='rviz2',
        arguments=['-d', os.path.join(bringup_share, 'rviz', 'nav2_default_view.rviz')],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )
    

    return LaunchDescription([declare_map, declare_params, sim, nav2, rviz])