import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.conditions import IfCondition, UnlessCondition

def generate_launch_description():
    desc_share = get_package_share_directory('my_bot_description')
    sim_share = get_package_share_directory('my_bot_gazebo')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')

    xacro_file = os.path.join(desc_share, 'urdf', 'my_bot.urdf.xacro')
    rviz_config = os.path.join(desc_share, 'rviz', 'display.rviz')
    bridge_config = os.path.join(sim_share, 'config', 'bridge.yaml')
    default_world = os.path.join(sim_share, 'worlds', 'obstacles.sdf')

    world = LaunchConfiguration('world')
    use_rviz = LaunchConfiguration('rviz')
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    # 1) Gazebo itself, with our world. "-r" = start the physics immediately.
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': ['-r ', world]}.items(),
    )

    # 2) robot_state_publisher: same as Lesson 9, but on SIM time
    robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen')

    # 3) Spawn: read the URDF from /robot_description and create the robot in Gazebo
    spawn = Node(
        package='ros_gz_sim', executable='create',
        arguments=['-topic', 'robot_description', '-name', 'my_bot', '-z', '0.05'],
        output='screen')

    # 4) The bridge, configured from YAML
    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        parameters=[{'config_file': bridge_config, 'use_sim_time': True}],
        output='screen')

    # 5) RViz, also on sim time
    rviz = Node(
        package='rviz2', executable='rviz2', arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(use_rviz))
    headless = LaunchConfiguration('headless')
    gz_launch = os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')

    gazebo_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_launch),
        launch_arguments={'gz_args': ['-r ', world]}.items(),
        condition=UnlessCondition(headless))
    gazebo_headless = IncludeLaunchDescription(      # -s: server only, no GUI window
        PythonLaunchDescriptionSource(gz_launch),
        launch_arguments={'gz_args': ['-r -s --headless-rendering ', world]}.items(),
        condition=IfCondition(headless))
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=default_world,
                              description='SDF world file'),
        DeclareLaunchArgument('rviz', default_value='true'),
        gazebo,
        robot_state_publisher,
        spawn,
        bridge,
        rviz,
    ])