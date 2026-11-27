import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('my_bot_description')
    default_model = os.path.join(pkg_share, 'urdf', 'my_bot.urdf.xacro')
    default_rviz = os.path.join(pkg_share, 'rviz', 'display.rviz')

    model = LaunchConfiguration('model')
    use_gui = LaunchConfiguration('use_gui')
    rviz_config = LaunchConfiguration('rviz_config')

    # Run xacro at launch time; the result (URDF text) becomes a STRING parameter.
    # value_type=str is required, otherwise the launch system tries to parse it as YAML.
    robot_description = ParameterValue(Command(['xacro ', model]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('model', default_value=default_model,
                              description='Path to the robot Xacro/URDF file'),
        DeclareLaunchArgument('use_gui', default_value='true',
                              description='Show joint sliders'),
        DeclareLaunchArgument('rviz_config', default_value=default_rviz,
                              description='RViz2 config file'),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}], output='screen'),

        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             condition=IfCondition(use_gui)),
        Node(package='joint_state_publisher', executable='joint_state_publisher',
             condition=UnlessCondition(use_gui)),

        Node(package='rviz2', executable='rviz2',
             arguments=['-d', rviz_config], output='screen'),
    ])