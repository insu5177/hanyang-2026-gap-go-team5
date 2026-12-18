from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = LaunchConfiguration('config')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=PathJoinSubstitution([
            FindPackageShare('f1tenth_current_control'), 'config', 'control.yaml'])),
        DeclareLaunchArgument('path_tracker', default_value='false'),
        Node(package='f1tenth_current_control', executable='current_controller',
             name='current_controller', parameters=[config], output='screen'),
        Node(package='f1tenth_current_control', executable='path_tracker', name='path_tracker',
             parameters=[config], output='screen', condition=IfCondition(LaunchConfiguration('path_tracker'))),
    ])
