"""Launch the team's candidate planners, selector and current controller."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('f1tenth_current_control')
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='none',
                              choices=['none', 'wall', 'gap', 'pure_pursuit']),
        DeclareLaunchArgument('wall_odom', default_value='/vesc/odom'),
        DeclareLaunchArgument('scan', default_value='/scan'),
        DeclareLaunchArgument('path_tracker', default_value='false'),
        DeclareLaunchArgument('config', default_value=PathJoinSubstitution(
            [share, 'config', 'control.yaml'])),
        Node(package='wall_follow', executable='wall_follow_node.py', output='screen',
             remappings=[('/scan', LaunchConfiguration('scan')),
                         ('/odom', LaunchConfiguration('wall_odom')),
                         ('/ego_racecar/odom', '/team/unused_sim_odom')]),
        Node(package='gap_follow', executable='reactive_node.py', output='screen',
             remappings=[('/scan', LaunchConfiguration('scan'))]),
        Node(package='f1tenth_decision', executable='decision_node', output='screen',
             parameters=[{'mode': LaunchConfiguration('mode')}]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution(
            [share, 'launch', 'control.launch.py'])), launch_arguments={
                'config': LaunchConfiguration('config'),
                'path_tracker': LaunchConfiguration('path_tracker'),
            }.items()),
    ])
