from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from f1tenth_section_switch.ros_topics import DRIVE, PREVIEW
from f1tenth_section_switch.scan_clock import SCAN_CLOCK_MODES


def generate_launch_description():
    config = LaunchConfiguration('config')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=PathJoinSubstitution([
            FindPackageShare('f1tenth_section_switch'), 'config', 'switch.yaml',
        ])),
        DeclareLaunchArgument('output_topic', default_value=PREVIEW, choices=[PREVIEW, DRIVE]),
        DeclareLaunchArgument('allow_drive', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('hardware_output', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('preview_zero_as_clear', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('track_zero_as_clear', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('scan_topic', default_value='/scan'),
        DeclareLaunchArgument('scan_clock', default_value='ros', choices=list(SCAN_CLOCK_MODES)),
        DeclareLaunchArgument('publish_conditioned_scan', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('lidar_only', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('lidar_policy', default_value='guarded', choices=['guarded', 'sac_direct']),
        DeclareLaunchArgument('manual_button', default_value='-1'),
        DeclareLaunchArgument('manual_only', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('manual_max_speed', default_value='1.0'),
        DeclareLaunchArgument('lidar_target_speed', default_value='0.0'),
        DeclareLaunchArgument('lidar_only_preview', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('camera_track', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('camera_track_speed', default_value='1.0'),
        DeclareLaunchArgument('camera_gap_fallback', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('odom_topic', default_value='/vesc/odom'),
        DeclareLaunchArgument('lidar_cmd_topic', default_value='/gap_cmd'),
        DeclareLaunchArgument('camera_input_mode', default_value='stamped', choices=['stamped', 'legacy']),
        DeclareLaunchArgument('require_controller', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('start_camera_adapter', default_value='true', choices=['true', 'false']),
        Node(
            package='f1tenth_section_switch', executable='camera_cmd_adapter',
            name='camera_cmd_adapter', output='screen', parameters=[config, {
                'input_mode': LaunchConfiguration('camera_input_mode'),
                'camera_track': ParameterValue(LaunchConfiguration('camera_track'), value_type=bool),
                'camera_track_speed': ParameterValue(LaunchConfiguration('camera_track_speed'), value_type=float),
            }],
            condition=IfCondition(LaunchConfiguration('start_camera_adapter')),
        ),
        Node(
            package='f1tenth_section_switch', executable='section_switch',
            name='section_switch', output='screen', parameters=[config, {
                'hardware_output': ParameterValue(LaunchConfiguration('hardware_output'), value_type=bool),
                'preview_zero_as_clear': ParameterValue(
                    LaunchConfiguration('preview_zero_as_clear'), value_type=bool,
                ),
                'track_zero_as_clear': ParameterValue(
                    LaunchConfiguration('track_zero_as_clear'), value_type=bool,
                ),
                'output_topic': LaunchConfiguration('output_topic'),
                'allow_drive': ParameterValue(LaunchConfiguration('allow_drive'), value_type=bool),
                'scan_topic': LaunchConfiguration('scan_topic'),
                'scan_clock': LaunchConfiguration('scan_clock'),
                'publish_conditioned_scan': ParameterValue(
                    LaunchConfiguration('publish_conditioned_scan'), value_type=bool,
                ),
                'lidar_only': ParameterValue(LaunchConfiguration('lidar_only'), value_type=bool),
                'lidar_policy': LaunchConfiguration('lidar_policy'),
                'manual_button': ParameterValue(LaunchConfiguration('manual_button'), value_type=int),
                'manual_only': ParameterValue(LaunchConfiguration('manual_only'), value_type=bool),
                'manual_max_speed': ParameterValue(LaunchConfiguration('manual_max_speed'), value_type=float),
                'lidar_target_speed': ParameterValue(LaunchConfiguration('lidar_target_speed'), value_type=float),
                'lidar_only_preview': ParameterValue(LaunchConfiguration('lidar_only_preview'), value_type=bool),
                'camera_track': ParameterValue(LaunchConfiguration('camera_track'), value_type=bool),
                'camera_track_speed': ParameterValue(LaunchConfiguration('camera_track_speed'), value_type=float),
                'camera_gap_fallback': ParameterValue(LaunchConfiguration('camera_gap_fallback'), value_type=bool),
                'odom_topic': LaunchConfiguration('odom_topic'),
                'lidar_cmd_topic': LaunchConfiguration('lidar_cmd_topic'),
                'require_controller': ParameterValue(LaunchConfiguration('require_controller'), value_type=bool),
            }],
        ),
    ])
