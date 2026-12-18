"""Use joystick, /drive, LiDAR or camera references with the current controller."""
import math

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def drive_nodes(context):
    mode = LaunchConfiguration('mode').perform(context)
    manual = mode == 'joystick'
    config = PathJoinSubstitution([FindPackageShare('f1tenth_current_control'), 'config',
                                   'control_recovered_preview.yaml'])
    joystick_max_speed = ParameterValue(LaunchConfiguration('joystick_max_speed'), value_type=float)
    controller_parameters = {
        'reference_topic': '/control/joystick_drive' if manual else '/drive',
        'servo_offset': ParameterValue(LaunchConfiguration('servo_center'), value_type=float),
        'output_enabled': ParameterValue(LaunchConfiguration('output_enabled'), value_type=bool),
        'calibration_confirmed': ParameterValue(LaunchConfiguration('calibration_confirmed'), value_type=bool),
    }
    if manual:
        speed = joystick_max_speed.evaluate(context)
        if not math.isfinite(speed) or speed <= 0:
            raise ValueError('joystick_max_speed must be finite and positive')
        controller_parameters['speed_max'] = speed
        # The recovered 1.0 m/s profile trips at 1.3 m/s.
        controller_parameters['speed_hard_limit'] = max(1.3, speed + 0.3)
    nodes = []
    if mode == 'camera':
        for name in ('lane_speed', 'lane_steering_limit'):
            value = float(LaunchConfiguration(name).perform(context))
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f'camera mode needs the existing vehicle value for {name}')
        nodes.extend([
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(PathJoinSubstitution([
                    FindPackageShare('camera_perception'), 'launch', 'flir_pipeline.launch.py',
                ])),
                launch_arguments={
                    'corner_profile': 'true',
                    'serial': LaunchConfiguration('camera_serial'),
                    'frame_rate': LaunchConfiguration('frame_rate'),
                    'timing_debug': LaunchConfiguration('timing_debug'),
                    'lane_speed': LaunchConfiguration('lane_speed'),
                    'lane_steering_limit': LaunchConfiguration('lane_steering_limit'),
                }.items(),
            ),
            Node(package='f1tenth_decision', executable='decision_node', output='screen',
                 parameters=[{'mode': 'lane'}]),
        ])
    if mode == 'lidar':
        near_speed = float(LaunchConfiguration('lidar_near_speed').perform(context))
        far_speed = float(LaunchConfiguration('lidar_far_speed').perform(context))
        if not 0.0 <= near_speed <= far_speed or not math.isfinite(far_speed):
            raise ValueError('LiDAR speeds must be finite with 0 <= near <= far')
        if far_speed > 1.0:
            raise ValueError('LiDAR far speed exceeds the recovered controller limit of 1.0 m/s')
        controller_parameters.update({
            # Keep headroom between the launch target and the measured-current trip.
            'startup_current': 34.0,
            'running_assist': 20.0,
            'reference_recovery_grace': 0.20,
            'drive_max': 22.0,
            'corner_min': 18.0,
            'motor_current_hard_limit': 38.0,
        })
        nodes.extend([
            Node(package='lidar_ftg', executable='ftg_node', output='screen',
                 parameters=[{'scan_topic': '/scan', 'command_topic': '/gap_cmd',
                              'near_speed': near_speed, 'far_speed': far_speed}]),
            Node(package='f1tenth_decision', executable='decision_node', output='screen',
                 parameters=[{'mode': 'gap'}]),
        ])
    return nodes + [
        Node(package='vesc_ackermann', executable='vesc_to_odom_node', output='screen',
             condition=IfCondition(LaunchConfiguration('start_odom')),
             remappings=[('odom', '/vesc/odom')],
             parameters=[{'speed_to_erpm_gain': 3334.0, 'use_servo_cmd_to_calc_angular_velocity': False}]),
        Node(package='f1tenth_current_control', executable='joy_reference', output='screen',
             condition=IfCondition(LaunchConfiguration('start_joy_reference')),
             parameters=[{'manual': manual, 'max_speed': joystick_max_speed}]),
        Node(package='f1tenth_current_control', executable='current_controller', output='screen',
             parameters=[config, controller_parameters]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='joystick', choices=['joystick', 'command', 'lidar', 'camera']),
        DeclareLaunchArgument('camera_serial', default_value='25320909'),
        DeclareLaunchArgument('frame_rate', default_value=''),
        DeclareLaunchArgument('timing_debug', default_value='false'),
        DeclareLaunchArgument('lane_speed', default_value='0.0'),
        DeclareLaunchArgument('lane_steering_limit', default_value='0.0'),
        DeclareLaunchArgument('joystick_max_speed', default_value='4.0',
                              description='Full-throttle speed and controller limit in joystick mode, in m/s'),
        DeclareLaunchArgument('lidar_near_speed', default_value='0.30',
                              description='Target speed near obstacles in m/s'),
        DeclareLaunchArgument('lidar_far_speed', default_value='0.95',
                              description='Target speed with a clear scan in m/s'),
        DeclareLaunchArgument('servo_center', default_value='0.5304',
                              description='Servo command for straight steering'),
        DeclareLaunchArgument('start_odom', default_value='true'),
        DeclareLaunchArgument('start_joy_reference', default_value='true'),
        DeclareLaunchArgument('output_enabled', default_value='false'),
        DeclareLaunchArgument('calibration_confirmed', default_value='false'),
        OpaqueFunction(function=drive_nodes),
    ])
