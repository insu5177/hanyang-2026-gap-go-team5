"""Run the team planners and the section selector through one output path."""

import math

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from f1tenth_section_switch.ros_topics import (
    BEV_IMAGE, CONDITIONED_SCAN, DRIVE, ESTOP, GUARDED_ESTOP, GUARDED_REFERENCE, PREVIEW, YELLOW_BEV_IMAGE,
)
from f1tenth_section_switch.scan_clock import SCAN_CLOCK_MODES


def bringup(context):
    output = LaunchConfiguration('output_topic').perform(context)
    allow_drive = LaunchConfiguration('allow_drive').perform(context)
    if output == DRIVE and allow_drive != 'true':
        raise ValueError('Explicit allow_drive:=true required for /drive')
    controller = LaunchConfiguration('start_current_controller').perform(context) == 'true'
    if output == DRIVE and not controller:
        raise ValueError('/drive bench interlock requires start_current_controller:=true')

    camera_source = LaunchConfiguration('camera_source').perform(context)
    lidar_only = LaunchConfiguration('lidar_only').perform(context) == 'true'
    lidar_only_preview = LaunchConfiguration('lidar_only_preview').perform(context) == 'true'
    if lidar_only_preview and (output != PREVIEW or camera_source != 'external'):
        raise ValueError('LiDAR-only profile requires preview output and camera_source:=external')
    if lidar_only and camera_source != 'external':
        raise ValueError('lidar_only:=true requires camera_source:=external')
    camera_input_mode = LaunchConfiguration('camera_input_mode').perform(context)
    course = LaunchConfiguration('track_profile').perform(context) == 'course'
    yellow_only = LaunchConfiguration('yellow_only').perform(context) == 'true'
    yellow_recovery = LaunchConfiguration('yellow_recovery').perform(context) == 'true'
    corner_profile = LaunchConfiguration('corner_profile').perform(context) == 'true'
    fuse_rectification = LaunchConfiguration('fuse_rectification').perform(context) == 'true'
    if yellow_recovery and camera_source == 'external':
        raise ValueError('yellow_recovery requires a local camera pipeline')
    if course:
        if camera_source == 'external':
            raise ValueError('The course profile requires a local BEV or FLIR yellow filter')
        yellow_only = True
    if camera_source == 'external' and yellow_only:
        raise ValueError('Use camera_source:=bev or flir to insert the yellow filter')
    if camera_source != 'external' and camera_input_mode != 'stamped':
        raise ValueError('The local camera pipelines always require stamped frames')

    model = LaunchConfiguration('sac_model').perform(context)
    drive_profile = LaunchConfiguration('drive_profile').perform(context)
    joystick_profile = drive_profile == 'joystick'
    camera_track = drive_profile == 'camera_track'
    track_speed = float(LaunchConfiguration('camera_track_speed').perform(context))
    if camera_track and (lidar_only or lidar_only_preview or camera_input_mode != 'stamped'
                         or not .5 <= track_speed <= 5.0):
        raise ValueError('camera_track requires stamped camera input and a speed between 0.5 and 2.0 m/s')
    lidar_policy = LaunchConfiguration('lidar_policy').perform(context)
    direct_policy = lidar_policy == 'sac_direct'
    manual_only = LaunchConfiguration('manual_only').perform(context) == 'true'
    if manual_only and not direct_policy:
        raise ValueError('manual_only requires lidar_policy:=sac_direct')
    manual_max_speed = float(LaunchConfiguration('manual_max_speed').perform(context))
    if not .60 <= manual_max_speed <= 4.0:
        raise ValueError('manual_max_speed must be between 0.60 and 2.0 m/s')
    if direct_policy and (not joystick_profile or int(LaunchConfiguration('manual_button').perform(context)) < 0):
        raise ValueError('sac_direct requires drive_profile:=joystick and an enabled manual_button')
    if joystick_profile and (not lidar_only or model == 'off'):
        raise ValueError('drive_profile:=joystick requires lidar_only:=true and a SAC model')
    requested_speed = LaunchConfiguration('lidar_target_speed').perform(context)
    if requested_speed and (not lidar_only or model == 'off'):
        raise ValueError('lidar_target_speed requires lidar_only:=true and a SAC model')
    # The recorded forward 14–16 A samples had a tenth percentile of 0.91 m/s.
    lidar_speed_max = float(requested_speed) if requested_speed else 1.0
    if not math.isfinite(lidar_speed_max) or not 1.0 <= lidar_speed_max <= 4.0:
        raise ValueError('lidar_target_speed must be between 1.0 and 4.0 m/s')
    if direct_policy and lidar_speed_max > 1.0:
        raise ValueError('sac_direct requires a speed cap of at most 1.0 m/s')
    if not joystick_profile and lidar_speed_max > 1.0:
        raise ValueError('lidar_target_speed above 1.0 m/s requires drive_profile:=joystick')
    lidar_speed_override = joystick_profile or bool(requested_speed)
    hardware = LaunchConfiguration('hardware_output').perform(context) == 'true'
    zero_as_clear = LaunchConfiguration('preview_zero_as_clear').perform(context) == 'true'
    guarded_lidar = lidar_only and not direct_policy
    if zero_as_clear and (hardware or not ((guarded_lidar and output == DRIVE) or camera_track)):
        raise ValueError('preview_zero_as_clear requires a guarded LiDAR or camera track launch with hardware output off')
    track_zero_as_clear = LaunchConfiguration('track_zero_as_clear').perform(context) == 'true'
    if track_zero_as_clear and (not hardware or output != DRIVE or not (guarded_lidar or camera_track)):
        raise ValueError('track_zero_as_clear requires guarded LiDAR or camera track hardware output')
    if hardware and (output != DRIVE or not controller or allow_drive != 'true'):
        raise ValueError('Hardware requires the guarded controller and explicit drive opt-in')
    config = LaunchConfiguration('config').perform(context)
    if not config:
        config = PathJoinSubstitution([
            FindPackageShare('f1tenth_section_switch'), 'config',
            'switch_track.yaml' if zero_as_clear or track_zero_as_clear else 'switch.yaml',
        ]).perform(context)
    actions = [LogInfo(msg=[
        f'Profile {drive_profile}, LiDAR policy {lidar_policy}, ',
        f'zero as clear {zero_as_clear or track_zero_as_clear}, switch config {config}',
    ])]
    if camera_source == 'flir':
        camera = FindPackageShare('camera_perception')
        name = LaunchConfiguration('camera_name').perform(context)
        if LaunchConfiguration('start_flir_driver').perform(context) == 'true':
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(PathJoinSubstitution([
                    camera, 'launch', 'flir_calibrated.launch.py',
                ])),
                launch_arguments={
                    'camera_name': name,
                    'camera_type': LaunchConfiguration('camera_type'),
                    'serial': LaunchConfiguration('serial'),
                    'camera_info_url': LaunchConfiguration('camera_info_url'),
                    'frame_rate': LaunchConfiguration('camera_frame_rate'),
                }.items(),
            ))
        actions.extend([
            Node(
                package='camera_perception', executable='bev_node', output='screen',
                parameters=[{'image_topic': f'/{name}/image_raw',
                             'camera_info_topic': f'/{name}/camera_info', 'show_debug': False,
                             'corner_profile': corner_profile, 'fuse_rectification': fuse_rectification,
                             'timing_debug': True}],
            ),
        ])
    if camera_source in ('bev', 'flir'):
        lane_remaps = []
        if yellow_only:
            actions.append(Node(
                package='f1tenth_section_switch', executable='yellow_lane_filter', output='screen',
                parameters=[{'preserve_dim': yellow_recovery}],
            ))
            lane_remaps.append((BEV_IMAGE, YELLOW_BEV_IMAGE))
        actions.extend([
            Node(
                package='f1tenth_section_switch', executable='stamped_lane_detector', output='screen',
                parameters=[config, {
                    'show_debug': False,
                    'timing_debug': True,
                    'yellow_recovery': yellow_recovery,
                    'corner_profile': corner_profile,
                    'expected_bev_topic': YELLOW_BEV_IMAGE if yellow_only else BEV_IMAGE,
                }], remappings=lane_remaps,
            ),
        ])

    scan = LaunchConfiguration('scan_topic')
    odom = LaunchConfiguration('odom_topic')
    start_gap = LaunchConfiguration('start_gap').perform(context)
    if model != 'off':
        hybrid_parameters = {'model': model, 'odom_topic': odom}
        if camera_track:
            hybrid_parameters['speed_limit'] = track_speed
        if direct_policy:
            hybrid_parameters['direct_policy'] = True
        if lidar_only and not joystick_profile:
            hybrid_parameters['emergency_front_m'] = 0.30
        if lidar_speed_override:
            hybrid_parameters['speed_limit'] = lidar_speed_max
        actions.append(Node(package='f1tenth_section_switch', executable='sac_hybrid',
                            parameters=[hybrid_parameters] if direct_policy else [config, hybrid_parameters],
                            output='screen'))
    if start_gap == 'true':
        actions.append(Node(
            package='gap_follow', executable='reactive_node.py', output='screen',
            remappings=[('/scan', CONDITIONED_SCAN)], parameters=[config, {'guarded_scan': True}],
        ))
    if controller:
        controller_overrides = {
            'reference_topic': GUARDED_REFERENCE if output == DRIVE else PREVIEW, 'odom_topic': odom,
            'estop_topic': GUARDED_ESTOP if output == DRIVE else ESTOP,
            'enable_topic': '/control/enable', 'output_enabled': hardware,
        }
        if lidar_speed_override:
            controller_overrides['speed_max'] = lidar_speed_max
        if joystick_profile or camera_track:
            controller_overrides.update(
                startup_current=32.0, running_assist=14.0,
                drive_max=24.0, corner_min=14.0, motor_current_hard_limit=38.0,
            )
            controller_overrides['startup_release_on_motion'] = True
        if (lidar_only and not manual_only) or camera_track:
            controller_overrides.update(
                startup_first_current=15.0 if joystick_profile or camera_track else 0.0,
                startup_full_speed=0.0, startup_release_on_motion=True,
            )
            if not joystick_profile and not camera_track:
                controller_overrides.update(
                    drive_max=30.0, startup_current=32.0, running_assist=6.4,
                    corner_min=10.0, motor_current_hard_limit=40.0,
                )
        if camera_track:
            controller_overrides['speed_max'] = track_speed
        if manual_only:
            controller_overrides.update(speed_max=manual_max_speed, servo_offset=.4554)
        actions.append(Node(
            package='f1tenth_current_control', executable='current_controller',
            name='current_controller', output='screen',
            parameters=[LaunchConfiguration('controller_config'), controller_overrides],
        ))
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('f1tenth_section_switch'), 'launch', 'section_switch.launch.py',
        ])),
        launch_arguments={
            'config': config, 'output_topic': output,
            'camera_track': str(camera_track).lower(), 'camera_track_speed': str(track_speed),
            'camera_gap_fallback': str(camera_track and model != 'off' and start_gap == 'true').lower(),
            'allow_drive': allow_drive, 'scan_topic': scan, 'odom_topic': odom,
            'scan_clock': LaunchConfiguration('scan_clock'), 'publish_conditioned_scan': 'true' if model != 'off' else start_gap,
            'hardware_output': 'true' if hardware else 'false',
            'preview_zero_as_clear': 'true' if zero_as_clear else 'false',
            'track_zero_as_clear': 'true' if track_zero_as_clear else 'false',
            'lidar_only': LaunchConfiguration('lidar_only'),
            'lidar_policy': lidar_policy,
            'manual_button': LaunchConfiguration('manual_button'),
            'manual_only': LaunchConfiguration('manual_only'),
            'manual_max_speed': str(manual_max_speed),
            'lidar_target_speed': str(lidar_speed_max) if lidar_speed_override else '0.0',
            'lidar_only_preview': LaunchConfiguration('lidar_only_preview'),
            'lidar_cmd_topic': '/switch/hybrid_cmd' if model != 'off' else '/gap_cmd', 'camera_input_mode': camera_input_mode,
            'require_controller': 'true' if controller else 'false',
            'start_camera_adapter': 'false' if lidar_only or lidar_only_preview else 'true',
        }.items(),
    ))
    return actions


def generate_launch_description():
    controller = FindPackageShare('f1tenth_current_control')
    camera = FindPackageShare('camera_perception')
    bool_choices = ['true', 'false']
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value='',
                              description='Switch YAML. Uses switch_track.yaml in zero-as-clear track modes.'),
        DeclareLaunchArgument('output_topic', default_value=PREVIEW, choices=[PREVIEW, DRIVE]),
        DeclareLaunchArgument('allow_drive', default_value='false', choices=bool_choices),
        DeclareLaunchArgument('sac_model', default_value='off', choices=['off', 'robust', 'stage11', 'manual10']),
        DeclareLaunchArgument('drive_profile', default_value='default',
                              choices=['default', 'joystick', 'camera_track']),
        DeclareLaunchArgument('camera_track_speed', default_value='1.0'),
        DeclareLaunchArgument('lidar_policy', default_value='guarded', choices=['guarded', 'sac_direct']),
        DeclareLaunchArgument('manual_button', default_value='-1'),
        DeclareLaunchArgument('manual_only', default_value='false', choices=bool_choices),
        DeclareLaunchArgument('manual_max_speed', default_value='1.0'),
        DeclareLaunchArgument('lidar_target_speed', default_value=''),
        DeclareLaunchArgument('hardware_output', default_value='false', choices=bool_choices),
        DeclareLaunchArgument('preview_zero_as_clear', default_value='false', choices=bool_choices),
        DeclareLaunchArgument('track_zero_as_clear', default_value='false', choices=bool_choices),
        DeclareLaunchArgument('scan_topic', default_value='/scan'),
        DeclareLaunchArgument('scan_clock', default_value='ros', choices=list(SCAN_CLOCK_MODES)),
        DeclareLaunchArgument('lidar_only', default_value='false', choices=bool_choices),
        DeclareLaunchArgument('lidar_only_preview', default_value='false', choices=bool_choices),
        DeclareLaunchArgument('odom_topic', default_value='/vesc/odom'),
        DeclareLaunchArgument('start_gap', default_value='true', choices=bool_choices),
        DeclareLaunchArgument('start_flir_driver', default_value='true', choices=bool_choices,
                              description='Start the FLIR driver when camera_source is flir'),
        DeclareLaunchArgument('camera_frame_rate', default_value='15.0'),
        DeclareLaunchArgument('start_current_controller', default_value='false', choices=bool_choices),
        DeclareLaunchArgument('controller_config', default_value=PathJoinSubstitution([
            controller, 'config', 'control.yaml',
        ])),
        DeclareLaunchArgument(
            'camera_source', default_value='external', choices=['external', 'bev', 'flir'],
            description='Use an external frame contract, an external BEV, or the FLIR pipeline.',
        ),
        DeclareLaunchArgument('camera_input_mode', default_value='stamped', choices=['stamped', 'legacy']),
        DeclareLaunchArgument('track_profile', default_value='generic', choices=['generic', 'course']),
        DeclareLaunchArgument('yellow_recovery', default_value='false', choices=bool_choices),
        DeclareLaunchArgument('corner_profile', default_value='false', choices=bool_choices),
        DeclareLaunchArgument('fuse_rectification', default_value='false', choices=bool_choices),
        DeclareLaunchArgument('yellow_only', default_value='false', choices=bool_choices),
        DeclareLaunchArgument('camera_name', default_value='flir_camera'),
        DeclareLaunchArgument('camera_type', default_value='blackfly_s'),
        DeclareLaunchArgument('serial', default_value='25320909'),
        DeclareLaunchArgument('camera_info_url', default_value=[
            'file://', PathJoinSubstitution([camera, 'config', 'flir_camera.yaml']),
        ]),
        OpaqueFunction(function=bringup),
    ])
