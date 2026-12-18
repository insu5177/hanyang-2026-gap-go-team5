from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    camera_share = FindPackageShare('camera_perception')
    camera_name = LaunchConfiguration('camera_name')
    rectified_topic = ['/', camera_name, '/image_rect_color']
    rectify_in_bev = LaunchConfiguration('rectify_in_bev')
    direct_raw = LaunchConfiguration('direct_raw')
    enable_yolo = LaunchConfiguration('enable_yolo')
    bev_input = PythonExpression([
        "'/' + '", camera_name, "' + ('/image_raw' if '", direct_raw,
        "' == 'true' else ('/image_color' if '", rectify_in_bev,
        "' == 'true' else '/image_rect_color'))",
    ])
    bev_info = PythonExpression([
        "'/' + '", camera_name, "' + '/camera_info' if ('", direct_raw,
        "' == 'true' or '", rectify_in_bev, "' == 'true') else ''",
    ])
    corner_profile = ParameterValue(LaunchConfiguration('corner_profile'), value_type=bool)
    timing_debug = ParameterValue(LaunchConfiguration('timing_debug'), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument('camera_name', default_value='flir_camera'),
        DeclareLaunchArgument('camera_type', default_value='blackfly_s'),
        DeclareLaunchArgument('frame_rate', default_value=''),
        DeclareLaunchArgument('serial', default_value='25320909'),
        DeclareLaunchArgument(
            'camera_info_url',
            default_value=[
                'file://',
                PathJoinSubstitution([camera_share, 'config', 'flir_camera.yaml']),
            ],
        ),
        DeclareLaunchArgument('corner_profile', default_value='false'),
        DeclareLaunchArgument('timing_debug', default_value='false'),
        DeclareLaunchArgument('direct_raw', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('rectify_in_bev', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('lane_speed', default_value='0.0'),
        DeclareLaunchArgument('lane_steering_limit', default_value='0.0'),
        DeclareLaunchArgument('enable_yolo', default_value='false'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([camera_share, 'launch', 'flir_calibrated.launch.py'])
            ),
            launch_arguments={
                'camera_name': camera_name,
                'camera_type': LaunchConfiguration('camera_type'),
                'frame_rate': LaunchConfiguration('frame_rate'),
                'serial': LaunchConfiguration('serial'),
                'camera_info_url': LaunchConfiguration('camera_info_url'),
            }.items(),
        ),
        Node(
            package='image_proc',
            executable='debayer_node',
            condition=IfCondition(PythonExpression([
                "'", direct_raw, "' != 'true' or '", enable_yolo, "' == 'true'",
            ])),
            namespace=camera_name,
            output='screen',
        ),
        Node(
            package='image_proc',
            executable='rectify_node',
            condition=IfCondition(PythonExpression([
                "('", direct_raw, "' != 'true' and '", rectify_in_bev,
                "' != 'true') or '", enable_yolo, "' == 'true'",
            ])),
            namespace=camera_name,
            remappings=[('image', 'image_color'), ('image_rect', 'image_rect_color')],
            output='screen',
        ),
        Node(
            package='camera_perception',
            executable='bev_node',
            parameters=[{
                'image_topic': ParameterValue(bev_input, value_type=str),
                'camera_info_topic': ParameterValue(bev_info, value_type=str),
                'show_debug': False,
                'corner_profile': corner_profile,
                'timing_debug': timing_debug,
            }],
            output='screen',
        ),
        Node(
            package='camera_perception',
            executable='lane_detection',
            parameters=[{
                'show_debug': False, 'corner_profile': corner_profile,
                'timing_debug': timing_debug,
                'lane_speed': ParameterValue(LaunchConfiguration('lane_speed'), value_type=float),
                'lane_steering_limit': ParameterValue(
                    LaunchConfiguration('lane_steering_limit'), value_type=float),
            }],
            output='screen',
        ),
        Node(
            package='camera_perception', executable='lane_following', output='screen',
            parameters=[{'corner_profile': corner_profile}],
        ),
        Node(
            package='camera_perception',
            executable='yolo_detection',
            parameters=[{'show_debug': False}],
            remappings=[('/camera/image_raw', rectified_topic)],
            condition=IfCondition(LaunchConfiguration('enable_yolo')),
            output='screen',
        ),
    ])
