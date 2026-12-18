from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from pathlib import Path


def generate_launch_description():
    test_mode = LaunchConfiguration('test_mode')

    road_script = str(
        Path.home() /
        'camera_ws/src/camera_perception/'
        'camera_perception/road_publisher.py'
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'test_mode',
            default_value='true',
            description='true: test video / false: real camera'
        ),

        # 테스트 모드에서 도로 영상 발행
        ExecuteProcess(
            cmd=['python3', road_script],
            output='screen',
            condition=IfCondition(test_mode)
        ),

        # 실차 모드에서 렌즈 왜곡 보정
        Node(
            package='camera_perception',
            executable='undistort_node',
            name='undistort_node',
            output='screen',
            condition=UnlessCondition(test_mode)
        ),

        # BEV 변환
        Node(
            package='camera_perception',
            executable='bev_node',
            name='bev_node',
            output='screen',
            parameters=[{
                'image_topic': '/camera/image_raw'
                if False else '/camera/image_raw'
            }],
            condition=IfCondition(test_mode)
        ),

        Node(
            package='camera_perception',
            executable='bev_node',
            name='bev_node',
            output='screen',
            parameters=[{
                'image_topic': '/camera/image_rect'
            }],
            condition=UnlessCondition(test_mode)
        ),

        # 차선 인지
        Node(
            package='camera_perception',
            executable='lane_detection',
            name='lane_detection',
            output='screen'
        ),
    ])
