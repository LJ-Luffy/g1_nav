"""Run on the G1's onboard computer, where the head D455 USB cable terminates."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


ROOT = Path(__file__).resolve().parents[1]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('jpeg_quality', default_value='70',
                              description='Head camera JPEG quality (1..100)'),
        DeclareLaunchArgument('max_fps', default_value='10',
                              description='Maximum network video frame rate'),
        Node(package='realsense2_camera', executable='realsense2_camera_node',
             name='d455', namespace='g1_onboard_camera', output='screen',
             parameters=[str(ROOT / 'config' / 'd455_camera.yaml')]),
        ExecuteProcess(cmd=['/usr/bin/python3', str(ROOT / 'scripts' / 'head_camera_bridge.py'),
                            'send', '--quality', LaunchConfiguration('jpeg_quality'),
                            '--max-fps', LaunchConfiguration('max_fps')],
                       output='screen'),
    ])
