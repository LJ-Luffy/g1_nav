import sys
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
from launch_common import ready_config, frontend, backend, rviz


def setup(context):
    config = ready_config(ROOT)
    return frontend(ROOT, config) + [backend(ROOT, False),
        rviz(ROOT, False, IfCondition(LaunchConfiguration('rviz')))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', description='Open RViz'),
        OpaqueFunction(function=setup)])
