"""Standalone, motion-free model check; navigation.launch.py uses the same helper."""
import sys
from pathlib import Path

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
from launch_common import robot_visualization, rviz


def setup(context):
    value = LaunchConfiguration('enable_joint_feedback').perform(context).lower()
    if value not in ('true', 'false'):
        raise ValueError('enable_joint_feedback 只能是 true 或 false')
    hardware = yaml.safe_load((ROOT / 'config' / 'hardware.yaml').read_text())
    profile = LaunchConfiguration('robot_profile').perform(context)
    actions = robot_visualization(ROOT, hardware, profile, value == 'true')
    actions.append(rviz(ROOT, True, IfCondition(LaunchConfiguration('rviz'))))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='false', description='Open RViz'),
        DeclareLaunchArgument('enable_joint_feedback', default_value='false',
                             description='Read-only Unitree rt/lowstate; default is offline static pose'),
        DeclareLaunchArgument('robot_profile', default_value='g1_29dof_rev_1_0',
                             description='Profile key from config/robot_models.yaml'),
        OpaqueFunction(function=setup)])
