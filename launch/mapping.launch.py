import sys
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts' / 'internal'))
from launch_common import ready_config, frontend, mapping_backend, robot_visualization, rviz, dds_launch_actions


def launch_boolean(context, name):
    value = LaunchConfiguration(name).perform(context).lower()
    if value not in ('true', 'false'):
        raise ValueError(f'{name} 只能是 true 或 false')
    return value == 'true'


def setup(context):
    config = ready_config(ROOT)
    actions = frontend(ROOT, config) + [mapping_backend(ROOT)]
    if launch_boolean(context, 'enable_robot_model'):
        feedback = launch_boolean(context, 'enable_joint_feedback')
        profile = LaunchConfiguration('robot_profile').perform(context)
        actions.extend(robot_visualization(ROOT, config, profile, feedback))
    actions.append(rviz(ROOT, False, IfCondition(LaunchConfiguration('rviz'))))
    return dds_launch_actions(config) + actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', description='Open RViz'),
        DeclareLaunchArgument('enable_robot_model', default_value='true',
                              description='Show the official G1 model while mapping'),
        DeclareLaunchArgument('enable_joint_feedback', default_value='true',
                              description='Use read-only G1 joint feedback for the RViz model'),
        DeclareLaunchArgument('robot_profile', default_value='g1_29dof_rev_1_0',
                              description='Profile key from config/robot_models.yaml'),
        OpaqueFunction(function=setup)])
