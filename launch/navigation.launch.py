import sys
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
from launch_common import (ready_config, frontend, backend, python_process,
                           robot_visualization, sdk_environment, rviz)


def launch_boolean(context, name):
    value = LaunchConfiguration(name).perform(context).lower()
    if value not in ('true', 'false'):
        raise ValueError(f'{name} 只能是 true 或 false')
    return value == 'true'


def setup(context):
    config = ready_config(ROOT)
    map_dir = ROOT / 'maps' / config['map_name']
    for file in ['map.db', 'map.yaml']:
        if not (map_dir / file).is_file():
            raise RuntimeError(f'还没有真实地图：{map_dir / file}。先建图并保存，才能启动定位导航')
    enabled = launch_boolean(context, 'enable_motion')
    metrics_enabled = launch_boolean(context, 'enable_metrics')
    model_enabled = launch_boolean(context, 'enable_robot_model')
    feedback_enabled = launch_boolean(context, 'enable_joint_feedback')
    robot_profile = LaunchConfiguration('robot_profile').perform(context)
    if enabled and not (Path(config['cyclonedds_prefix']).expanduser() / 'lib' / 'libddsc.so').exists():
        raise RuntimeError('找不到配置指定的原生 Cyclone DDS 库')
    params = str(ROOT / 'config' / 'nav2.yaml')
    nav_nodes = [
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             parameters=[params], output='screen'),
        Node(package='nav2_controller', executable='controller_server', name='controller_server',
             parameters=[params], remappings=[('cmd_vel', '/cmd_vel_nav')], output='screen'),
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             parameters=[params], output='screen'),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
             parameters=[params], output='screen'),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother', name='velocity_smoother',
             parameters=[params], remappings=[('cmd_vel', '/cmd_vel_nav'), ('cmd_vel_smoothed', '/cmd_vel')],
             output='screen'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_navigation',
             parameters=[{'use_sim_time': False, 'autostart': True, 'node_names': [
                 'map_server', 'controller_server', 'planner_server', 'bt_navigator', 'velocity_smoother']}],
             output='screen'),
        python_process(ROOT, 'g1_cmd_bridge.py', ROOT / 'config' / 'hardware.yaml',
            ['--ros-args', '-p', 'dry_run:='+('false' if enabled else 'true')],
            sdk_environment(config) if enabled else {})]
    if metrics_enabled:
        nav_nodes.append(python_process(
            ROOT, 'navigation_metrics.py', ROOT / 'config' / 'navigation_metrics.yaml'))
    if model_enabled:
        nav_nodes.extend(robot_visualization(ROOT, config, robot_profile, feedback_enabled))
    nav_nodes.append(rviz(ROOT, True, IfCondition(LaunchConfiguration('rviz'))))
    return frontend(ROOT, config) + [backend(ROOT, True)] + nav_nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', description='Open RViz'),
        DeclareLaunchArgument('enable_motion', default_value='false',
                             description='Connect to G1 velocity API; default false creates no G1 connection'),
        DeclareLaunchArgument('enable_metrics', default_value='true',
                             description='Collect navigation results and write CSV/JSON metrics'),
        DeclareLaunchArgument('enable_robot_model', default_value='true',
                             description='Publish the official robot model and show it in RViz'),
        DeclareLaunchArgument('enable_joint_feedback', default_value='true',
                             description='Read-only Unitree rt/lowstate; false keeps a static zero pose'),
        DeclareLaunchArgument('robot_profile', default_value='g1_29dof_rev_1_0',
                             description='Profile key from config/robot_models.yaml (H2 interface reserved)'),
        OpaqueFunction(function=setup)])
