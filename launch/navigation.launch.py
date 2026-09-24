import sys
from pathlib import Path

import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
from launch_common import (ready_config, frontend, localization_backend, python_process,
                           robot_visualization, sdk_environment, rviz)


def launch_boolean(context, name):
    value = LaunchConfiguration(name).perform(context).lower()
    if value not in ('true', 'false'):
        raise ValueError(f'{name} 只能是 true 或 false')
    return value == 'true'


def setup(context):
    config = ready_config(ROOT)
    map_dir = ROOT / 'maps' / config['map_name']
    for file in ['map.pcd', 'map.pgm', 'map.yaml']:
        if not (map_dir / file).is_file():
            raise RuntimeError(f'还没有真实地图：{map_dir / file}。先建图并保存，才能启动定位导航')
    enabled = launch_boolean(context, 'enable_motion')
    metrics_enabled = launch_boolean(context, 'enable_metrics')
    model_enabled = launch_boolean(context, 'enable_robot_model')
    feedback_enabled = launch_boolean(context, 'enable_joint_feedback')
    camera_enabled = launch_boolean(context, 'enable_d455_camera')
    remote_camera_enabled = launch_boolean(context, 'enable_remote_d455_camera')
    camera_mount_enabled = launch_boolean(context, 'enable_d455_mount_tf')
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
    if camera_enabled:
        try:
            get_package_prefix('realsense2_camera')
        except PackageNotFoundError as exc:
            raise RuntimeError('本机未安装 realsense2_camera；请安装 ROS 2 Humble 对应二进制包，'
                               '或让外部节点发布 /head_camera/d455/color/image_raw') from exc
        nav_nodes.append(Node(
            package='realsense2_camera', executable='realsense2_camera_node',
            name='d455', namespace='head_camera', output='screen',
            parameters=[str(ROOT / 'config' / 'd455_camera.yaml')]))
    elif remote_camera_enabled:
        nav_nodes.append(ExecuteProcess(cmd=[
            '/usr/bin/python3', str(ROOT / 'scripts' / 'head_camera_bridge.py'), 'receive'],
            output='screen'))
    if camera_mount_enabled:
        if not model_enabled:
            raise RuntimeError('enable_d455_mount_tf 需要 enable_robot_model:=true 以提供 head_link TF')
        mount = yaml.safe_load((ROOT / 'config' / 'd455_mount.yaml').read_text())
        xyz = [str(value) for value in mount['translation_m']]
        rpy = [str(value * 3.141592653589793 / 180.0) for value in mount['rotation_rpy_deg']]
        nav_nodes.append(Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='head_to_d455', output='screen', arguments=[
                '--x', xyz[0], '--y', xyz[1], '--z', xyz[2],
                '--roll', rpy[0], '--pitch', rpy[1], '--yaw', rpy[2],
                '--frame-id', mount['parent_frame'], '--child-frame-id', mount['child_frame']]))
    nav_nodes.append(rviz(ROOT, True, IfCondition(LaunchConfiguration('rviz'))))
    return frontend(ROOT, config) + [localization_backend(ROOT)] + nav_nodes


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
        DeclareLaunchArgument('enable_d455_camera', default_value='false',
                             description='Start a locally USB-connected D455 RGB publisher'),
        DeclareLaunchArgument('enable_remote_d455_camera', default_value='true',
                             description='Receive onboard D455 JPEG stream and publish RViz image topics'),
        DeclareLaunchArgument('enable_d455_mount_tf', default_value='false',
                             description='Attach D455 frame using config/d455_mount.yaml; calibrate first'),
        DeclareLaunchArgument('robot_profile', default_value='g1_29dof_rev_1_0',
                             description='Profile key from config/robot_models.yaml (H2 interface reserved)'),
        OpaqueFunction(function=setup)])
