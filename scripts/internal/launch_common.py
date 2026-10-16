"""Launch helpers. Hardware validation runs only during actual launch, not --show-args."""
import json
import hashlib
import os
import subprocess
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch.actions import ExecuteProcess, LogInfo, SetEnvironmentVariable, UnsetEnvironmentVariable
from launch_ros.actions import Node
from common import (config_digest, validate_config, sensor_in_base, dds_settings,
                    dds_rmw, require_dds, DDS_PROFILE_VARIABLES)
from unitree_joint_state_bridge import load_profile


def ready_config(root):
    config_path = root / 'config' / 'hardware.yaml'
    config = yaml.safe_load(config_path.read_text())
    validate_config(config, require_verified=True)
    require_dds(dds_settings(config)['navigation'])
    state = json.loads((root / 'config' / 'generated' / 'generated_state.json').read_text())
    if state['project_root'] != str(root) or state['hardware_sha256'] != config_digest(config_path):
        raise RuntimeError('配置文件尚未生成或已修改，请运行 bash scripts/start.sh config')
    # 只读检查：不修改网卡，不建立 G1 连接。
    if not (Path('/sys/class/net') / config['network_interface']).is_dir():
        raise RuntimeError('hardware.yaml 中的有线网卡在本机不存在')
    result = subprocess.run(['ip', '-j', '-4', 'address', 'show', 'dev', config['network_interface']],
                            capture_output=True, text=True, check=True, timeout=5)
    addresses = {a['local'] for interface in json.loads(result.stdout) for a in interface.get('addr_info', [])}
    if config['host_ip'] not in addresses:
        raise RuntimeError('host_ip 尚未分配给该网卡。编辑配置文件不会修改电脑网卡 IP，请先完成网络配置')
    return config


def dds_launch_actions(config):
    choices = dds_settings(config)
    return [*[UnsetEnvironmentVariable(key) for key in DDS_PROFILE_VARIABLES],
            SetEnvironmentVariable('RMW_IMPLEMENTATION', dds_rmw(choices['navigation'])),
            SetEnvironmentVariable('ROS_DOMAIN_ID', str(config['ros_domain_id'])),
            LogInfo(msg=f'DDS：建图/导航={choices["navigation"]}，相机传输={choices["camera"]}')]


def sdk_environment(config):
    prefix = str(Path(config['cyclonedds_prefix']).expanduser().resolve())
    lib = str(Path(prefix) / 'lib')
    existing = os.environ.get('LD_LIBRARY_PATH', '')
    return {'CYCLONEDDS_HOME': prefix, 'LD_LIBRARY_PATH': lib + (':'+existing if existing else '')}


def python_process(root, name, config_file, ros_args=None, env=None):
    return ExecuteProcess(cmd=['/usr/bin/python3', str(root / 'scripts' / 'internal' / name),
        '--config', str(config_file)] + (ros_args or []), output='screen', additional_env=env or {})


def robot_visualization(root, hardware, profile_name, connect_feedback):
    """Create the model, root TF and read-only joint feedback nodes."""
    model_config = root / 'config' / 'robot_models.yaml'
    profile = load_profile(model_config, profile_name)
    share = Path(get_package_share_directory(profile['description_package']))
    urdf_path = share / profile['urdf_relative_path']
    raw_urdf = urdf_path.read_bytes()
    if hashlib.sha256(raw_urdf).hexdigest() != profile['upstream_urdf_sha256']:
        raise RuntimeError(f'官方模型校验失败：{urdf_path}')
    # Keep the vendored upstream URDF byte-for-byte unchanged. Only make its relative
    # mesh paths resolvable by resource_retriever in the in-memory robot_description.
    robot_description = raw_urdf.decode().replace(
        'filename="meshes/', f'filename="package://{profile["description_package"]}/meshes/')
    xyz = [str(value) for value in profile['base_to_root_xyz']]
    rpy = [str(value * 3.141592653589793 / 180.0) for value in profile['base_to_root_rpy_deg']]
    bridge = ExecuteProcess(cmd=[
        '/usr/bin/python3', str(root / 'scripts' / 'internal' / 'unitree_joint_state_bridge.py'),
        '--hardware-config', str(root / 'config' / 'hardware.yaml'),
        '--model-config', str(model_config), '--profile', profile_name,
        '--connect-dds', 'true' if connect_feedback else 'false'],
        output='screen', additional_env=sdk_environment(hardware) if connect_feedback else {})
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='robot_state_publisher', output='screen', parameters=[{
                 'robot_description': robot_description,
                 'publish_frequency': float(profile['publish_rate_hz']),
                 'use_sim_time': False}]),
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='base_link_to_robot_root', output='screen', arguments=[
                 '--x', xyz[0], '--y', xyz[1], '--z', xyz[2],
                 '--roll', rpy[0], '--pitch', rpy[1], '--yaw', rpy[2],
                 '--frame-id', profile['base_frame'], '--child-frame-id', profile['root_frame']]),
        bridge]


def frontend(root, config, navigation=False):
    folder = root / 'config'
    generated = folder / 'generated'
    sensor_rotation, sensor_translation = sensor_in_base(config)
    return [
        Node(package='livox_ros_driver2', executable='livox_ros_driver2_node',
             name='livox_lidar_publisher', output='screen', parameters=[{
                 'xfer_format': 1, 'multi_topic': 0, 'data_src': 0, 'publish_freq': 10.0,
                 'output_data_type': 0, 'frame_id': 'livox_frame',
                 'lvx_file_path': '', 'cmdline_input_bd_code': 'livox0000000001',
                 'user_config_path': str(generated / 'MID360_config.json')}]),
        Node(package='fast_lio', executable='fastlio_mapping', name='laserMapping',
             output='screen', parameters=[str(generated / 'fastlio.yaml')]),
        python_process(root, 'odom_adapter.py', folder / 'hardware.yaml'),
        Node(package='g1_navigation', executable='livox_cloud_converter',
             name='livox_cloud_converter', output='screen', parameters=[{
                 'min_range': config['scan_min_range'],
                 'max_range': config['scan_max_range'],
                 'navigation_filter': navigation,
                 'obstacle_min_height': config['obstacle_min_height'],
                 'obstacle_max_height': config['obstacle_max_height'],
                 'sensor_in_base_translation': sensor_translation.tolist(),
                 'sensor_in_base_rotation': sensor_rotation.reshape(-1).tolist(),
                 'max_navigation_cloud_age': float(config['sensor_timeout']),
                 'self_filter_footprint': [float(value) for point in config['footprint'] for value in point]}])]


def mapping_backend(root):
    return Node(package='rtabmap_slam', executable='rtabmap', name='rtabmap', namespace='rtabmap',
                output='screen', parameters=[str(root / 'config' / 'generated' / 'rtabmap_mapping.yaml')], remappings=[
                    ('odom', '/odom'), ('scan_cloud', '/cloud_registered_body'), ('initialpose', '/initialpose')])


def localization_backend(root):
    return Node(package='g1_navigation', executable='gicp_localizer', name='gicp_localizer',
                output='screen', parameters=[str(root / 'config' / 'generated' / 'gicp_localization.yaml')])


def rviz(root, localization, condition, *, env=None, remappings=None):
    file = 'navigation.rviz' if localization else 'mapping.rviz'
    return Node(package='rviz2', executable='rviz2', name='rviz2',
                arguments=['-d', str(root / 'config' / 'rviz' / file)], output='screen',
                condition=condition, env=env, remappings=remappings or [])
