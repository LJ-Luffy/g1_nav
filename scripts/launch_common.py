"""Launch helpers. Hardware validation runs only during actual launch, not --show-args."""
import json
import os
import subprocess
from pathlib import Path

import yaml
from launch.actions import ExecuteProcess
from launch_ros.actions import Node
from common import config_digest, validate_config


def ready_config(root):
    config_path = root / 'config' / 'hardware.yaml'
    config = yaml.safe_load(config_path.read_text())
    validate_config(config, require_verified=True)
    state = json.loads((root / 'config' / 'generated_state.json').read_text())
    if state['project_root'] != str(root) or state['hardware_sha256'] != config_digest(config_path):
        raise RuntimeError('配置文件尚未生成或已修改，请重新运行 scripts/generate_config.py')
    # 只读检查：不修改网卡，不建立 G1 连接。
    if not (Path('/sys/class/net') / config['network_interface']).is_dir():
        raise RuntimeError('hardware.yaml 中的有线网卡在本机不存在')
    result = subprocess.run(['ip', '-j', '-4', 'address', 'show', 'dev', config['network_interface']],
                            capture_output=True, text=True, check=True, timeout=5)
    addresses = {a['local'] for interface in json.loads(result.stdout) for a in interface.get('addr_info', [])}
    if config['host_ip'] not in addresses:
        raise RuntimeError('host_ip 尚未分配给该网卡。编辑配置文件不会修改电脑网卡 IP，请先完成网络配置')
    return config


def sdk_environment(config):
    prefix = str(Path(config['cyclonedds_prefix']).expanduser().resolve())
    lib = str(Path(prefix) / 'lib')
    existing = os.environ.get('LD_LIBRARY_PATH', '')
    return {'CYCLONEDDS_HOME': prefix, 'LD_LIBRARY_PATH': lib + (':'+existing if existing else '')}


def python_process(root, name, config_file, ros_args=None, env=None):
    return ExecuteProcess(cmd=['/usr/bin/python3', str(root / 'scripts' / name),
        '--config', str(config_file)] + (ros_args or []), output='screen', additional_env=env or {})


def frontend(root, config):
    folder = root / 'config'
    return [
        Node(package='livox_ros_driver2', executable='livox_ros_driver2_node',
             name='livox_lidar_publisher', output='screen', parameters=[{
                 'xfer_format': 1, 'multi_topic': 0, 'data_src': 0, 'publish_freq': 10.0,
                 'output_data_type': 0, 'frame_id': 'livox_frame',
                 'lvx_file_path': '', 'cmdline_input_bd_code': 'livox0000000001',
                 'user_config_path': str(folder / 'MID360_config.json')}]),
        Node(package='fast_lio', executable='fastlio_mapping', name='laserMapping',
             output='screen', parameters=[str(folder / 'fastlio.yaml')]),
        python_process(root, 'odom_adapter.py', folder / 'hardware.yaml'),
        Node(package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
             name='cloud_to_scan', output='screen', remappings=[
                 ('cloud_in', '/cloud_registered_body'), ('scan', '/scan')], parameters=[{
                 'target_frame': 'base_footprint', 'transform_tolerance': 0.10,
                 'min_height': config['obstacle_min_height'], 'max_height': config['obstacle_max_height'],
                 'angle_min': -3.141592653589793, 'angle_max': 3.141592653589793,
                 'angle_increment': 0.008726646259971648, 'scan_time': 0.10,
                 'range_min': config['scan_min_range'], 'range_max': config['scan_max_range'],
                 'use_inf': True}])]


def backend(root, localization):
    filename = 'rtabmap_localization.yaml' if localization else 'rtabmap_mapping.yaml'
    return Node(package='rtabmap_slam', executable='rtabmap', name='rtabmap', namespace='rtabmap',
                output='screen', parameters=[str(root / 'config' / filename)], remappings=[
                    ('odom', '/odom'), ('scan_cloud', '/cloud_registered_body'), ('initialpose', '/initialpose')])


def rviz(root, localization, condition):
    file = 'navigation.rviz' if localization else 'mapping.rviz'
    return Node(package='rviz2', executable='rviz2', name='rviz2',
                arguments=['-d', str(root / 'config' / file)], output='screen', condition=condition)
