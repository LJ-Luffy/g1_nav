"""建图与导航共用启动组件；实际启动时检查硬件，--show-args仅显示参数。"""
import json
import hashlib
import math
import os
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory
from launch.actions import ExecuteProcess, LogInfo, SetEnvironmentVariable, UnsetEnvironmentVariable
from launch_ros.actions import Node
from g1_nav.configuration.common import (config_digest, validate_config, sensor_in_base, dds_settings,
                    dds_environment, require_dds, DDS_PROFILE_VARIABLES, saved_map_resolution)
from g1_nav.robot.unitree_joint_state_bridge import load_profile
from g1_nav.configuration.common import rotation_from_rpy
from g1_nav.localization.mount_geometry import neutral_sensor_transform


def ready_config(root):
    config_path = root / 'config' / 'hardware.yaml'
    config = yaml.safe_load(config_path.read_text())
    validate_config(config, require_verified=True)
    require_dds(dds_settings(config)['navigation'])
    generated = root / 'config' / 'generated'
    try:
        state = json.loads((generated / 'generated_state.json').read_text())
        outputs = {'fastlio.yaml', 'MID360_config.json', 'rtabmap_mapping.yaml',
                   'gicp_localization.yaml', 'nav2.yaml'}
        valid = (state['version'] == 2 and state['project_root'] == str(root) and
                 state['hardware_sha256'] == config_digest(config_path) and
                 math.isclose(state['map_resolution'], saved_map_resolution(root, config),
                              rel_tol=1e-7, abs_tol=1e-9) and
                 bool(state['inputs_sha256']) and
                 all(config_digest(path) == value for path, value in state['inputs_sha256'].items()) and
                 set(state['outputs_sha256']) == outputs and
                 all(config_digest(generated / name) == value
                     for name, value in state['outputs_sha256'].items()))
    except (OSError, ValueError, KeyError, TypeError, AttributeError):
        valid = False
    if not valid:
        raise RuntimeError('运行配置缺失、已修改或与地图分辨率不一致，请运行 bash scripts/start.sh config')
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
    environment = dds_environment(choices['navigation'], base={},
                                 domain=config['ros_domain_id'], local_only=False)
    return [*[UnsetEnvironmentVariable(key) for key in DDS_PROFILE_VARIABLES],
            *[SetEnvironmentVariable(key, value) for key, value in environment.items()],
            LogInfo(msg=f'DDS：建图/导航={choices["navigation"]}，相机传输={choices["camera"]}')]


def sdk_environment(config):
    prefix = str(Path(config['cyclonedds_prefix']).expanduser().resolve())
    lib = str(Path(prefix) / 'lib')
    existing = os.environ.get('LD_LIBRARY_PATH', '')
    return {'CYCLONEDDS_HOME': prefix, 'LD_LIBRARY_PATH': lib + (':'+existing if existing else '')}


def python_process(root, name, config_file, ros_args=None, env=None):
    # Small 3x3 transforms/point-cloud batches do not benefit from BLAS thread
    # pools. Match simulation: avoid oversubscribing CPU while Nav2 is solving.
    numerical_env = {'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1', 'MKL_NUM_THREADS': '1'}
    return ExecuteProcess(cmd=['/usr/bin/python3', '-m', 'g1_nav.'+name,
        '--config', str(config_file)] + (ros_args or []), output='screen',
        additional_env={**numerical_env, **(env or {})})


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
        '/usr/bin/python3', '-m', 'g1_nav.robot.unitree_joint_state_bridge',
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


def self_filter_geometry(root, profile_name):
    """Small per-link bounds of the verified visual meshes, never a walking-column mask.

    Foot collision geometries in the upstream URDF are contact spheres rather
    than the complete shoe, so use the visual mesh bounds for self returns.
    Bounds stay in each link's own frame and follow measured joints in C++.
    """
    profile = load_profile(root / 'config/robot_models.yaml', profile_name)
    share = Path(get_package_share_directory(profile['description_package']))
    urdf = share / profile['urdf_relative_path']
    raw = urdf.read_bytes()
    if hashlib.sha256(raw).hexdigest() != profile['upstream_urdf_sha256']:
        raise RuntimeError(f'自身过滤模型校验失败：{urdf}')
    links, lows, highs = [], [], []
    for link in ET.fromstring(raw).findall('link'):
        chunks = []
        for visual in link.findall('visual'):
            mesh = visual.find('geometry/mesh')
            if mesh is None:
                continue
            filename = mesh.attrib['filename']
            if filename.startswith('package://'):
                package, relative = filename[len('package://'):].split('/', 1)
                path = Path(get_package_share_directory(package)) / relative
            else:
                path = urdf.parent / filename
                if not path.is_file():
                    path = share / filename
            data = path.read_bytes()
            count = int.from_bytes(data[80:84], 'little')
            if count <= 0 or len(data) != 84 + count*50:
                raise ValueError(f'自身过滤需要有效的二进制 STL：{path}')
            facets = np.frombuffer(data, dtype=np.dtype([
                ('normal', '<f4', (3,)), ('vertices', '<f4', (3, 3)), ('attribute', '<u2')]), offset=84)
            points = facets['vertices'].reshape(-1, 3).astype(float)
            scale = np.fromstring(mesh.get('scale', '1 1 1'), sep=' ')
            origin = visual.find('origin')
            xyz = np.fromstring(origin.get('xyz', '0 0 0') if origin is not None else '0 0 0', sep=' ')
            rpy = np.fromstring(origin.get('rpy', '0 0 0') if origin is not None else '0 0 0', sep=' ')
            if (any(len(v) != 3 or not np.isfinite(v).all() for v in (scale, xyz, rpy))
                    or np.any(scale <= 0) or not np.isfinite(points).all()):
                raise ValueError(f'自身过滤网格外参无效：{link.attrib["name"]}')
            chunks.append((points*scale) @ rotation_from_rpy(np.rad2deg(rpy)).T + xyz)
        if chunks:
            points = np.concatenate(chunks)
            links.append(link.attrib['name'])
            lows.extend(points.min(axis=0).tolist())
            highs.extend(points.max(axis=0).tolist())
    # Standing captures place shoulder returns up to 1.7 cm outside the visual
    # mesh bounds; cover that measured model/range uncertainty per part only.
    return dict(self_filter_links=links, self_filter_min=lows, self_filter_max=highs,
                self_filter_sensor_frame='mid360_link', self_filter_padding=0.02,
                self_filter_joint_count=profile['expected_joint_count'],
                self_filter_neutral_transform=neutral_sensor_transform(ET.fromstring(raw),profile).reshape(-1).tolist())


def cloud_converter_parameters(config, navigation=False, geometry=None, use_sim_time=False):
    """One perception contract for hardware and both simulation backends."""
    sensor_rotation, sensor_translation = sensor_in_base(config)
    return {
        'use_sim_time': use_sim_time,
        'min_range': config['scan_min_range'],
        'navigation_min_range': config.get('collision_guard', {}).get('min_range', 0.20),
        'max_range': config['scan_max_range'],
        'navigation_filter': navigation,
        'obstacle_min_height': config['obstacle_min_height'],
        'obstacle_max_height': config['obstacle_max_height'],
        'sensor_in_base_translation': sensor_translation.tolist(),
        'sensor_in_base_rotation': sensor_rotation.reshape(-1).tolist(),
        'max_navigation_cloud_age': float(config['sensor_timeout']),
        'self_filter_footprint': [float(value) for point in config.get('body_footprint', config['footprint']) for value in point],
        **(geometry or {})}


def frontend(root, config, navigation=False, self_filter_profile=None, odometry_profile=None):
    folder = root / 'config'
    generated = folder / 'generated'
    self_geometry = self_filter_geometry(root, self_filter_profile) if self_filter_profile else {}
    profile_name=odometry_profile or self_filter_profile
    odometry_args=['--ros-args','-p','mapping_mode:='+('false' if navigation else 'true')]
    if profile_name:
        profile=load_profile(root/'config/robot_models.yaml',profile_name)
        path=Path(get_package_share_directory(profile['description_package']))/profile['urdf_relative_path']
        raw=path.read_bytes()
        if hashlib.sha256(raw).hexdigest()!=profile['upstream_urdf_sha256']:
            raise RuntimeError('雷达运动外参模型校验失败：'+str(path))
        neutral=neutral_sensor_transform(ET.fromstring(raw),profile)
        odometry_args+=['-p','articulated_lidar:=true','-p',
                        'neutral_sensor_in_base:='+json.dumps(neutral.reshape(-1).tolist())]
    return [
        Node(package='livox_ros_driver2', executable='livox_ros_driver2_node',
             name='livox_lidar_publisher', output='screen', parameters=[{
                 'xfer_format': 1, 'multi_topic': 0, 'data_src': 0, 'publish_freq': 10.0,
                 'output_data_type': 0, 'frame_id': 'livox_frame',
                 'lvx_file_path': '', 'cmdline_input_bd_code': 'livox0000000001',
                 'user_config_path': str(generated / 'MID360_config.json')}]),
        Node(package='fast_lio', executable='fastlio_mapping', name='laserMapping',
             output='screen', parameters=[str(generated / 'fastlio.yaml')]),
        python_process(root, 'localization.odom_adapter', folder / 'hardware.yaml',
                       odometry_args),
        Node(package='g1_navigation', executable='livox_cloud_converter',
             name='livox_cloud_converter', output='screen',
             parameters=[cloud_converter_parameters(config, navigation, self_geometry)])]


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
