"""Shared geometry and configuration helpers; importing this file makes no connection."""
from g1_nav.paths import ROOT
import argparse
import hashlib
import ipaddress
import math
import os
from pathlib import Path
import sys

import numpy as np
import yaml


DDS_IMPLEMENTATIONS = {'fastdds': 'rmw_fastrtps_cpp', 'cyclonedds': 'rmw_cyclonedds_cpp'}
DDS_PROFILE_VARIABLES = ('CYCLONEDDS_URI', 'FASTRTPS_DEFAULT_PROFILES_FILE',
                         'FASTDDS_DEFAULT_PROFILES_FILE', 'RMW_FASTRTPS_USE_QOS_FROM_XML')
HARDWARE_CONFIG = ROOT / 'config/hardware.yaml'


# 固定外参、算法细节和安全预算集中在内部；hardware.yaml 保留常用设置。
# 外参按当前G1安装标定；更换雷达安装位置或机器人型号时必须重新核对。
# Radius covering the safety gate's 2 cm cloud-cell quantization (sqrt(2)*1 cm).
# Coarse point tests use it; exact-point rechecks retain the configured margin.
COLLISION_QUANTIZATION_MARGIN = 0.015

def planning_footprint(config):
    """Conservative Euclidean dilation of the body by the exact guard margin.

    A circumscribed octagon covers the configured disk (6 cm by default).
    Both costmaps and recovery use this same polygon, without a hidden floor.
    """
    from scipy.spatial import ConvexHull
    body = np.asarray(config['footprint'], dtype=float)
    radius = config['collision_guard']['padding'] / math.cos(math.pi/8)
    angles = (np.arange(8)*2+1)*math.pi/8
    offsets = radius*np.column_stack((np.cos(angles), np.sin(angles)))
    points = (body[:, None, :]+offsets[None, :, :]).reshape(-1, 2)
    return points[ConvexHull(points).vertices].tolist()

DEFAULT_HARDWARE = {'hardware_verified': True,
 'network_interface': 'enp0s31f6',
 'host_ip': '192.168.123.222',
 'lidar_ip': '192.168.123.120',
 'cyclonedds_prefix': '~/cyclonedds/install',
 'ros_domain_id': 42,
 'dds': {'navigation': 'cyclonedds', 'camera': 'cyclonedds'},
 'evaluation': {'enabled': True, 'sample_rate': 5.0},
 'map_name': 'room_01',
 # Selected Unitree g1_29dof_rev_1_0 URDF: inverted, pitch 0.05112069379 rad.
 # Legacy g1_29dof uses 2.3 deg; do not mix the two model/calibration frames.
 'mount_rpy_deg': [180.0, 2.929, 0.0],
 'imu_position_in_base': [0.00956, -0.02326, 1.308934],
 # Livox gives IMU-in-LiDAR [+0.011,+0.02329,-0.04412]. FAST-LIO needs
 # LiDAR-in-IMU, its inverse (rotation is identity). Apply mounting only in TF.
 'lidar_in_imu_translation': [-0.011, -0.02329, 0.04412],
 'lidar_in_imu_rotation': [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
 'time_offset_lidar_to_imu': 0.0,
 'footprint': [[0.1, 0.225], [0.1, -0.225], [-0.1, -0.225], [-0.1, 0.225]],
 'body_footprint': [[0.1, 0.225], [0.1, -0.225], [-0.1, -0.225], [-0.1, 0.225]],
 'inflation_radius': 0.6,
 'cost_scaling_factor': 5.0,
 'obstacle_min_height': 0.08,
 'obstacle_max_height': 1.4,
 'obstacle_clear_confirmations': 1,
 'obstacle_clear_window': 1.5,
 'obstacle_memory_time': 3.0,
 'scan_min_range': 0.5,
 'scan_max_range': 12.0,
 'max_forward_speed': 0.5,
 'max_lateral_speed': 0.25,
 'max_yaw_speed': 0.5,
 'linear_acceleration': 0.5,
 'lateral_acceleration': 0.4,
 'angular_acceleration': 0.5,
 'command_timeout': 0.35,
 'sensor_timeout': 0.4,
 'localization_timeout': 2.5,
 'collision_guard': {'padding': 0.06,
                     'min_range': 0.2,
                     'reaction_time': 0.2,
                     'release_time': 0.2},
 'navigation': {'global_planner': 'smac_2d',
                'local_planner': 'mppi',
                'smac_2d': {'max_planning_time': 0.20, 'cost_travel_multiplier': 2.0},
                'navfn': {'use_astar': False},
                'mppi': {'time_steps': 35, 'batch_size': 1000,
                         'obstacle_weight': 3.81, 'path_align_weight': 10.0,
                         'path_follow_weight': 5.0, 'goal_weight': 5.0,
                         'goal_angle_weight': 3.0},
                'rpp': {'lookahead_time': 1.5, 'min_lookahead_dist': 0.30,
                        'max_lookahead_dist': 0.90},
                'controller_frequency': 10.0,
                'xy_goal_tolerance': 0.1,
                'yaw_goal_tolerance': 0.15,
                'progress_timeout': 6.0,
                'controller_retry_timeout': 0.6,
                'blocked_wait_timeout': 0.0,
                'enable_backtrack_recovery': True,
                'natural_walking': True,
                'goal_heading_distance': 0.80,
                'approach_response_time': 0.35,
                'minimum_approach_speed': 0.10,
                'minimum_lateral_approach_speed': 0.13},
 'static_map': {'min_height': 0.08,
                'max_height': 1.4,
                'observation_match_distance': 0.06,
                'min_keyframe_observations': 4,
                'min_occupancy_ratio': 0.5,
                'min_observation_baseline': 0.3,
                'clearing_confirmations': 3,
                'resolution': 0.05,
                'voxel_size': 0.05,
                'noise_radius': 0.2,
                'noise_neighbors': 3,
                'padding': 0.5,
                'close_cells': 1,
                'inflate_cells': 0},
 'gicp': {'min_height': 0.12,
          'max_height': 2.0,
          # Preserve separate faces of thin walls instead of averaging them
          # into an invented surface inside the wall. Shared by real/sim GICP.
          'map_voxel_size': 0.05,
          'scan_voxel_size': 0.10,
          'map_radius': 14.0,
          'min_match_interval': 0.8,
          'max_cloud_age': 2.0,
          'max_fitness': 0.18,
          'max_correction': 2.0,
          'max_rotation': 0.7,
          'transform_hold_time': 3.0,
          'max_iterations': 30,
          'max_correspondence_distance': 1.5,
          # First try the close prior even at startup. Only an unsuccessful
          # initialization may try broad association, then validate/refine.
          'tracking_correspondence_distance': 0.35,
          # 3 map voxels: keep surfaces supported by the static localization
          # map for fine registration; obstacle/safety clouds are untouched.
          'static_correspondence_distance': 0.15},
 'robot_length': 0.20,
 'robot_width': 0.45}

def expand_config(config):
    import copy
    result = copy.deepcopy(DEFAULT_HARDWARE)
    def merge(target, source):
        for key, value in source.items():
            if isinstance(value, dict) and isinstance(target.get(key), dict): merge(target[key], value)
            else: target[key] = copy.deepcopy(value)
    merge(result, config)
    if 'footprint' in config and 'robot_length' not in config and 'robot_width' not in config:
        # 显式多边形与长宽设置二选一；重复校验时保留用户指定的多边形。
        result.pop('robot_length', None)
        result.pop('robot_width', None)
    else:
        if any(isinstance(result[k], bool) for k in ('robot_length', 'robot_width')):
            raise ValueError('robot_length / robot_width 必须是正数，不能填 true / false')
        length, width = float(result['robot_length']), float(result['robot_width'])
        if not math.isfinite(length+width) or length <= 0 or width <= 0:
            raise ValueError('robot_length / robot_width 必须是正数，单位 m')
        result['footprint'] = [[length/2,width/2],[length/2,-width/2],[-length/2,-width/2],[-length/2,width/2]]
    return result


def dds_settings(config=None, *, path=None):
    """Read both ROS middleware choices from the existing hardware configuration."""
    if config is None:
        config = yaml.safe_load(Path(path or HARDWARE_CONFIG).read_text())
    if not isinstance(config, dict):
        raise ValueError('hardware.yaml 必须是 YAML 字典')
    section = config.get('dds', {})
    if not isinstance(section, dict) or set(section) - {'navigation', 'camera'}:
        raise ValueError('hardware.yaml 的 dds 只接受 navigation 和 camera 两项')
    result = {'navigation': 'cyclonedds', 'camera': 'cyclonedds'}
    result.update(section)
    for role, name in result.items():
        if not isinstance(name, str) or name not in DDS_IMPLEMENTATIONS:
            raise ValueError(f'dds.{role} 只能是 fastdds 或 cyclonedds')
    return result


def dds_rmw(name):
    return DDS_IMPLEMENTATIONS[name]


def require_dds(name):
    """Check the selected ROS plugin without creating a DDS participant."""
    from ament_index_python.packages import get_package_prefix, PackageNotFoundError
    package = dds_rmw(name)
    try:
        prefix = Path(get_package_prefix(package))
    except PackageNotFoundError as error:
        distro = os.environ.get('ROS_DISTRO', 'humble')
        raise RuntimeError(f'所选 {name} 未安装：缺少 {package}，'
                           f'需要 ros-{distro}-{package.replace("_", "-")}') from error
    if not (prefix / 'lib' / f'lib{package}.so').is_file():
        raise RuntimeError(f'所选 {name} 的共享库缺失：{prefix}/lib/lib{package}.so')


def dds_environment(name, *, base=None, domain=None, local_only=None, cyclone_uri=None):
    environment = dict(os.environ if base is None else base)
    for key in DDS_PROFILE_VARIABLES:
        environment.pop(key, None)
    environment['RMW_IMPLEMENTATION'] = dds_rmw(name)
    if domain is not None:
        environment['ROS_DOMAIN_ID'] = str(domain)
    if local_only is not None:
        environment['ROS_LOCALHOST_ONLY'] = '1' if local_only else '0'
    if name == 'cyclonedds':
        if not cyclone_uri and environment.get('ROS_LOCALHOST_ONLY') != '1':
            profile = ROOT / 'config/generated/cyclonedds_wireless.xml'
            if profile.is_file():
                cyclone_uri = profile.resolve().as_uri()
        if cyclone_uri:
            environment['CYCLONEDDS_URI'] = cyclone_uri
    return environment


def read_config_argument():
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', required=True)
    args, ros_args = parser.parse_known_args()
    config = yaml.safe_load(Path(args.config).expanduser().read_text())
    validate_config(config)
    return config, ros_args


def rotation_from_rpy(degrees):
    r, p, y = np.deg2rad(degrees)
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                     [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
                     [-sp, cp*sr, cp*cr]])


def rotation_from_quaternion(q):
    values = np.array([q.x, q.y, q.z, q.w], dtype=float)
    if not np.all(np.isfinite(values)) or np.linalg.norm(values) < 1e-12:
        raise ValueError('无效的四元数')
    x, y, z, w = values / np.linalg.norm(values)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def quaternion_from_rotation(matrix):
    """Return x,y,z,w, including rotations close to 180 degrees."""
    m = np.asarray(matrix, dtype=float)
    trace = float(np.trace(m))
    if trace > 0:
        s = math.sqrt(trace + 1.0) * 2
        q = [(m[2, 1]-m[1, 2])/s, (m[0, 2]-m[2, 0])/s,
             (m[1, 0]-m[0, 1])/s, s/4]
    else:
        i = int(np.argmax(np.diag(m)))
        j, k = (i+1) % 3, (i+2) % 3
        s = math.sqrt(max(0.0, 1+m[i, i]-m[j, j]-m[k, k])) * 2
        q = [0.0]*4
        q[i], q[j], q[k] = s/4, (m[j, i]+m[i, j])/s, (m[k, i]+m[i, k])/s
        q[3] = (m[k, j]-m[j, k])/s
    return np.asarray(q) / np.linalg.norm(q)


def base_pose(raw_position, raw_rotation, mount_rotation, imu_in_base):
    """T_odom_base = T_odom_camera_init T_camera_init_body T_body_base."""
    r = mount_rotation @ raw_rotation @ mount_rotation.T
    p = imu_in_base + mount_rotation @ raw_position - r @ imu_in_base
    return p, r


def sensor_in_base(config):
    """Rigid lidar-to-base_link calibration, independent of odometry or TF arrival."""
    mount = rotation_from_rpy(config['mount_rpy_deg'])
    rotation = mount @ np.asarray(config['lidar_in_imu_rotation']).reshape(3, 3)
    position = np.asarray(config['imu_position_in_base']) + mount @ np.asarray(config['lidar_in_imu_translation'])
    return rotation, position


def config_digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def saved_map_resolution(root, config):
    """StaticLayer adopts the saved map's resolution, overriding its YAML fallback."""
    path = Path(root) / 'maps' / config['map_name'] / 'map.yaml'
    metadata = yaml.safe_load(path.read_text()) if path.is_file() else config['static_map']
    value = metadata.get('resolution') if isinstance(metadata, dict) else None
    if (isinstance(value, bool) or not isinstance(value, (int, float)) or
            not math.isfinite(value) or value <= 0):
        raise ValueError(f'地图分辨率必须是正数：{path}')
    return float(value)


def validate_planner_settings(navigation):
    """Validate the small public tuning surface before writing any node parameters."""
    for section in ('smac_2d', 'navfn', 'mppi', 'rpp'):
        settings = navigation[section]
        if not isinstance(settings, dict):
            raise ValueError(f'navigation.{section} 必须是 YAML 字典')
        unknown = settings.keys() - DEFAULT_HARDWARE['navigation'][section].keys()
        if unknown:
            raise ValueError(f'navigation.{section} 包含不支持的参数：' + ', '.join(sorted(map(str, unknown))))

    def positive(section, key):
        value = navigation[section][key]
        if (isinstance(value, bool) or not isinstance(value, (int, float)) or
                not math.isfinite(value) or value <= 0):
            raise ValueError(f'navigation.{section}.{key} 必须是正数')

    for key in ('max_planning_time', 'cost_travel_multiplier'):
        positive('smac_2d', key)
    if not isinstance(navigation['navfn']['use_astar'], bool):
        raise ValueError('navigation.navfn.use_astar 必须是 true 或 false')
    for key, minimum in (('time_steps', 2), ('batch_size', 1)):
        value = navigation['mppi'][key]
        if isinstance(value, bool) or not isinstance(value, int) or value < minimum:
            raise ValueError(f'navigation.mppi.{key} 必须是至少为 {minimum} 的整数')
    for key in ('obstacle_weight', 'path_align_weight', 'path_follow_weight',
                'goal_weight', 'goal_angle_weight'):
        positive('mppi', key)
    for key in ('lookahead_time', 'min_lookahead_dist', 'max_lookahead_dist'):
        positive('rpp', key)
    rpp = navigation['rpp']
    if rpp['min_lookahead_dist'] > rpp['max_lookahead_dist']:
        raise ValueError('navigation.rpp.max_lookahead_dist 须不小于 min_lookahead_dist')


def validate_config(c, require_verified=False):
    if not isinstance(c, dict) or not isinstance(c.get('hardware_verified'), bool):
        raise ValueError('hardware_verified 必须是 true 或 false')
    effective = expand_config(c)
    c.clear(); c.update(effective)
    for section in ('navigation', 'collision_guard', 'static_map', 'gicp'):
        if not isinstance(c[section], dict):
            raise ValueError(f'{section} 必须是 YAML 字典')
    navigation = c['navigation']
    if navigation['global_planner'] not in ('navfn', 'smac_2d'):
        raise ValueError('navigation.global_planner 只能是 navfn 或 smac_2d')
    if navigation['local_planner'] not in ('mppi', 'rpp'):
        raise ValueError('navigation.local_planner 只能是 mppi 或 rpp')
    validate_planner_settings(navigation)
    dds_settings(c)
    evaluation = c.get('evaluation', {})
    if not isinstance(evaluation, dict) or not isinstance(evaluation.get('enabled', True), bool):
        raise ValueError('evaluation.enabled 必须是 true 或 false')
    sample_rate = evaluation.get('sample_rate', 5.0)
    if (isinstance(sample_rate, bool) or not isinstance(sample_rate, (int, float)) or
            not math.isfinite(sample_rate) or not 1 <= sample_rate <= 10):
        raise ValueError('evaluation.sample_rate 必须是 1～10 Hz 之间的数值')
    name = c['map_name']
    if not name or any(ch not in 'abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-' for ch in name):
        raise ValueError('map_name 只能包含字母、数字、下划线和减号')
    if isinstance(c['ros_domain_id'], bool) or not isinstance(c['ros_domain_id'], int) or not 0 <= c['ros_domain_id'] <= 232:
        raise ValueError('ros_domain_id 应是 0～232 之间的整数')
    for key in ['mount_rpy_deg', 'imu_position_in_base', 'lidar_in_imu_translation']:
        v = np.asarray(c[key], dtype=float)
        if v.shape != (3,) or not np.all(np.isfinite(v)):
            raise ValueError(f'{key} 必须是三个有限数值')
    r = np.asarray(c['lidar_in_imu_rotation'], dtype=float).reshape(3, 3)
    if not np.allclose(r.T @ r, np.eye(3), atol=1e-5) or not np.isclose(np.linalg.det(r), 1, atol=1e-5):
        raise ValueError('lidar_in_imu_rotation 必须是旋转矩阵')
    for name in ('footprint', 'body_footprint'):
        polygon = np.asarray(c.get(name, c['footprint']), dtype=float)
        if polygon.ndim != 2 or polygon.shape[0] < 3 or polygon.shape[1] != 2 or not np.all(np.isfinite(polygon)):
            raise ValueError(f'{name} 必须是至少三个二维顶点')
        area = np.sum(polygon[:, 0]*np.roll(polygon[:, 1], -1) - polygon[:, 1]*np.roll(polygon[:, 0], -1))
        if abs(area) < 1e-5:
            raise ValueError(f'{name} 不能是退化多边形')
    confirmations = c.get('obstacle_clear_confirmations', 1)
    if isinstance(confirmations, bool) or not isinstance(confirmations, int) or not 1 <= confirmations <= 10:
        raise ValueError('obstacle_clear_confirmations 必须是 1～10 的整数')
    window = c.get('obstacle_clear_window', 1.5)
    if (isinstance(window, bool) or not isinstance(window, (int, float)) or
            not math.isfinite(window) or not 0.5 <= window <= 3.0):
        raise ValueError('obstacle_clear_window 必须在 0.5～3.0 秒之间')
    memory = c.get('obstacle_memory_time', 3.0)
    if (isinstance(memory, bool) or not isinstance(memory, (int, float)) or
            not math.isfinite(memory) or not 1.0 <= memory <= 30.0):
        raise ValueError('obstacle_memory_time 必须在 1～30 秒之间')
    for key in ['inflation_radius', 'scan_min_range', 'scan_max_range', 'max_forward_speed',
                'max_lateral_speed', 'max_yaw_speed', 'linear_acceleration',
                'lateral_acceleration', 'angular_acceleration',
                'command_timeout', 'sensor_timeout', 'localization_timeout']:
        if isinstance(c[key], bool) or not isinstance(c[key], (int, float)) or not math.isfinite(c[key]) or c[key] <= 0:
            raise ValueError(f'{key} 必须是正数')
    if (any(isinstance(c[k], bool) or not isinstance(c[k], (int, float)) or not math.isfinite(c[k])
            for k in ('obstacle_min_height', 'obstacle_max_height')) or
            not 0 <= c['obstacle_min_height'] < c['obstacle_max_height']):
        raise ValueError('障碍物高度上下限不正确')
    if not c['scan_min_range'] < c['scan_max_range']:
        raise ValueError('扫描距离上下限不正确')
    scaling = c.get('cost_scaling_factor', 3.0)
    if isinstance(scaling, bool) or not isinstance(scaling, (int, float)) or not math.isfinite(scaling) or scaling <= 0:
        raise ValueError('cost_scaling_factor 必须是正数')
    navigation = c.get('navigation', {})
    frequency = navigation['controller_frequency']
    if isinstance(frequency, bool) or not isinstance(frequency, (int, float)) or frequency != 10.0:
        raise ValueError('navigation.controller_frequency 必须为 10 Hz，与 MPPI 的 0.1 秒模型步长配套')
    guard = c.get('collision_guard', {})
    for key, default in [('padding', 0.06), ('reaction_time', 0.20), ('release_time', 0.20),
                         ('min_range', 0.20)]:
        value = guard.get(key, default)
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
            raise ValueError(f'collision_guard.{key} 必须是正数')
    if not 0.20 <= guard.get('min_range', 0.20) < c['scan_max_range']:
        raise ValueError('collision_guard.min_range 必须不小于 0.20 m 且小于雷达上限')
    padded_radius = max(math.hypot(x,y) for x,y in planning_footprint(c))
    required_radius = padded_radius
    if c['inflation_radius'] < required_radius:
        raise ValueError(f'inflation_radius 须覆盖加边距矩形外接半径（至少 {required_radius:.2f} m）')
    for key, default in [('xy_goal_tolerance', 0.10), ('yaw_goal_tolerance', 0.15),
                         ('progress_timeout', 6.0)]:
        value = navigation.get(key, default)
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
            raise ValueError(f'navigation.{key} 必须是正数')
    retry = navigation.get('controller_retry_timeout', 0.6)
    if (isinstance(retry, bool) or not isinstance(retry, (int, float)) or
            not math.isfinite(retry) or
            not 0 < retry < navigation.get('progress_timeout', 6.0)):
        raise ValueError('navigation.controller_retry_timeout 须为正数且短于 progress_timeout')
    waiting = navigation.get('blocked_wait_timeout', 0.0)
    if isinstance(waiting, bool) or not isinstance(waiting, (int, float)) or not math.isfinite(waiting) or waiting < 0:
        raise ValueError('navigation.blocked_wait_timeout 须为非负秒数；0表示持续等待')
    if not isinstance(navigation.get('enable_backtrack_recovery', True), bool):
        raise ValueError('navigation.enable_backtrack_recovery 须为 true/false')
    if not isinstance(navigation['natural_walking'], bool):
        raise ValueError('navigation.natural_walking 必须是 true 或 false')
    distance = navigation['goal_heading_distance']
    if not math.isfinite(distance) or distance < 0.60:
        raise ValueError('目标朝向距离须为不小于 0.60 m 的有限数')
    if not math.isfinite(navigation['approach_response_time']) or navigation['approach_response_time'] <= 0:
        raise ValueError('navigation.approach_response_time 须为正秒数')
    for key in ('minimum_approach_speed', 'minimum_lateral_approach_speed'):
        if not math.isfinite(navigation[key]) or not 0 <= navigation[key] <= .15:
            raise ValueError(f'navigation.{key} 须在 0～0.15 m/s 之间')
    if not math.isfinite(c['time_offset_lidar_to_imu']) or abs(c['time_offset_lidar_to_imu']) > 0.5:
        raise ValueError('time_offset_lidar_to_imu 必须是绝对值不超过 0.5 秒的有限数')
    static = c['static_map']
    max_height = static.get('max_height', c['obstacle_max_height'])
    if not math.isfinite(max_height) or not 0 <= static.get('min_height', c['obstacle_min_height']) < max_height:
        raise ValueError('static_map 障碍高度范围无效')
    baseline = static.get('min_observation_baseline', 0.30)
    if not isinstance(baseline, (int, float)) or not math.isfinite(baseline) or baseline <= 0:
        raise ValueError('static_map.min_observation_baseline 必须是正数')
    confirmations = static.get('clearing_confirmations', 3)
    if isinstance(confirmations, bool) or not isinstance(confirmations, int) or not 2 <= confirmations <= 10:
        raise ValueError('static_map.clearing_confirmations 必须是 2～10 的整数')
    match_distance = static.get('observation_match_distance')
    if (isinstance(match_distance, bool) or not isinstance(match_distance, (int, float))
            or not math.isfinite(match_distance) or match_distance <= 0):
        raise ValueError('static_map.observation_match_distance 必须是正数')
    observations = static.get('min_keyframe_observations')
    if isinstance(observations, bool) or not isinstance(observations, int) or observations < 2:
        raise ValueError('static_map.min_keyframe_observations 必须是至少为 2 的整数')
    ratio = static.get('min_occupancy_ratio')
    if (isinstance(ratio, bool) or not isinstance(ratio, (int, float))
            or not math.isfinite(ratio) or not 0.5 <= ratio <= 1):
        raise ValueError('static_map.min_occupancy_ratio 必须在 0.5～1 之间')
    for key in ('resolution', 'voxel_size', 'noise_radius', 'padding'):
        if not math.isfinite(static[key]) or static[key] <= 0:
            raise ValueError(f'static_map.{key} 必须是正数')
    for key in ('noise_neighbors', 'close_cells', 'inflate_cells'):
        if not isinstance(static[key], int) or static[key] < 0:
            raise ValueError(f'static_map.{key} 必须是非负整数')
    gicp = c['gicp']
    for key, value in gicp.items():
        if not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
            raise ValueError(f'gicp.{key} 必须是正数')
    max_height = gicp.get('max_height', c['obstacle_max_height'])
    if not 0 <= gicp.get('min_height', c['obstacle_min_height']) < max_height:
        raise ValueError('gicp 高度范围无效')
    if not (gicp['static_correspondence_distance'] <= gicp['tracking_correspondence_distance'] <=
            gicp['max_correspondence_distance']):
        raise ValueError('gicp 对应距离须满足：静态支持 ≤ 紧匹配 ≤ 宽匹配')
    if c['localization_timeout'] >= gicp['transform_hold_time']:
        raise ValueError('localization_timeout 必须短于 gicp.transform_hold_time')
    if require_verified and not c['hardware_verified']:
        raise ValueError('硬件参数尚未确认。')
    if c['hardware_verified']:
        if c['network_interface'] in ('', 'TODO'):
            raise ValueError('请填写实际的有线网卡名称')
        for key in ('host_ip', 'lidar_ip'):
            ip = ipaddress.ip_address(c[key])
            if ip.version != 4 or ip.is_unspecified or ip.is_multicast or ip.is_loopback:
                raise ValueError(f'{key} 应是实际的 IPv4 地址')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='为 env.sh 读取统一 DDS 选择，不启动节点')
    parser.add_argument('--dds-environment', choices=['navigation', 'camera'], required=True)
    parser.add_argument('--hardware-config', type=Path, default=HARDWARE_CONFIG)
    args = parser.parse_args()
    try:
        hardware = yaml.safe_load(args.hardware_config.read_text())
        choices = dds_settings(hardware)
        role = args.dds_environment
        require_dds(choices[role])
        domain, uri = hardware['ros_domain_id'], ''
        if role == 'camera':
            from g1_nav.camera.camera_control import load_config, camera_dds_uri
            camera = load_config(HARDWARE_CONFIG.with_name('camera.yaml'), args.hardware_config)
            domain = camera['ros_domain_id']
            if choices[role] == 'cyclonedds':
                uri = camera_dds_uri(camera)
        if not isinstance(domain, int) or isinstance(domain, bool) or not 0 <= domain <= 232:
            raise ValueError('ros_domain_id 应是 0～232 之间的整数')
        print(domain)
        print(dds_rmw(choices[role]))
        print(dds_environment(choices[role], base={}, local_only=False,
                              cyclone_uri=uri).get('CYCLONEDDS_URI', ''))
        print(f'DDS：建图/导航={choices["navigation"]}，相机传输={choices["camera"]}'
              f'（当前加载 {role}）', file=sys.stderr)
    except (OSError, ValueError, TypeError, KeyError, RuntimeError, yaml.YAMLError) as error:
        print('DDS 配置错误：' + str(error), file=sys.stderr)
        sys.exit(1)
