"""Shared geometry and configuration helpers; importing this file makes no connection."""
import argparse
import hashlib
import ipaddress
import math
from pathlib import Path

import numpy as np
import yaml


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


def config_digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def validate_config(c, require_verified=False):
    if not isinstance(c, dict) or not isinstance(c.get('hardware_verified'), bool):
        raise ValueError('hardware_verified 必须是 true 或 false')
    name = c['map_name']
    if not name or any(ch not in 'abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-' for ch in name):
        raise ValueError('map_name 只能包含字母、数字、下划线和减号')
    if not isinstance(c['ros_domain_id'], int) or not 0 <= c['ros_domain_id'] <= 232:
        raise ValueError('ros_domain_id 应是 0～232 之间的整数')
    for key in ['mount_rpy_deg', 'imu_position_in_base', 'lidar_in_imu_translation']:
        v = np.asarray(c[key], dtype=float)
        if v.shape != (3,) or not np.all(np.isfinite(v)):
            raise ValueError(f'{key} 必须是三个有限数值')
    r = np.asarray(c['lidar_in_imu_rotation'], dtype=float).reshape(3, 3)
    if not np.allclose(r.T @ r, np.eye(3), atol=1e-5) or not np.isclose(np.linalg.det(r), 1, atol=1e-5):
        raise ValueError('lidar_in_imu_rotation 必须是旋转矩阵')
    polygon = np.asarray(c['footprint'], dtype=float)
    if polygon.ndim != 2 or polygon.shape[0] < 3 or polygon.shape[1] != 2 or not np.all(np.isfinite(polygon)):
        raise ValueError('footprint 必须是至少三个二维顶点')
    area = np.sum(polygon[:, 0]*np.roll(polygon[:, 1], -1) - polygon[:, 1]*np.roll(polygon[:, 0], -1))
    if abs(area) < 1e-5:
        raise ValueError('footprint 不能是退化多边形')
    for key in ['inflation_radius', 'scan_min_range', 'scan_max_range', 'max_forward_speed',
                'max_lateral_speed', 'max_yaw_speed', 'linear_acceleration',
                'lateral_acceleration', 'angular_acceleration',
                'command_timeout', 'sensor_timeout', 'localization_timeout']:
        if not math.isfinite(c[key]) or c[key] <= 0:
            raise ValueError(f'{key} 必须是正数')
    if not 0 <= c['obstacle_min_height'] < c['obstacle_max_height']:
        raise ValueError('障碍物高度上下限不正确')
    if not c['scan_min_range'] < c['scan_max_range']:
        raise ValueError('扫描距离上下限不正确')
    scaling = c.get('cost_scaling_factor', 3.0)
    if not math.isfinite(scaling) or scaling <= 0:
        raise ValueError('cost_scaling_factor 必须是正数')
    navigation = c.get('navigation', {})
    for key, default in [('xy_goal_tolerance', 0.10), ('yaw_goal_tolerance', 0.15),
                         ('progress_timeout', 6.0)]:
        value = navigation.get(key, default)
        if not math.isfinite(value) or value <= 0:
            raise ValueError(f'navigation.{key} 必须是正数')
    motion_speed = navigation.get('minimum_motion_speed', 0.12)
    if (not math.isfinite(motion_speed) or motion_speed < 0 or
            motion_speed > max(c['max_forward_speed'], c['max_lateral_speed'])):
        raise ValueError('navigation.minimum_motion_speed 必须非负且不超过最大平移速度')
    if not isinstance(navigation.get('natural_walking', True), bool):
        raise ValueError('navigation.natural_walking 必须是 true 或 false')
    align = navigation.get('heading_align_threshold', 0.70)
    release = navigation.get('heading_release_threshold', 0.26)
    if not all(math.isfinite(v) for v in (align, release)) or not 0 < release < align <= math.pi:
        raise ValueError('转身角度必须满足 0 < heading_release_threshold < heading_align_threshold <= pi')
    goal_heading = navigation.get('goal_heading_distance', 0.80)
    if not math.isfinite(goal_heading) or not 0.60 <= goal_heading <= 1.20:
        raise ValueError('navigation.goal_heading_distance 必须在 0.60 到 1.20 m 之间')
    if not math.isfinite(c['time_offset_lidar_to_imu']) or abs(c['time_offset_lidar_to_imu']) > 0.5:
        raise ValueError('time_offset_lidar_to_imu 必须是绝对值不超过 0.5 秒的有限数')
    static = c['static_map']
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
    if require_verified and not c['hardware_verified']:
        raise ValueError('硬件参数尚未确认。')
    if c['hardware_verified']:
        if c['network_interface'] in ('', 'TODO'):
            raise ValueError('请填写实际的有线网卡名称')
        for key in ('host_ip', 'lidar_ip'):
            ip = ipaddress.ip_address(c[key])
            if ip.version != 4 or ip.is_unspecified or ip.is_multicast or ip.is_loopback:
                raise ValueError(f'{key} 应是实际的 IPv4 地址')
