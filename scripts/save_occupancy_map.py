#!/usr/bin/env python3
"""Combine RTAB-Map free-space rays with persistent 3D obstacles."""
import argparse
import math
import sqlite3
import time
import zlib
from pathlib import Path

import numpy as np
import rclpy
import yaml
from nav_msgs.srv import GetMap
from rclpy.node import Node
from rtabmap_msgs.srv import GetMap2, GetNodeData
from scipy.spatial.transform import Rotation

from generate_static_map import ground_plane, load_xyz


def find_service(node, service_type, suffix, timeout):
    deadline = time.monotonic() + timeout
    while True:
        names = sorted(name for name, types in node.get_service_names_and_types()
                       if name.startswith('/rtabmap/') and name.endswith(suffix)
                       and service_type in types)
        if names:
            return names[0]
        if time.monotonic() >= deadline:
            raise RuntimeError(f'未发现 RTAB-Map 的 {suffix} 服务；请保持建图节点运行')
        rclpy.spin_once(node, timeout_sec=0.2)


def call_service(node, service_type, service_name, request, timeout):
    client = node.create_client(service_type, service_name)
    if not client.wait_for_service(timeout_sec=5.0):
        raise RuntimeError(f'RTAB-Map {service_name} 暂不可用')
    future = client.call_async(request)
    deadline = time.monotonic() + timeout
    while not future.done() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
    if not future.done():
        raise RuntimeError(f'{service_name} 在 {timeout:.0f} 秒内没有返回；可用 --timeout 加大等待')
    if future.exception() is not None:
        raise RuntimeError(f'{service_name} 调用失败：{future.exception()}')
    return future.result()


def read_local_grids(database, ids):
    if not database.is_file():
        raise FileNotFoundError(f'找不到 RTAB-Map 数据库：{database}')
    blobs = {}
    with sqlite3.connect(database.resolve().as_uri() + '?mode=ro', uri=True, timeout=5.0) as connection:
        for node_id in ids:
            row = connection.execute(
                'SELECT obstacle_cells, empty_cells FROM Data WHERE id=?', (node_id,)).fetchone()
            if row and row[0] and row[1]:
                blobs[node_id] = row
    return blobs


def get_mapping_data(timeout, database):
    rclpy.init()
    node = Node('save_rtabmap_occupancy_map')
    try:
        grid_service = find_service(node, 'nav_msgs/srv/GetMap', '/get_map', min(timeout, 20.0))
        grid = call_service(node, GetMap, grid_service, GetMap.Request(), timeout).map
        graph_service = find_service(node, 'rtabmap_msgs/srv/GetMap2', '/get_map_data2',
                                     min(timeout, 20.0))
        request = GetMap2.Request()
        request.global_map = True
        request.optimized = True
        graph = call_service(node, GetMap2, graph_service, request, timeout).data.graph
        if not graph.poses_id or len(graph.poses_id) != len(graph.poses):
            raise RuntimeError('RTAB-Map 未返回有效的优化关键帧位姿')
        poses = dict(zip(graph.poses_id, graph.poses))
        blobs = read_local_grids(database, poses)
        missing = sorted(set(poses) - set(blobs))
        if missing:
            data_service = find_service(node, 'rtabmap_msgs/srv/GetNodeData',
                                        '/get_node_data', min(timeout, 20.0))
            for offset in range(0, len(missing), 10):
                request = GetNodeData.Request()
                request.ids = missing[offset:offset + 10]
                request.grid = True
                nodes = call_service(node, GetNodeData, data_service, request, timeout).data
                for item in nodes:
                    if item.data.grid_obstacles and item.data.grid_empty_cells:
                        blobs[item.id] = (bytes(item.data.grid_obstacles),
                                          bytes(item.data.grid_empty_cells))
        missing = sorted(set(poses) - set(blobs))
        if missing:
            raise RuntimeError(f'{len(missing)} 个关键帧缺少三维占用/扫空栅格，未覆盖地图；'
                               f'示例 ID: {missing[:5]}。请确认 Grid/RayTracing 已启用，'
                               '并等待数据库保存完成后重试')
        return grid, poses, blobs
    finally:
        node.destroy_node()
        rclpy.shutdown()


def convert_grid(grid):
    width = grid.info.width
    height = grid.info.height
    resolution = grid.info.resolution
    if grid.header.frame_id != 'map':
        raise ValueError(f'RTAB-Map 地图坐标系应为 map，实际为 {grid.header.frame_id!r}')
    if not width or not height or width * height > 30_000_000 or resolution <= 0:
        raise ValueError('RTAB-Map 返回的二维地图尺寸或分辨率无效')
    if len(grid.data) != width * height:
        raise ValueError('RTAB-Map 返回的二维地图数据长度不符')

    occupancy = np.asarray(grid.data, dtype=np.int16).reshape(height, width)
    image = np.full((height, width), 205, dtype=np.uint8)
    image[(occupancy >= 0) & (occupancy <= 25)] = 254
    image[occupancy >= 65] = 0
    orientation = grid.info.origin.orientation
    yaw = math.atan2(2 * (orientation.w * orientation.z + orientation.x * orientation.y),
                     1 - 2 * (orientation.y ** 2 + orientation.z ** 2))
    position = grid.info.origin.position
    return np.flipud(image), [float(position.x), float(position.y), yaw], float(resolution)


def restore_persistent_obstacles(image, origin, resolution, points, poses, blobs,
                                 min_height, max_height, voxel_size, min_observations,
                                 min_occupancy_ratio):
    if (voxel_size <= 0 or min_observations < 2 or min_height >= max_height
            or not 0 <= min_occupancy_ratio <= 1):
        raise ValueError('三维体素大小、关键帧观测次数、占用比例或障碍高度范围无效')
    plane = ground_plane(points)
    relative_height = points[:, 2] - (points[:, :2] @ plane[:2] + plane[2])
    candidates = points[(relative_height >= min_height) & (relative_height <= max_height)]
    if len(candidates) == 0:
        raise ValueError('PCD 在配置的障碍高度范围内没有点')
    candidate_xyz = np.floor(candidates / voxel_size).astype(np.int64)
    lower = candidate_xyz.min(axis=0)
    dimensions = candidate_xyz.max(axis=0) - lower + 1
    if math.prod(int(value) for value in dimensions) > 2 ** 60:
        raise ValueError('PCD 三维坐标跨度异常，无法建立关键帧证据索引')
    candidate_codes = np.ravel_multi_index((candidate_xyz - lower).T, dimensions)
    unique_codes, candidate_inverse = np.unique(candidate_codes, return_inverse=True)
    support = np.zeros(len(unique_codes), dtype=np.uint32)
    cleared = np.zeros(len(unique_codes), dtype=np.uint32)

    for node_id, pose in poses.items():
        quaternion = pose.orientation
        rotation = Rotation.from_quat([quaternion.x, quaternion.y, quaternion.z, quaternion.w])
        position = pose.position
        for blob, counts in zip(blobs[node_id], (support, cleared)):
            if not blob:
                continue
            raw = zlib.decompress(blob)
            if len(raw) % 12:
                raise ValueError(f'关键帧 {node_id} 的三维栅格不是 XYZ float32 数据')
            local = np.frombuffer(raw, dtype='<f4').reshape(-1, 3)
            if len(local) == 0:
                continue
            mapped = rotation.apply(local) + [position.x, position.y, position.z]
            xyz = np.floor(mapped / voxel_size).astype(np.int64) - lower
            inside = np.all((xyz >= 0) & (xyz < dimensions), axis=1)
            if not np.any(inside):
                continue
            codes = np.unique(np.ravel_multi_index(xyz[inside].T, dimensions))
            indices = np.searchsorted(unique_codes, codes)
            found = indices < len(unique_codes)
            found[found] = unique_codes[indices[found]] == codes[found]
            counts[indices[found]] += 1

    occupancy_ratio = support / np.maximum(support + cleared, 1)
    stable = ((support >= min_observations) &
              (occupancy_ratio >= min_occupancy_ratio))[candidate_inverse]
    candidates = candidates[stable]
    cos_yaw, sin_yaw = math.cos(origin[2]), math.sin(origin[2])
    delta = candidates[:, :2] - origin[:2]
    columns = np.floor((cos_yaw * delta[:, 0] + sin_yaw * delta[:, 1]) / resolution).astype(int)
    rows = image.shape[0] - 1 - np.floor(
        (-sin_yaw * delta[:, 0] + cos_yaw * delta[:, 1]) / resolution).astype(int)
    inside = (columns >= 0) & (columns < image.shape[1]) & (rows >= 0) & (rows < image.shape[0])
    before = np.count_nonzero(image == 0)
    image[rows[inside], columns[inside]] = 0
    return int(np.count_nonzero(image == 0) - before), int(np.count_nonzero(stable))


def save(output_dir, database, pcd, config, timeout):
    settings = config['static_map']
    grid, poses, blobs = get_mapping_data(timeout, database)
    image, origin, resolution = convert_grid(grid)
    added, stable_points = restore_persistent_obstacles(
        image, origin, resolution, load_xyz(pcd), poses, blobs,
        config['obstacle_min_height'], config['obstacle_max_height'],
        settings['persistence_voxel_size'], settings['min_keyframe_observations'],
        settings['min_occupancy_ratio'])
    output_dir.mkdir(parents=True, exist_ok=True)
    temporary = output_dir / 'map.pgm.tmp'
    with temporary.open('wb') as stream:
        stream.write(f'P5\n{image.shape[1]} {image.shape[0]}\n255\n'.encode())
        stream.write(image.tobytes())
    temporary.replace(output_dir / 'map.pgm')
    metadata = dict(image='map.pgm', mode='trinary', resolution=resolution,
                    origin=origin, negate=0, occupied_thresh=0.65, free_thresh=0.196)
    temporary = output_dir / 'map.yaml.tmp'
    temporary.write_text(yaml.safe_dump(metadata, sort_keys=False))
    temporary.replace(output_dir / 'map.yaml')
    print(f'已保存多帧静态障碍地图：{output_dir / "map.pgm"} '
          f'({image.shape[1]} x {image.shape[0]}，占用 {np.count_nonzero(image == 0)} 格；'
          f'恢复 {added} 格稳定障碍，{stable_points} 个三维点通过多帧占用/扫空过滤)')


if __name__ == '__main__':
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser()
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--config', type=Path, default=root / 'config' / 'hardware.yaml')
    parser.add_argument('--database', type=Path)
    parser.add_argument('--pcd', type=Path)
    parser.add_argument('--timeout', type=float, default=60.0)
    args = parser.parse_args()
    config = yaml.safe_load(args.config.read_text())
    save(args.output_dir, args.database or args.output_dir / 'map.db',
         args.pcd or args.output_dir / 'map.pcd', config, args.timeout)
