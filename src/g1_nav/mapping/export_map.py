#!/usr/bin/env python3
"""导出建图结果：在线 PCD+二维图、数据库离线二维图、纯 PCD 备用投影。"""
from g1_nav.paths import ROOT
import argparse
from contextlib import ExitStack
import hashlib
import json
import math
import os
import shutil
import sqlite3
import struct
import time
import tempfile
import zlib
from pathlib import Path
from typing import NamedTuple

import cv2
import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Pose
from nav_msgs.msg import OccupancyGrid
from nav_msgs.srv import GetMap
from rclpy.node import Node
from rtabmap_msgs.srv import GetMap2, GetNodeData
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from sensor_msgs_py import point_cloud2

from g1_nav.configuration.common import validate_config
from g1_nav.robot.motion_safety import inside_padded_polygon


def load_xyz(path):
    with path.open('rb') as stream:
        header = {}
        while True:
            line = stream.readline()
            if not line:
                raise ValueError('PCD lacks DATA header')
            parts = line.decode('ascii').strip().split()
            if parts and not parts[0].startswith('#'):
                header[parts[0].upper()] = parts[1:]
            if parts and parts[0].upper() == 'DATA':
                break
        fields = header['FIELDS']
        counts = [int(v) for v in header.get('COUNT', ['1'] * len(fields))]
        if any(count != 1 for count in counts):
            raise ValueError('PCD fields with COUNT > 1 are unsupported')
        indices = [fields.index(name) for name in ('x', 'y', 'z')]
        if header['DATA'][0] == 'ascii':
            data = np.loadtxt(stream, dtype=np.float32, ndmin=2)
            points = data[:, indices]
        elif header['DATA'][0] == 'binary':
            formats = []
            for kind, size in zip(header['TYPE'], header['SIZE']):
                formats.append({'F': 'f', 'I': 'i', 'U': 'u'}[kind] + str(size))
            dtype = np.dtype(list(zip(fields, formats)))
            data = np.fromfile(stream, dtype=dtype, count=int(header['POINTS'][0]))
            points = np.column_stack([data[name] for name in ('x', 'y', 'z')]).astype(np.float32)
        else:
            raise ValueError('PCD must be ascii or binary')
    points = points[np.all(np.isfinite(points), axis=1)]
    if len(points) < 100:
        raise ValueError('PCD has too few finite XYZ points')
    return points


def voxel_statistics(points, size, weights=None):
    """Keep population counts so incremental merges equal one-pass averaging."""
    key = np.floor(points / size).astype(np.int32)
    _, inverse = np.unique(key, axis=0, return_inverse=True)
    weights = np.ones(len(points), dtype=np.int64) if weights is None else weights
    sums = np.column_stack([np.bincount(inverse, weights=points[:, axis]*weights) for axis in range(3)])
    counts = np.bincount(inverse, weights=weights).astype(np.int64)
    return (sums / counts[:, None]).astype(np.float32), counts


def voxel_centroids(points, size):
    return voxel_statistics(points, size)[0]


def ground_plane(points):
    """Fit z=ax+by+c to low samples per 25 cm cell, tolerant of SLAM map tilt."""
    cells = np.floor(points[:, :2] / 0.25).astype(np.int32)
    _, inverse = np.unique(cells, axis=0, return_inverse=True)
    order = np.lexsort((points[:, 2], inverse))
    _, starts = np.unique(inverse[order], return_index=True)
    low = points[order[starts]]
    low = low[low[:, 2] <= np.percentile(low[:, 2], 65)]
    if len(low) < 30:
        return np.array([0.0, 0.0, float(np.percentile(points[:, 2], 5))])
    design = np.column_stack((low[:, :2], np.ones(len(low))))
    rng = np.random.default_rng(0)
    best = np.zeros(len(low), dtype=bool)
    for _ in range(300):
        sample = rng.choice(len(low), 3, replace=False)
        matrix = design[sample]
        if abs(np.linalg.det(matrix)) < 1e-5:
            continue
        plane = np.linalg.solve(matrix, low[sample, 2])
        if np.linalg.norm(plane[:2]) > 0.15:
            continue
        inliers = np.abs(design @ plane - low[:, 2]) < 0.06
        if inliers.sum() > best.sum():
            best = inliers
    if best.sum() < max(25, len(low) // 8):
        return np.array([0.0, 0.0, float(np.percentile(points[:, 2], 5))])
    return np.linalg.lstsq(design[best], low[best, 2], rcond=None)[0]


def project(points, resolution, min_height, max_height, voxel_size,
            noise_radius, noise_neighbors, padding, close_cells, inflate_cells):
    points = voxel_centroids(points, voxel_size)
    # Ground plane removes tilted floor returns before existential column projection.
    plane = ground_plane(points)
    if noise_neighbors > 1:
        distances, _ = cKDTree(points).query(points, k=noise_neighbors,
                                               distance_upper_bound=noise_radius, workers=1)
        points = points[np.isfinite(distances[:, -1])]
    if len(points) < 100:
        raise ValueError('Denoising left too few points; lower noise_neighbors')
    height = points[:, 2] - (points[:, :2] @ plane[:2] + plane[2])
    obstacle_points = points[(height >= min_height) & (height <= max_height)]
    if len(obstacle_points) < 20:
        raise ValueError('Too few obstacle points in the configured collision height range')
    lower = np.floor(points[:, :2].min(axis=0) - padding)
    upper = np.ceil(points[:, :2].max(axis=0) + padding)
    width, height = np.ceil((upper - lower) / resolution).astype(int)
    if width * height > 30_000_000:
        raise ValueError('PCD projection exceeds 30 million cells')
    grid = np.zeros((height, width), dtype=np.uint8)
    xy = np.floor((obstacle_points[:, :2] - lower) / resolution).astype(int)
    xy[:, 0] = np.clip(xy[:, 0], 0, width - 1)
    xy[:, 1] = np.clip(xy[:, 1], 0, height - 1)
    counts = np.zeros_like(grid, dtype=np.uint16)
    np.add.at(counts, (xy[:, 1], xy[:, 0]), 1)
    grid[counts > 0] = 1  # Existential Z projection: one supported point blocks its XY cell.

    # Remove only one-cell speckles with one point. A thin vertical table leg stays.
    n, labels, stats, _ = cv2.connectedComponentsWithStats(grid, connectivity=8)
    for label in range(1, n):
        if stats[label, cv2.CC_STAT_AREA] == 1:
            cell = labels == label
            if counts[cell].max() < 2:
                grid[cell] = 0
    if close_cells:
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * close_cells + 1,) * 2)
        grid = cv2.morphologyEx(grid, cv2.MORPH_CLOSE, kernel)
    if inflate_cells:
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * inflate_cells + 1,) * 2)
        grid = cv2.dilate(grid, kernel)

    envelope = np.zeros_like(grid)
    all_xy = np.floor((points[:, :2] - lower) / resolution).astype(np.int32)
    hull = cv2.convexHull(all_xy.reshape(-1, 1, 2))
    cv2.fillConvexPoly(envelope, hull, 1)
    image = np.full_like(grid, 205, dtype=np.uint8)  # ROS trinary unknown
    image[envelope != 0] = 254                    # free inside mapped envelope
    image[grid != 0] = 0                          # occupied wins over free/unknown
    return np.flipud(image), [float(lower[0]), float(lower[1]), 0.0], plane, len(obstacle_points)


def export_from_pcd(pcd, output_dir, config):
    settings = config['static_map']
    resolution = settings['resolution']
    image, origin, plane, n_obstacles = project(
        load_xyz(pcd), resolution, settings.get('min_height', config['obstacle_min_height']),
        settings.get('max_height', config['obstacle_max_height']), settings['voxel_size'],
        settings['noise_radius'], settings['noise_neighbors'], settings['padding'],
        settings['close_cells'], settings['inflate_cells'])
    output_dir.mkdir(parents=True, exist_ok=True)
    pgm = output_dir / 'map.pgm'
    yaml_path = output_dir / 'map.yaml'
    temporary = output_dir / 'map.pgm.tmp'
    with temporary.open('wb') as stream:
        stream.write(f'P5\n{image.shape[1]} {image.shape[0]}\n255\n'.encode())
        stream.write(image.tobytes())
    temporary.replace(pgm)
    metadata = dict(image='map.pgm', mode='trinary', resolution=float(resolution),
                    origin=origin, negate=0, occupied_thresh=0.65, free_thresh=0.196)
    temporary = output_dir / 'map.yaml.tmp'
    temporary.write_text(yaml.safe_dump(metadata, sort_keys=False))
    temporary.replace(yaml_path)
    occupied = int(np.count_nonzero(image == 0))
    known = int(np.count_nonzero(image != 205))
    print(f'静态地图：{pgm} ({image.shape[1]} x {image.shape[0]})，'
          f'占用 {occupied / known:.1%} 已知栅格（{occupied * resolution**2:.2f} m²），'
          f'碰撞高度内点数 {n_obstacles}，'
          f'地面 z={plane[0]:.3f}x+{plane[1]:.3f}y+{plane[2]:.3f} m')


def decode_scan(data):
    """Decode RTAB-Map's saved 3-D scan, including its sensor-to-base transform."""
    if data.laser_scan_compressed:
        blob = bytes(data.laser_scan_compressed)
        if len(blob) <= 12 or data.laser_scan_format not in range(5, 13):
            raise ValueError('关键帧没有受支持的三维扫描')
        cv_type = struct.unpack('<iii', blob[-12:])[2]
        channels = (cv_type >> 3) + 1
        if cv_type & 7 != 5 or channels < 3 or channels > 8:
            raise ValueError('关键帧扫描不是受支持的 XYZ float32 数据')
        packed = decode_saved_matrix(blob, cv_type, f'V{channels * 4}')
        points = packed.view('<f4').reshape(-1, channels)[:, :3]
    elif data.laser_scan.data:
        points = point_cloud2.read_points_numpy(
            data.laser_scan, field_names=['x', 'y', 'z'], skip_nans=True).reshape(-1, 3)
    else:
        raise ValueError('关键帧缺少原始三维扫描，未覆盖 PCD')
    transform = data.laser_scan_local_transform
    q, t = transform.rotation, transform.translation
    rotation = Rotation.from_quat([q.x, q.y, q.z, q.w])
    return points, rotation, np.array([t.x, t.y, t.z])


def export_cloud(output, timeout, config):
    # cloud_map is assembled from occupancy grids and loses points above
    # Grid/MaxObstacleHeight. Localization needs the original 3-D structure.
    rclpy.init()
    node = Node('save_optimized_cloud')
    assembled = np.empty((0, 3))
    populations = np.empty(0, dtype=np.int64)
    voxel = config['static_map']['voxel_size']
    footprint = np.asarray(config.get('body_footprint', config['footprint']))
    try:
        graph_service = find_service(node, 'rtabmap_msgs/srv/GetMap2', '/get_map_data2',
                                     min(timeout, 20.0))
        request = GetMap2.Request()
        request.global_map, request.optimized = True, True
        graph = call_service(node, GetMap2, graph_service, request, timeout).data.graph
        if not graph.poses_id or len(graph.poses_id) != len(graph.poses):
            raise RuntimeError('RTAB-Map 未返回有效的优化关键帧位姿')
        poses = {int(i): p for i, p in zip(graph.poses_id, graph.poses) if i > 0}
        ids = sorted(poses)
        data_service = find_service(node, 'rtabmap_msgs/srv/GetNodeData', '/get_node_data',
                                    min(timeout, 20.0))
        for offset in range(0, len(ids), 5):
            request = GetNodeData.Request()
            request.ids, request.scan = ids[offset:offset + 5], True
            nodes = call_service(node, GetNodeData, data_service, request, timeout).data
            if len(nodes) != len(request.ids) or {item.id for item in nodes} != set(request.ids):
                raise RuntimeError('RTAB-Map 未返回全部关键帧扫描，未覆盖 PCD')
            chunks = [assembled]
            counts = [populations]
            for item in nodes:
                points, local_rotation, translation = decode_scan(item.data)
                distance = np.linalg.norm(points, axis=1)
                valid = (np.isfinite(points).all(axis=1) &
                         (distance >= config['scan_min_range']) &
                         (distance <= config['scan_max_range']))
                body = local_rotation.apply(points[valid]) + translation
                if not np.isfinite(body).all():
                    raise ValueError('扫描外参或点坐标无效')
                own = ((body[:, 2] >= 0) & (body[:, 2] <= 1.40) &
                       inside_padded_polygon(body[:, :2], footprint, 0.0))
                pose = poses[item.id]
                q, p = pose.orientation, pose.position
                mapped = Rotation.from_quat([q.x, q.y, q.z, q.w]).apply(body[~own]) + [p.x, p.y, p.z]
                if not np.isfinite(mapped).all():
                    raise ValueError('优化关键帧位姿无效')
                chunks.append(mapped)
                counts.append(np.ones(len(mapped), dtype=np.int64))
            # Bound intermediate memory by the accumulated voxel map plus five scans.
            assembled, populations = voxel_statistics(
                np.concatenate(chunks), voxel, np.concatenate(counts))
            if offset % 100 == 0:
                print(f'三维点云：已处理 {min(offset + 5, len(ids))}/{len(ids)} 个关键帧', flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    if len(assembled) < 200:
        raise RuntimeError('原始关键帧扫描无法生成非空定位地图，未覆盖 PCD')
    output = output.expanduser()
    output.parent.mkdir(parents=True, exist_ok=True)
    header = '\n'.join(['# .PCD v0.7', 'VERSION 0.7', 'FIELDS x y z', 'SIZE 4 4 4',
                        'TYPE F F F', 'COUNT 1 1 1', f'WIDTH {len(assembled)}', 'HEIGHT 1',
                        'VIEWPOINT 0 0 0 1 0 0 0', f'POINTS {len(assembled)}', 'DATA ascii'])
    temporary = output.with_name(output.name + '.tmp')
    with temporary.open('w') as stream:
        stream.write(header + '\n')
        np.savetxt(stream, assembled, fmt='%.6f')
    temporary.replace(output)
    print(f'已保存 {len(assembled)} 个三维点（独立于二维障碍高度）：{output}')
    return poses


def decode_saved_matrix(blob, cv_type, dtype):
    """RTAB-Map compressData: zlib stream followed by rows/cols/OpenCV type.

    Format: upstream RTAB-Map 0.23.7 corelib/src/Compression.cpp.
    The 12-byte trailer is outside the compressed stream, not part of raw data.
    """
    if not blob or len(blob) <= 12:
        raise ValueError('数据库缺少已保存的优化地图/位姿，请正常结束建图后重试')
    rows, columns, actual_type = struct.unpack('<iii', blob[-12:])
    if rows <= 0 or columns <= 0 or rows * columns > 30_000_000 or actual_type != cv_type:
        raise ValueError('数据库优化缓存的矩阵尺寸或类型不受支持')
    decoder = zlib.decompressobj()
    expected_size = rows * columns * np.dtype(dtype).itemsize
    raw = decoder.decompress(blob[:-12], expected_size + 1)
    if (not decoder.eof or decoder.unused_data or decoder.unconsumed_tail
            or len(raw) != expected_size):
        raise ValueError('数据库优化缓存损坏或解压长度与矩阵尺寸不一致')
    return np.frombuffer(raw, dtype=dtype).reshape(rows, columns)


def get_saved_mapping_data(database):
    """Read shutdown caches without ROS/DDS initialization or sensor startup."""
    if not database.is_file():
        raise FileNotFoundError(f'找不到 RTAB-Map 数据库：{database}')
    with sqlite3.connect(database.resolve().as_uri() + '?mode=ro', uri=True) as connection:
        row = connection.execute(
            'SELECT opt_ids, opt_poses, opt_map, opt_map_x_min, opt_map_y_min, '
            'opt_map_resolution FROM Admin').fetchone()
    if row is None:
        raise ValueError('数据库没有已保存的优化地图')
    ids = decode_saved_matrix(row[0], 4, '<i4').ravel()  # CV_32SC1
    matrices = decode_saved_matrix(row[1], 5, '<f4')  # CV_32FC1, 12 floats per pose
    occupancy = decode_saved_matrix(row[2], 1, 'i1')  # CV_8SC1
    if (matrices.size != len(ids) * 12 or len(np.unique(ids)) != len(ids)
            or np.any(ids <= 0) or not np.all(np.isfinite(matrices))):
        raise ValueError('优化关键帧 ID 与位姿不匹配或位姿无效')
    if not all(value is not None and math.isfinite(value) for value in row[3:]) or row[5] <= 0:
        raise ValueError('数据库地图原点或分辨率无效')
    if not np.all(np.isin(occupancy, [-1, 0, 100])):
        raise ValueError('数据库地图包含不支持的占用值')
    poses = {}
    for node_id, matrix in zip(ids, matrices.reshape(-1, 3, 4)):
        rotation = matrix[:, :3]
        if (not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-3)
                or not np.isclose(np.linalg.det(rotation), 1, atol=1e-3)):
            raise ValueError(f'优化关键帧 {node_id} 的旋转无效')
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = map(float, matrix[:, 3])
        (pose.orientation.x, pose.orientation.y, pose.orientation.z,
         pose.orientation.w) = map(float, Rotation.from_matrix(rotation).as_quat())
        poses[int(node_id)] = pose
    blobs = read_local_grids(database, poses)
    missing = sorted(set(poses) - set(blobs))
    if missing:
        raise ValueError(f'数据库缺少 {len(missing)} 个关键帧栅格，未覆盖地图；示例 ID: {missing[:5]}')
    grid = OccupancyGrid()
    grid.header.frame_id = 'map'
    grid.info.height, grid.info.width = occupancy.shape
    grid.info.resolution = float(row[5])
    grid.info.origin.position.x, grid.info.origin.position.y = map(float, row[3:5])
    grid.info.origin.orientation.w = 1.0
    grid.data = occupancy.ravel().tolist()
    return grid, poses, blobs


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
    try:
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
    finally:
        node.destroy_client(client)


class LocalGridEvidence(NamedTuple):
    occupied: bytes
    free: bytes
    cell_size: float
    free_center_offset: tuple
    ground: bytes = b''
    level_rotation: tuple = (0.0, 0.0, 0.0, 1.0)
    stamp: float = 0.0


def local_grid_evidence(occupied, free, cell_size, original_rotation, ground=b'', stamp=0.0):
    """Decode the geometry of RTAB-Map's cached 3-D free cells.

    OctoMap::createCloud stores free cells at (center.x-half, center.y-half,
    center.z), then LocalGridMaker rotates them back into the base frame.
    Use the acquisition pose, not the subsequently optimized graph pose.
    Source: RTAB-Map 0.23.7 corelib/src/global_map/OctoMap.cpp and LocalGridMaker.cpp.
    """
    if (isinstance(cell_size, bool) or not isinstance(cell_size, (int, float))
            or not math.isfinite(cell_size) or cell_size <= 0):
        raise ValueError('关键帧缺少有效的三维栅格尺寸，未覆盖地图')
    roll, pitch, _ = original_rotation.as_euler('xyz')
    level_rotation = Rotation.from_euler('xyz', [roll, pitch, 0])
    offset = level_rotation.inv().apply([cell_size / 2, cell_size / 2, 0])
    return LocalGridEvidence(bytes(occupied or b''), bytes(free or b''), float(cell_size), tuple(offset),
                             bytes(ground or b''), tuple(level_rotation.as_quat()), float(stamp))


def read_local_grids(database, ids):
    if not database.is_file():
        raise FileNotFoundError(f'找不到 RTAB-Map 数据库：{database}')
    blobs = {}
    with sqlite3.connect(database.resolve().as_uri() + '?mode=ro', uri=True, timeout=5.0) as connection:
        for node_id in ids:
            row = connection.execute(
                'SELECT d.obstacle_cells, d.empty_cells, d.cell_size, n.pose, d.ground_cells, n.stamp '
                'FROM Data AS d JOIN Node AS n ON n.id=d.id WHERE d.id=?', (node_id,)).fetchone()
            if row and (row[0] or row[4]) and row[1]:
                matrix = np.frombuffer(row[3], dtype='<f4')
                if matrix.size != 12 or not np.isfinite(matrix).all():
                    raise ValueError(f'关键帧 {node_id} 的原始位姿无效，无法解释扫空栅格')
                rotation = matrix.reshape(3, 4)[:, :3]
                if (not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-3)
                        or not np.isclose(np.linalg.det(rotation), 1, atol=1e-3)):
                    raise ValueError(f'关键帧 {node_id} 的原始旋转无效')
                blobs[node_id] = local_grid_evidence(
                    row[0], row[1], row[2], Rotation.from_matrix(rotation), row[4], row[5])
    return blobs


def get_mapping_data(timeout, database, expected_poses=None):
    rclpy.init()
    node = Node('save_rtabmap_occupancy_map')
    try:
        graph_service = find_service(node, 'rtabmap_msgs/srv/GetMap2', '/get_map_data2',
                                     min(timeout, 20.0))
        request = GetMap2.Request()
        request.global_map = True
        request.optimized = True

        def graph_poses():
            graph = call_service(node, GetMap2, graph_service, request, timeout).data.graph
            if not graph.poses_id or len(graph.poses_id) != len(graph.poses):
                raise RuntimeError('RTAB-Map 未返回有效的优化关键帧位姿')
            return {int(i): p for i, p in zip(graph.poses_id, graph.poses) if i > 0}

        poses = graph_poses()
        if expected_poses is not None and poses != expected_poses:
            raise RuntimeError('导出期间优化位姿已变化，未覆盖地图；请让机器人站稳后重新运行 save')
        grid_service = find_service(node, 'nav_msgs/srv/GetMap', '/get_map', min(timeout, 20.0))
        grid = call_service(node, GetMap, grid_service, GetMap.Request(), timeout).map
        if graph_poses() != poses:
            raise RuntimeError('读取二维图期间优化位姿已变化，未覆盖地图；请让机器人站稳后重新运行 save')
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
                    if (item.data.grid_obstacles or item.data.grid_ground) and item.data.grid_empty_cells:
                        q = item.pose.orientation
                        blobs[item.id] = local_grid_evidence(
                            item.data.grid_obstacles, item.data.grid_empty_cells,
                            item.data.grid_cell_size,
                            Rotation.from_quat([q.x, q.y, q.z, q.w]),
                            item.data.grid_ground, item.stamp)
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


def traversed_footprint_cells(shape, origin, resolution, poses, footprint):
    """Cells intersecting known keyframe footprints, with raster quantization only.

    No path interpolation or navigation clearance is used. This mask only prevents
    new obstacle restoration; it never clears the original occupied/unknown map.
    """
    mask = np.zeros(shape, dtype=bool)
    vertices = np.column_stack((np.asarray(footprint, dtype=float),
                                np.zeros(len(footprint))))
    c, s = math.cos(origin[2]), math.sin(origin[2])
    map_rotation = np.array([[c, -s], [s, c]])
    margin = resolution * math.sqrt(2) / 2
    for pose in poses.values():
        q, p = pose.orientation, pose.position
        world = Rotation.from_quat([q.x, q.y, q.z, q.w]).apply(vertices)[:, :2] + [p.x, p.y]
        polygon = (world - origin[:2]) @ map_rotation
        lower = np.maximum(np.floor((polygon.min(axis=0) - margin) / resolution).astype(int), 0)
        upper = np.minimum(np.floor((polygon.max(axis=0) + margin) / resolution).astype(int),
                           [shape[1] - 1, shape[0] - 1])
        if np.any(lower > upper):
            continue
        columns, y_cells = np.meshgrid(np.arange(lower[0], upper[0] + 1),
                                      np.arange(lower[1], upper[1] + 1))
        centers = np.column_stack((columns.ravel(), y_cells.ravel())) * resolution + resolution / 2
        inside = np.zeros(len(centers), dtype=bool)
        near_edge = np.zeros(len(centers), dtype=bool)
        for a, b in zip(polygon, np.roll(polygon, -1, axis=0)):
            edge = b - a
            length_sq = edge @ edge
            if length_sq <= 1e-15:
                continue
            projection = np.clip((centers - a) @ edge / length_sq, 0, 1)
            near_edge |= np.sum((centers - a - projection[:, None] * edge) ** 2, axis=1) <= margin ** 2
            if abs(edge[1]) > 1e-15:
                crosses = (a[1] > centers[:, 1]) != (b[1] > centers[:, 1])
                inside ^= crosses & (centers[:, 0] < a[0] + (centers[:, 1] - a[1]) * edge[0] / edge[1])
        selected = inside | near_edge
        mask[shape[0] - 1 - y_cells.ravel()[selected], columns.ravel()[selected]] = True
    return mask


def decode_grid_points(blob, node_id):
    if not blob:
        return np.empty((0, 3), dtype=np.float32)
    raw = zlib.decompress(blob)
    if len(raw) % 12:
        raise ValueError(f'关键帧 {node_id} 的三维栅格不是 XYZ float32 数据')
    points = np.frombuffer(raw, dtype='<f4').reshape(-1, 3)
    if not np.isfinite(points).all():
        raise ValueError(f'关键帧 {node_id} 的三维栅格包含无效坐标')
    return points


def fit_local_ground(points):
    """Fit the nearby floor in the acquisition base frame, before map drift."""
    radius = np.linalg.norm(points[:, :2], axis=1)
    near = points[(radius >= 0.35) & (radius <= 3.5) & (np.abs(points[:, 2]) <= 0.35)]
    if len(near) < 50:
        return None
    # Balance samples spatially; vertical surfaces must not win on point density.
    _, inverse = np.unique(np.floor(near[:, :2] / 0.15).astype(np.int32),
                           axis=0, return_inverse=True)
    order = np.lexsort((near[:, 2], inverse))
    _, starts = np.unique(inverse[order], return_index=True)
    samples = near[order[starts]]
    if len(samples) < 30:
        return None
    design = np.column_stack((samples[:, :2], np.ones(len(samples))))
    rng = np.random.default_rng(0)
    best = np.zeros(len(samples), dtype=bool)
    max_slope = math.tan(math.radians(10))
    for _ in range(250):
        selection = rng.choice(len(samples), 3, replace=False)
        matrix = design[selection]
        if abs(np.linalg.det(matrix)) < 1e-6:
            continue
        plane = np.linalg.solve(matrix, samples[selection, 2])
        if abs(plane[2]) > 0.20 or np.linalg.norm(plane[:2]) > max_slope:
            continue
        inliers = np.abs(design @ plane - samples[:, 2]) < 0.03
        if inliers.sum() > best.sum():
            best = inliers
    if best.sum() < max(25, int(0.30 * len(samples))):
        return None
    plane = np.linalg.lstsq(design[best], samples[best, 2], rcond=None)[0]
    if (abs(plane[2]) > 0.20 or np.linalg.norm(plane[:2]) > max_slope
            or np.min(np.ptp(samples[best, :2], axis=0)) < 0.50):
        return None
    return plane


def point_cell_ids(points, shape, origin, resolution):
    if not len(points):
        return np.empty(0, dtype=np.int64)
    c, s = math.cos(origin[2]), math.sin(origin[2])
    delta = points[:, :2] - origin[:2]
    columns = np.floor((c * delta[:, 0] + s * delta[:, 1]) / resolution).astype(int)
    rows = shape[0] - 1 - np.floor((-s * delta[:, 0] + c * delta[:, 1]) / resolution).astype(int)
    inside = (columns >= 0) & (columns < shape[1]) & (rows >= 0) & (rows < shape[0])
    return np.unique(rows[inside] * shape[1] + columns[inside])


def voxel_representatives(points, size):
    """Keep observed endpoints rather than inventing averaged obstacle positions."""
    if not len(points):
        return np.empty((0, 3), dtype=np.float64)
    _, indices = np.unique(np.floor(points / size).astype(np.int64),
                           axis=0, return_index=True)
    return points[indices]


class OccupancyStats(NamedTuple):
    added: int
    stable_points: int
    excluded: int
    cleared: int
    frames: int
    usable_frames: int


def refine_static_occupancy(image, origin, resolution, poses, grids,
                            min_height, max_height, match_distance, min_observations,
                            min_occupancy_ratio, footprint, *, candidate_voxel_size=0.04,
                            min_observation_baseline=0.30, clearing_confirmations=3):
    """Reclassify native grid observations using each frame's measured floor.

    Legacy occupied cells are retained unless multiple measured-ground/free
    observations disprove them, with no surviving obstacle at that column.
    Unknown observations never count as free and component size is not used.
    """
    if (not math.isfinite(match_distance) or match_distance <= 0
            or not math.isfinite(candidate_voxel_size) or candidate_voxel_size <= 0
            or min_observations < 2 or min_height >= max_height
            or not 0 <= min_occupancy_ratio <= 1 or min_observation_baseline <= 0
            or clearing_confirmations < 2):
        raise ValueError('观测匹配距离、关键帧观测次数、占用比例或障碍高度范围无效')
    planes, pending = {}, []
    candidates = np.empty((0, 3))
    unverified = np.zeros(image.shape, dtype=np.uint8)
    ground_tolerance = min(0.04, min_height / 2)
    for node_id, pose in sorted(poses.items()):
        grid = grids[node_id]
        measured = np.concatenate((decode_grid_points(grid.occupied, node_id),
                                   decode_grid_points(grid.ground, node_id)))
        plane = fit_local_ground(measured)
        q, p = pose.orientation, pose.position
        rotation = Rotation.from_quat([q.x, q.y, q.z, q.w])
        if plane is None:
            # An unverified view may protect an old obstacle, but cannot clear it.
            world = rotation.apply(decode_grid_points(grid.occupied, node_id)) + [p.x, p.y, p.z]
            unverified.flat[point_cell_ids(world, image.shape, origin, resolution)] = 1
            continue
        planes[node_id] = plane
        height = measured[:, 2] - measured[:, :2] @ plane[:2] - plane[2]
        own = inside_padded_polygon(measured[:, :2], np.asarray(footprint), 0.0)
        obstacle = measured[(height >= min_height - 1e-6) &
                            (height <= max_height + 1e-6) & ~own]
        pending.append(rotation.apply(obstacle) + [p.x, p.y, p.z])
        if len(pending) >= 50:
            candidates = voxel_representatives(np.concatenate([candidates] + pending),
                                                candidate_voxel_size)
            pending.clear()
    if not planes:
        raise RuntimeError('关键帧没有足够地面观测，未覆盖地图；请补扫附近地面后重试')
    if len(planes) < 0.8 * len(poses):
        raise RuntimeError(f'仅 {len(planes)}/{len(poses)} 帧可可靠确认地面，未覆盖地图；'
                           '请补扫附近地面，避免将不可靠高度用于障碍清理')
    if pending:
        candidates = voxel_representatives(np.concatenate([candidates] + pending),
                                            candidate_voxel_size)
    support = np.zeros(len(candidates), dtype=np.uint32)
    cleared = np.zeros_like(support)
    later_clear = np.zeros_like(support)
    first_view = np.full((len(candidates), 2), np.nan)
    diverse_view = np.zeros(len(candidates), dtype=bool)
    floor_votes = np.zeros(image.size, dtype=np.uint32)
    floor_first = np.full((image.size, 2), np.nan)
    floor_diverse = np.zeros(image.size, dtype=bool)
    candidate_tree = cKDTree(candidates)
    for node_id, pose in sorted(poses.items()):
        if node_id not in planes:
            continue
        grid, plane = grids[node_id], planes[node_id]
        measured = np.concatenate((decode_grid_points(grid.occupied, node_id),
                                   decode_grid_points(grid.ground, node_id)))
        height = measured[:, 2] - measured[:, :2] @ plane[:2] - plane[2]
        q, p = pose.orientation, pose.position
        rotation = Rotation.from_quat([q.x, q.y, q.z, q.w])
        position = np.array([p.x, p.y, p.z])
        view = position[:2]
        floor = rotation.apply(measured[np.abs(height) <= ground_tolerance]) + position
        cells = point_cell_ids(floor, image.shape, origin, resolution)
        floor_votes[cells] += 1
        first = ~np.isfinite(floor_first[cells, 0])
        floor_first[cells[first]] = view
        floor_diverse[cells] |= np.linalg.norm(floor_first[cells] - view, axis=1) >= min_observation_baseline
        free = decode_grid_points(grid.free, node_id) + grid.free_center_offset
        lower, upper = measured.min(axis=0), measured.max(axis=0)
        if len(free):
            lower = np.minimum(lower, free.min(axis=0))
            upper = np.maximum(upper, free.max(axis=0))
        center = rotation.apply((lower + upper) / 2) + position
        radius = np.linalg.norm(upper - lower) / 2 + match_distance
        # Bound work by this observation's coverage, independent of total map area.
        indices = np.asarray(candidate_tree.query_ball_point(center, radius), dtype=np.int64)
        if not len(indices):
            continue
        body = rotation.inv().apply(candidates[indices] - position)
        body_height = body[:, 2] - body[:, :2] @ plane[:2] - plane[2]
        distance, nearest = cKDTree(measured).query(body, distance_upper_bound=match_distance, workers=1)
        matched = np.isfinite(distance)
        observed_height = np.full(len(indices), np.nan)
        observed_height[matched] = height[nearest[matched]]
        # A farther obstacle cannot override the closest measured floor return.
        occupied = (matched & (observed_height >= min_height - 1e-6) &
                    (observed_height <= max_height + 1e-6) &
                    (body_height >= min_height - 1e-6) & (body_height <= max_height + 1e-6))
        observed_ground = matched & (np.abs(observed_height) <= ground_tolerance)
        empty = np.zeros(len(indices), dtype=bool)
        if len(free):
            level = Rotation.from_quat(grid.level_rotation)
            free_distance, _ = cKDTree(level.apply(free)).query(
                level.apply(body), p=np.inf,
                distance_upper_bound=grid.cell_size * (0.5 - 1e-4), workers=1)
            empty = np.isfinite(free_distance)
        empty = (empty | observed_ground) & ~occupied
        occupied_ids, free_ids = indices[occupied], indices[empty]
        support[occupied_ids] += 1
        cleared[free_ids] += 1
        later_clear[occupied_ids] = 0
        later_clear[free_ids] += 1
        first = ~np.isfinite(first_view[occupied_ids, 0])
        first_view[occupied_ids[first]] = view
        diverse_view[occupied_ids] |= np.linalg.norm(first_view[occupied_ids] - view, axis=1) >= min_observation_baseline
    occupancy_ratio = support / np.maximum(support + cleared, 1)
    disproved = ((later_clear >= clearing_confirmations) |
                 ((cleared >= clearing_confirmations) & (occupancy_ratio < min_occupancy_ratio)))
    stable = ((support >= min_observations) & diverse_view &
              (occupancy_ratio >= min_occupancy_ratio) & ~disproved)
    occupied_cells = point_cell_ids(candidates[stable], image.shape, origin, resolution)
    traversed = traversed_footprint_cells(image.shape, origin, resolution, poses, footprint)
    excluded = traversed.flat[occupied_cells]
    accepted = np.zeros(image.shape, dtype=np.uint8)
    accepted.flat[occupied_cells[~excluded]] = 1
    survivors = unverified.copy()
    survivors.flat[point_cell_ids(candidates[(support > 0) & ~disproved], image.shape, origin, resolution)] = 1
    protected = cv2.dilate(survivors, np.ones((3, 3), dtype=np.uint8)).astype(bool)
    contradicted = np.zeros(image.shape, dtype=bool)
    contradicted.flat[point_cell_ids(candidates[(support > 0) & disproved], image.shape, origin, resolution)] = True
    measured_floor = ((floor_votes >= clearing_confirmations) & floor_diverse).reshape(image.shape)
    remove = (image == 0) & (measured_floor | contradicted) & ~protected
    image[remove] = 254
    before = np.count_nonzero(image == 0)
    image[accepted != 0] = 0
    return OccupancyStats(int(np.count_nonzero(image == 0) - before), int(stable.sum()),
                          int(excluded.sum()), int(remove.sum()), len(poses), len(planes))


def map_review_signature(shape, origin, resolution, poses, grids, min_height, max_height):
    """Bind manual confirmations to this recorded session and map geometry."""
    frames = []
    for node_id, pose in sorted(poses.items()):
        q, p = pose.orientation, pose.position
        rotation = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
        frames.append([int(node_id), round(grids[node_id].stamp, 6),
                       [round(v, 3) for v in (p.x, p.y, p.z)], rotation.round(4).tolist()])
    payload = [list(shape), np.round(origin, 7).tolist(), round(resolution, 9),
               min_height, max_height, frames]
    return hashlib.sha256(json.dumps(payload, separators=(',', ':')).encode()).hexdigest()


def apply_verified_free(image, origin, resolution, signature, previous, confirmed_points):
    """Clear only explicitly confirmed cells; never transfer them to another map."""
    stored = previous.get('g1_nav_verified_free', {})
    points = list(stored.get('points', [])) if stored.get('map_signature') == signature else []
    if stored and stored.get('map_signature') != signature:
        print('地图记录或坐标已变化，旧人工核对标记未应用。')
    points.extend(confirmed_points or [])
    if not points:
        return None
    points = np.asarray(points, dtype=float)
    if points.ndim != 2 or points.shape[1] != 2 or not np.isfinite(points).all():
        raise ValueError('人工确认空地坐标必须是有限的二维地图坐标')
    points = np.unique(points, axis=0)
    c, s = math.cos(origin[2]), math.sin(origin[2])
    delta = points - origin[:2]
    columns = np.floor((c * delta[:, 0] + s * delta[:, 1]) / resolution).astype(int)
    rows = image.shape[0] - 1 - np.floor((-s * delta[:, 0] + c * delta[:, 1]) / resolution).astype(int)
    if np.any((rows < 0) | (rows >= image.shape[0]) | (columns < 0) | (columns >= image.shape[1])):
        raise ValueError('人工确认坐标超出当前地图范围，未覆盖地图')
    if np.any(image[rows, columns] == 205):
        raise ValueError('人工确认坐标位于未探索区域，未覆盖地图')
    image[rows, columns] = 254
    print(f'应用 {len(np.unique(rows * image.shape[1] + columns))} 格人工确认空地；标记仅绑定当前地图记录。')
    return dict(map_signature=signature, points=points.tolist())


def export_occupancy(output_dir, database, pcd, config, timeout, offline=False, confirmed_free=None,
                     *, expected_poses=None):
    validate_config(config)
    settings = config['static_map']
    min_height = settings.get('min_height', config['obstacle_min_height'])
    max_height = settings.get('max_height', config['obstacle_max_height'])
    grid, poses, blobs = (get_saved_mapping_data(database) if offline
                         else get_mapping_data(timeout, database, expected_poses))
    image, origin, resolution = convert_grid(grid)
    yaml_path = output_dir / 'map.yaml'
    previous = yaml.safe_load(yaml_path.read_text()) if yaml_path.is_file() else {}
    signature = map_review_signature(image.shape, origin, resolution, poses, blobs,
                                     min_height, max_height)
    stats = refine_static_occupancy(
        image, origin, resolution, poses, blobs,
        min_height, max_height,
        settings['observation_match_distance'], settings['min_keyframe_observations'],
        settings['min_occupancy_ratio'], config.get('body_footprint', config['footprint']),
        candidate_voxel_size=settings['voxel_size'],
        min_observation_baseline=settings.get('min_observation_baseline', 0.30),
        clearing_confirmations=settings.get('clearing_confirmations', 3))
    verified = apply_verified_free(image, origin, resolution, signature, previous or {}, confirmed_free)
    output_dir.mkdir(parents=True, exist_ok=True)
    temporary = output_dir / 'map.pgm.tmp'
    with temporary.open('wb') as stream:
        stream.write(f'P5\n{image.shape[1]} {image.shape[0]}\n255\n'.encode())
        stream.write(image.tobytes())
    temporary.replace(output_dir / 'map.pgm')
    metadata = dict(image='map.pgm', mode='trinary', resolution=resolution,
                    origin=origin, negate=0, occupied_thresh=0.65, free_thresh=0.196)
    if verified:
        metadata['g1_nav_verified_free'] = verified
    temporary = output_dir / 'map.yaml.tmp'
    temporary.write_text(yaml.safe_dump(metadata, sort_keys=False))
    temporary.replace(output_dir / 'map.yaml')
    print(f'已保存多帧静态障碍地图：{output_dir / "map.pgm"} '
          f'({image.shape[1]} x {image.shape[0]}，占用 {np.count_nonzero(image == 0)} 格；'
          f'恢复 {stats.added} 格稳定障碍，清除 {stats.cleared} 格已被观测否定的旧占用；'
          f'{stats.stable_points} 个三维点通过过滤，局部地面确认 {stats.usable_frames}/{stats.frames} 帧；'
          f'跳过 {stats.excluded} 格关键帧机器人轮廓内的恢复点)')


def install_exports(files):
    """Prepare every result before replacement; roll back ordinary commit errors.

    Each rename stays on its destination filesystem. This is not a power-loss
    transaction across files, but a failed export/rename preserves the old set.
    """
    prepared, committed = [], []
    destinations = [destination.resolve() for _, destination in files]
    if len(set(destinations)) != len(destinations):
        raise ValueError('PCD、PGM 和 YAML 的输出路径不能相同')
    with ExitStack() as stack:
        for source, destination in files:
            destination = destination.resolve()
            destination.parent.mkdir(parents=True, exist_ok=True)
            stage = Path(stack.enter_context(tempfile.TemporaryDirectory(
                prefix='.g1-export-', dir=destination.parent)))
            ready, backup = stage / 'ready', stage / 'previous'
            shutil.copy2(source, ready)
            existed = destination.exists()
            if existed:
                shutil.copy2(destination, backup)
            prepared.append((ready, destination, backup, existed))
        try:
            for ready, destination, backup, existed in prepared:
                # Register before rename: SIGINT may arrive after the syscall
                # succeeds but before the next Python statement executes.
                committed.append((destination, backup, existed))
                os.replace(ready, destination)
        except BaseException:
            for destination, backup, existed in reversed(committed):
                if existed:
                    os.replace(backup, destination)
                else:
                    destination.unlink(missing_ok=True)
            raise


def main():
    root = ROOT
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=root / 'config' / 'hardware.yaml')
    parser.add_argument('--output-dir', type=Path, help='默认 maps/<map_name>/')
    parser.add_argument('--database', type=Path, help='默认输出目录中的 map.db')
    parser.add_argument('--pcd', type=Path, help='PCD 路径；在线导出为输出，纯 PCD 投影为输入')
    parser.add_argument('--timeout', type=float, default=60.0)
    parser.add_argument('--confirm-free', nargs=2, type=float, action='append', metavar=('X', 'Y'),
                        help='人工确认一个已知地图栅格为空地；仅用于 --offline，可重复传入')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--offline', action='store_true', help='从已关闭的数据库重新导出二维图')
    mode.add_argument('--from-pcd', action='store_true', help='只有 PCD 时的备用二维投影')
    mode.add_argument('--cloud-only', action='store_true', help='只导出优化后的三维 PCD')
    args = parser.parse_args()
    if args.confirm_free and not args.offline:
        parser.error('--confirm-free 需在建图正常结束后配合 --offline 使用')
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('--timeout 必须是正数')
    config = yaml.safe_load(args.config.expanduser().read_text())
    validate_config(config)
    output_dir = (args.output_dir or root / 'maps' / config['map_name']).expanduser()
    pcd = (args.pcd or output_dir / 'map.pcd').expanduser()
    database = (args.database or output_dir / 'map.db').expanduser()
    output_dir.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='.g1-export-', dir=output_dir) as name:
        staged = Path(name)
        # Retain map-bound manual confirmations during offline/online refinement.
        if (output_dir / 'map.yaml').is_file():
            shutil.copy2(output_dir / 'map.yaml', staged / 'map.yaml')
        files = []
        if args.from_pcd:
            export_from_pcd(pcd, staged, config)
        elif args.offline:
            export_occupancy(staged, database, pcd, config, args.timeout, offline=True,
                             confirmed_free=args.confirm_free)
        else:
            expected = export_cloud(staged / 'map.pcd', args.timeout, config)
            files.append((staged / 'map.pcd', pcd))
            if not args.cloud_only:
                export_occupancy(staged, database, staged / 'map.pcd', config, args.timeout,
                                 expected_poses=expected)
        if not args.cloud_only:
            files.extend((staged / filename, output_dir / filename)
                         for filename in ('map.pgm', 'map.yaml'))
        install_exports(files)
    print(f'导出完成：{output_dir}。')
    if not (args.from_pcd or args.offline):
        print('回到建图终端按一次 Ctrl+C，等待数据库保存完成。')


if __name__ == '__main__':
    main()
