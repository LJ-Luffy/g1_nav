#!/usr/bin/env python3
"""导出建图结果：在线 PCD+二维图、数据库离线二维图、纯 PCD 备用投影。"""
import argparse
import math
import sqlite3
import struct
import time
import zlib
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Pose
from nav_msgs.msg import OccupancyGrid
from nav_msgs.srv import GetMap
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rtabmap_msgs.srv import PublishMap, GetMap2, GetNodeData
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

from common import validate_config

CLOUD_TOPIC = '/rtabmap/cloud_map'
PUBLISH_MAP_TYPE = 'rtabmap_msgs/srv/PublishMap'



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


def voxel_centroids(points, size):
    key = np.floor(points / size).astype(np.int32)
    _, index, inverse = np.unique(key, axis=0, return_index=True, return_inverse=True)
    sums = np.column_stack([np.bincount(inverse, weights=points[:, axis]) for axis in range(3)])
    counts = np.bincount(inverse)
    return (sums / counts[:, None]).astype(np.float32)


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
        load_xyz(pcd), resolution, config['obstacle_min_height'],
        config['obstacle_max_height'], settings['voxel_size'],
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


def find_publish_map_service(node, timeout):
    """Discover the PublishMap service instead of assuming /rtabmap/publish_map.

    RTAB-Map registers its services under <namespace>/<node_name>/<service>, so the
    node launched as namespace=rtabmap, name=rtabmap serves /rtabmap/rtabmap/publish_map
    while its topics stay on /rtabmap/*. The service type is unique to this service,
    so matching on the type also survives a renamed node or another RTAB-Map version.
    """
    deadline = time.monotonic()+timeout
    while True:
        names = sorted(name for name, types in node.get_service_names_and_types()
                       if PUBLISH_MAP_TYPE in types)
        if names:
            return names[0]
        if time.monotonic() >= deadline:
            return None
        rclpy.spin_once(node, timeout_sec=0.2)


def export_cloud(output, timeout):
    rclpy.init()
    node = Node('save_optimized_cloud')
    points = []

    def receive(msg):
        if msg.header.frame_id != 'map':
            return
        array = point_cloud2.read_points_numpy(msg, field_names=['x', 'y', 'z'], skip_nans=True).reshape(-1, 3)
        if len(array): points.append(array)
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    try:
        node.create_subscription(PointCloud2, CLOUD_TOPIC, receive, qos)
        service = find_publish_map_service(node, min(timeout, 20.0))
        if service is None:
            raise RuntimeError('未发现 RTAB-Map 的 PublishMap 服务。请确认建图节点仍在运行'
                               '（bash scripts/start.sh mapping）；若建图已结束，重新运行该命令'
                               '会从 maps/<map_name>/map.db 恢复地图，再执行本脚本即可')
        client = node.create_client(PublishMap, service)
        if not client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError(f'RTAB-Map {service} 暂不可用；请保持建图节点运行')
        print(f'已连接 RTAB-Map：{service}')

        # PublishMap returns successfully even when it sees no cloud_map subscribers.
        discovery_deadline = time.monotonic() + min(timeout, 10.0)
        while node.count_publishers(CLOUD_TOPIC) == 0 and time.monotonic() < discovery_deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        if node.count_publishers(CLOUD_TOPIC) == 0:
            raise RuntimeError(f'找不到 {CLOUD_TOPIC} 的发布者；请检查 RTAB-Map 建图节点及话题名称')

        request = PublishMap.Request()
        request.global_map, request.optimized, request.graph_only = True, True, False
        deadline = time.monotonic() + timeout
        for attempt in range(3):
            future = client.call_async(request)
            while not future.done() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.2)
            if not future.done():
                raise RuntimeError(f'{service} 在 {timeout:.0f} 秒内没有返回。建图节点可能仍在优化地图，'
                                   '可用 --timeout 加大等待；若持续无响应，请检查建图终端是否报错')
            if future.exception() is not None:
                raise RuntimeError(f'{service} 调用失败：{future.exception()}')

            # With latch=true, an unchanged map is not republished. Keep the cached
            # cloud, but allow an in-flight update to replace it before saving.
            cloud_deadline = min(deadline, time.monotonic() + (1.0 if points else 3.0))
            if attempt == 2 and not points:
                cloud_deadline = deadline
            while time.monotonic() < cloud_deadline:
                rclpy.spin_once(node, timeout_sec=0.2)
            if points:
                break
            if attempt < 2 and time.monotonic() < deadline:
                print(f'{CLOUD_TOPIC} 尚未收到新点云，重试 PublishMap ({attempt + 2}/3)')
    finally:
        node.destroy_node()
        rclpy.shutdown()
    if not points:
        raise RuntimeError(f'RTAB-Map 已响应，但 {CLOUD_TOPIC} 上没有非空点云。'
                           '请检查建图终端日志，以及 map.db 是否包含有效的扫描数据')
    array = points[-1]
    output = output.expanduser()
    output.parent.mkdir(parents=True, exist_ok=True)
    header = '\n'.join(['# .PCD v0.7', 'VERSION 0.7', 'FIELDS x y z', 'SIZE 4 4 4',
                        'TYPE F F F', 'COUNT 1 1 1', f'WIDTH {len(array)}', 'HEIGHT 1',
                        'VIEWPOINT 0 0 0 1 0 0 0', f'POINTS {len(array)}', 'DATA ascii'])
    with output.open('w') as stream:
        stream.write(header+'\n')
        np.savetxt(stream, array, fmt='%.6f')
    print(f'已保存 {len(array)} 个点：{output}')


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


def restore_persistent_obstacles(image, origin, resolution, points, poses, blobs,
                                 min_height, max_height, voxel_size, min_observations,
                                 min_occupancy_ratio, footprint):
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
    rows, columns = rows[inside], columns[inside]
    traversed = traversed_footprint_cells(image.shape, origin, resolution, poses, footprint)
    excluded = traversed[rows, columns]
    rejected_cells = len(np.unique(rows[excluded] * image.shape[1] + columns[excluded]))
    before = np.count_nonzero(image == 0)
    image[rows[~excluded], columns[~excluded]] = 0
    return (int(np.count_nonzero(image == 0) - before), int(np.count_nonzero(stable)),
            rejected_cells)


def export_occupancy(output_dir, database, pcd, config, timeout, offline=False):
    validate_config(config)
    settings = config['static_map']
    grid, poses, blobs = (get_saved_mapping_data(database) if offline
                         else get_mapping_data(timeout, database))
    image, origin, resolution = convert_grid(grid)
    added, stable_points, rejected_cells = restore_persistent_obstacles(
        image, origin, resolution, load_xyz(pcd), poses, blobs,
        config['obstacle_min_height'], config['obstacle_max_height'],
        settings['persistence_voxel_size'], settings['min_keyframe_observations'],
        settings['min_occupancy_ratio'], config['footprint'])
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
          f'恢复 {added} 格稳定障碍，{stable_points} 个三维点通过多帧占用/扫空过滤；'
          f'跳过 {rejected_cells} 格关键帧机器人轮廓内的恢复点)')


def main():
    root = Path(__file__).resolve().parents[2]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=root / 'config' / 'hardware.yaml')
    parser.add_argument('--output-dir', type=Path, help='默认 maps/<map_name>/')
    parser.add_argument('--database', type=Path, help='默认输出目录中的 map.db')
    parser.add_argument('--pcd', type=Path, help='PCD 路径；在线导出为输出，离线处理为输入')
    parser.add_argument('--timeout', type=float, default=60.0)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--offline', action='store_true', help='从已关闭的数据库重新导出二维图')
    mode.add_argument('--from-pcd', action='store_true', help='只有 PCD 时的备用二维投影')
    mode.add_argument('--cloud-only', action='store_true', help='只导出优化后的三维 PCD')
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('--timeout 必须是正数')
    config = yaml.safe_load(args.config.expanduser().read_text())
    validate_config(config)
    output_dir = (args.output_dir or root / 'maps' / config['map_name']).expanduser()
    pcd = (args.pcd or output_dir / 'map.pcd').expanduser()
    database = (args.database or output_dir / 'map.db').expanduser()
    if args.from_pcd:
        export_from_pcd(pcd, output_dir, config)
    elif args.offline:
        export_occupancy(output_dir, database, pcd, config, args.timeout, offline=True)
    else:
        export_cloud(pcd, args.timeout)
        if not args.cloud_only:
            export_occupancy(output_dir, database, pcd, config, args.timeout)
        print('导出完成。回到建图终端按一次 Ctrl+C，等待数据库保存完成。')


if __name__ == '__main__':
    main()
