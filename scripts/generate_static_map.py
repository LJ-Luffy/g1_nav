#!/usr/bin/env python3
"""Build a conservative XY occupancy projection from an optimized 3D PCD.

PCD has no free-space ray history. Cells inside the observed cloud's convex envelope
are treated as free unless an obstacle column is present; outside remains unknown.
"""
import argparse
from pathlib import Path

import cv2
import numpy as np
import yaml
from scipy.spatial import cKDTree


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


def generate(pcd, output_dir, config):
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


if __name__ == '__main__':
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', type=Path, default=root / 'config' / 'hardware.yaml')
    parser.add_argument('--pcd', type=Path)
    parser.add_argument('--output-dir', type=Path)
    args = parser.parse_args()
    config = yaml.safe_load(args.config.read_text())
    folder = args.output_dir or root / 'maps' / config['map_name']
    generate(args.pcd or folder / 'map.pcd', folder, config)
