#!/usr/bin/env python3
"""Export RTAB-Map's optimized, height-filtered map cloud after real mapping."""
import argparse
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from rtabmap_msgs.srv import PublishMap


def save(output, timeout):
    rclpy.init()
    node = Node('save_optimized_cloud')
    points = []
    def receive(msg):
        array = point_cloud2.read_points_numpy(msg, field_names=['x', 'y', 'z'], skip_nans=True).reshape(-1, 3)
        if len(array): points.append(array)
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(PointCloud2, '/rtabmap/cloud_map', receive, qos)
    client = node.create_client(PublishMap, '/rtabmap/publish_map')
    if client.wait_for_service(timeout_sec=5.0):
        request = PublishMap.Request()
        request.global_map, request.optimized, request.graph_only = True, True, False
        client.call_async(request)
    deadline = time.monotonic()+timeout
    try:
        while not points and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    if not points:
        raise RuntimeError('没有收到非空地图点云。请保留建图终端运行并检查 /rtabmap/cloud_map')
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


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--timeout', type=float, default=30.0)
    args = parser.parse_args()
    save(args.output, args.timeout)
