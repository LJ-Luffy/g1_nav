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

CLOUD_TOPIC = '/rtabmap/cloud_map'
PUBLISH_MAP_TYPE = 'rtabmap_msgs/srv/PublishMap'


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


def save(output, timeout):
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


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--timeout', type=float, default=60.0)
    args = parser.parse_args()
    save(args.output, args.timeout)
