#!/usr/bin/env python3
"""独立接收PC2原始图像，通过有界共享内存向本机RViz转发最新帧。"""
from g1_nav.paths import ROOT
import argparse
from array import array
import json
import math
import multiprocessing as mp
import os
from pathlib import Path
import signal
import time

import numpy as np

from g1_nav.camera.camera_control import ROOT, DISPLAY_TOPIC, load_config, camera_dds_uri
from g1_nav.configuration.common import dds_environment, require_dds


def environment(choice, domain, local, cyclone_uri=None):
    updated = dds_environment(choice, domain=domain, local_only=local, cyclone_uri=cyclone_uri)
    os.environ.clear()
    os.environ.update(updated)
    # Display traffic has lower CPU priority than odometry and velocity gates.
    os.nice(5)


def receive(config, storage, metadata, length, sequence, lock, stop):
    choice = config['dds']['camera']
    environment(choice, config['ros_domain_id'], False,
                camera_dds_uri(config) if choice == 'cyclonedds' else None)
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image
    rclpy.init()
    node = rclpy.create_node('g1_camera_network_receiver')
    subscription = None
    oversized_logged = False
    last_stamp = None
    last_accepted = -float('inf')
    best_offset = float('inf')
    max_gap, stall_count, last_stall = 0.0, 0, 0.0

    def on_image(message):
        nonlocal oversized_logged, last_stamp, last_accepted, best_offset
        nonlocal max_gap, stall_count, last_stall
        received = time.monotonic()
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        if stamp <= 0 or stamp == last_stamp:
            return
        if last_stamp is not None and stamp < last_stamp:
            if received - last_accepted < 2.0:
                return
            best_offset = float('inf')  # Source restart or a corrected PC2 clock.
        best_offset = min(best_offset, received - stamp)
        if received - stamp - best_offset > config['display_timeout']:
            return  # Discard delayed DDS backlog even when PC2 clocks differ.
        size = len(message.data)
        if size != message.step * message.height or not size or size > len(storage):
            if not oversized_logged:
                node.get_logger().error('忽略无效或超过 8 MiB 的相机帧，请检查采集分辨率')
                oversized_logged = True
            return
        gap = received-last_accepted if math.isfinite(last_accepted) else 0.0
        next_max = max(max_gap, gap)
        next_count = stall_count + (1 if gap > config['display_timeout'] else 0)
        next_stall = gap if gap > config['display_timeout'] else last_stall
        details = json.dumps(dict(width=message.width, height=message.height,
                                  step=message.step, encoding=message.encoding,
                                  is_bigendian=message.is_bigendian,
                                  frame_id=message.header.frame_id,
                                  sec=message.header.stamp.sec, nanosec=message.header.stamp.nanosec,
                                  size=size, received=received, receive_max_gap_s=next_max,
                                  receive_stall_count=next_count, receive_last_stall_s=next_stall),
                             separators=(',', ':')).encode()
        if len(details) > len(metadata) or not lock.acquire(False):
            return  # Never let a slow local publisher block remote DDS reception.
        try:
            np.frombuffer(storage, dtype=np.uint8, count=size)[:] = np.frombuffer(message.data, dtype=np.uint8)
            metadata[:len(details)] = details
            length.value = len(details)
            sequence.value += 1
            last_stamp, last_accepted = stamp, received
            max_gap, stall_count, last_stall = next_max, next_count, next_stall
        finally:
            lock.release()

    try:
        while rclpy.ok() and not stop.is_set():
            if subscription is None:
                topic = config['image_topic']
                if topic == 'auto':
                    topics = [name for name, types in node.get_topic_names_and_types()
                              if 'sensor_msgs/msg/Image' in types and name.endswith('/color/image_raw')]
                    if len(topics) == 1:
                        topic = topics[0]
                    elif len(topics) > 1:
                        raise RuntimeError('多个彩色图像话题，请在 camera.yaml 指定 image_topic')
                if topic != 'auto':
                    subscription = node.create_subscription(
                        Image, topic, on_image, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
            rclpy.spin_once(node, timeout_sec=0.05)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def publish(config, domain, storage, metadata, length, sequence, lock, stop):
    # Match both the navigation middleware and its localhost discovery setting.
    environment(config['dds']['navigation'], domain, config['_display_local_only'])
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image
    from std_msgs.msg import String
    rclpy.init()
    node = rclpy.create_node('g1_camera_local_display')
    publisher = node.create_publisher(Image, DISPLAY_TOPIC,
                                     QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
    status_publisher = node.create_publisher(String, '/g1_camera/status', 1)
    last_sequence = 0
    last_received = None
    last_status = 0.0
    state = None
    started = time.monotonic()
    displayed_frames = 0
    last_counts = (0, 0, started)
    receive_stats = {}

    def tick():
        nonlocal last_sequence, last_received, last_status, state
        nonlocal displayed_frames, last_counts, receive_stats
        now = time.monotonic()
        message = None
        if sequence.value != last_sequence and lock.acquire(False):
            try:
                if length.value:
                    details = json.loads(bytes(metadata[:length.value]))
                    last_sequence = sequence.value
                    last_received = details['received']
                    receive_stats = {key: details.get(key, 0) for key in
                                     ('receive_max_gap_s', 'receive_stall_count', 'receive_last_stall_s')}
                    if 0 <= now - last_received <= config['display_timeout']:
                        message = Image()
                        for key in ('width', 'height', 'step', 'encoding', 'is_bigendian'):
                            setattr(message, key, details[key])
                        message.header.frame_id = details['frame_id']
                        message.header.stamp.sec = details['sec']
                        message.header.stamp.nanosec = details['nanosec']
                        message.data = array('B', np.frombuffer(storage, dtype=np.uint8,
                                                              count=details['size']).tobytes())
            finally:
                lock.release()
        if message is not None:
            publisher.publish(message)
            displayed_frames += 1
        age = None if last_received is None else now - last_received
        current = 'waiting' if age is None else 'streaming' if age <= config['display_timeout'] else 'stale'
        if current != state:
            if current == 'streaming':
                node.get_logger().info('相机画面已到达，独立接收并转发到本机 RViz')
            elif current == 'stale':
                node.get_logger().warning('相机停帧；停止转发旧图像，导航通信保持独立。查看 camera logs 排查采集端')
            state = current
        if now - last_status >= 1.0:
            elapsed = max(now-last_counts[2], 1e-6)
            status = String()
            status.data = json.dumps(dict(state=current, received_frames=last_sequence, age_s=age,
                                          displayed_frames=displayed_frames,
                                          receive_fps=(last_sequence-last_counts[0])/elapsed,
                                          display_fps=(displayed_frames-last_counts[1])/elapsed,
                                          receive_max_gap_s=max(receive_stats.get('receive_max_gap_s', 0), age or 0),
                                          receive_stall_count=receive_stats.get('receive_stall_count', 0)
                                              + (1 if current == 'stale' else 0),
                                          receive_last_stall_s=receive_stats.get('receive_last_stall_s', 0),
                                          topic=DISPLAY_TOPIC, waiting_s=now - started if age is None else 0))
            status_publisher.publish(status)
            last_counts = (last_sequence, displayed_frames, now)
            last_status = now

    node.create_timer(1 / config['display_max_fps'], tick)
    try:
        while rclpy.ok() and not stop.is_set():
            rclpy.spin_once(node, timeout_sec=0.05)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=ROOT / 'config/camera.yaml')
    parser.add_argument('--hardware-config', type=Path, default=ROOT / 'config/hardware.yaml')
    parser.add_argument('--navigation-domain', type=int)
    args = parser.parse_args()
    config = load_config(args.config, args.hardware_config)
    for choice in set(config['dds'].values()):
        require_dds(choice)
    print(f"相机 DDS：网络接收={config['dds']['camera']}，"
          f"本机显示={config['dds']['navigation']}；接收进程保持独立", flush=True)
    config['_display_local_only'] = os.environ.get('ROS_LOCALHOST_ONLY', '0') == '1'
    context = mp.get_context('spawn')
    storage, metadata = context.RawArray('B', 8 * 1024 * 1024), context.RawArray('B', 2048)
    length, sequence = context.RawValue('I', 0), context.RawValue('Q', 0)
    lock, stop = context.Lock(), context.Event()
    requested_stop = False

    def request_stop(*_):
        # Event.set() is not async-signal-safe: interrupting Event.wait() while
        # it holds the condition lock can deadlock shutdown.
        nonlocal requested_stop
        requested_stop = True

    signal.signal(signal.SIGTERM, request_stop)
    signal.signal(signal.SIGINT, request_stop)
    common = (storage, metadata, length, sequence, lock, stop)
    workers = [context.Process(target=receive, args=(config, *common)),
               context.Process(target=publish, args=(config,
                   args.navigation_domain if args.navigation_domain is not None else config['ros_domain_id'], *common))]
    try:
        for worker in workers:
            worker.start()
        while not requested_stop and not stop.wait(0.1):
            if requested_stop:
                break
            if any(worker.exitcode is not None for worker in workers):
                raise RuntimeError('相机显示子进程退出；导航继续运行，请检查相机接收日志')
    finally:
        stop.set()
        for worker in workers:
            if worker.pid is not None:
                worker.join(timeout=2)
                if worker.is_alive():
                    worker.terminate()
                    worker.join(timeout=2)
                if worker.is_alive():
                    worker.kill()
                    worker.join(timeout=1)


if __name__ == '__main__':
    main()
