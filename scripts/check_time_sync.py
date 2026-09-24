#!/usr/bin/env python3
"""Read-only clock/latency check for live MID360, IMU and FAST-LIO stamps."""
import argparse
import shutil
import statistics
import subprocess
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from livox_ros_driver2.msg import CustomMsg
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry


class StampCheck(Node):
    def __init__(self):
        super().__init__('g1_stamp_check')
        self.samples = {'lidar': [], 'imu': [], 'odom': []}
        self.create_subscription(CustomMsg, '/livox/lidar',
                                 lambda m: self.add('lidar', m.header.stamp), qos_profile_sensor_data)
        self.create_subscription(Imu, '/livox/imu',
                                 lambda m: self.add('imu', m.header.stamp), qos_profile_sensor_data)
        self.create_subscription(Odometry, '/Odometry',
                                 lambda m: self.add('odom', m.header.stamp), qos_profile_sensor_data)

    def add(self, name, stamp):
        if len(self.samples[name]) < 100:
            now = self.get_clock().now().nanoseconds * 1e-9
            self.samples[name].append(now - (stamp.sec + stamp.nanosec * 1e-9))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--seconds', type=float, default=8.0)
    args = parser.parse_args()
    try:
        if shutil.which('chronyc'):
            result = subprocess.run(['chronyc', 'tracking'], capture_output=True, text=True, timeout=3)
            print('chronyc tracking:\n' + (result.stdout or result.stderr).strip())
        elif shutil.which('timedatectl'):
            result = subprocess.run(['timedatectl', 'show', '-p', 'NTPSynchronized'],
                                    capture_output=True, text=True, timeout=3)
            print('系统 NTP：' + (result.stdout or result.stderr).strip())
    except (OSError, subprocess.TimeoutExpired) as exc:
        print(f'无法读取系统 NTP 状态：{exc}')
    rclpy.init()
    node = StampCheck()
    end = time.monotonic() + args.seconds
    try:
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        for name, values in node.samples.items():
            if values:
                print(f'{name}: {len(values)} 帧，接收时刻减消息 stamp 的中位数 '
                      f'{statistics.median(values):+.3f} s，范围 '
                      f'[{min(values):+.3f}, {max(values):+.3f}] s')
            else:
                print(f'{name}: 未收到数据')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
