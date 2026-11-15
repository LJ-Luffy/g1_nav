#!/usr/bin/env python3
"""只读宇树低状态，发布关节角供机器人显示和自身回波过滤。"""
import argparse
import math
import threading
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
import yaml


def boolean(value):
    text = str(value).lower()
    if text not in ('true', 'false'):
        raise argparse.ArgumentTypeError('必须是 true 或 false')
    return text == 'true'


def load_profile(path, requested=None):
    """读取并校验G1模型、关节映射和低状态反馈要求。"""
    document = yaml.safe_load(Path(path).read_text())
    if not isinstance(document, dict) or document.get('schema_version') != 1:
        raise ValueError('robot_models.yaml 的 schema_version 必须为 1')
    name = requested or document.get('active_profile')
    profiles = document.get('profiles', {})
    if name not in profiles:
        raise ValueError(f'没有机器人配置：{name}')
    profile = dict(profiles[name])
    profile['name'] = name

    joints = profile.get('joints')
    count = profile.get('expected_joint_count')
    if not isinstance(joints, list) or not isinstance(count, int) or len(joints) != count:
        raise ValueError(f'{name} 的 joints 数量必须等于 expected_joint_count')
    names = [joint.get('name') for joint in joints]
    indices = [joint.get('index') for joint in joints]
    if any(not isinstance(value, str) or not value for value in names) or len(set(names)) != count:
        raise ValueError(f'{name} 的关节名称必须是 {count} 个非空唯一字符串')
    if any(not isinstance(value, int) or value < 0 for value in indices) or len(set(indices)) != count:
        raise ValueError(f'{name} 的关节索引必须是 {count} 个非负唯一整数')
    if max(indices) >= count:
        raise ValueError(f'{name} 的关节索引超出 expected_joint_count')
    for key in ('expected_mode_machine', 'accepted_mode_pr'):
        values = profile.get(key)
        if not isinstance(values, list) or not values or any(not isinstance(value, int) for value in values):
            raise ValueError(f'{name} 的 {key} 必须是非空整数列表')
    for key in ('base_to_root_xyz', 'base_to_root_rpy_deg'):
        values = profile.get(key)
        if not isinstance(values, list) or len(values) != 3 or not all(
                isinstance(value, (int, float)) and math.isfinite(value) for value in values):
            raise ValueError(f'{name} 的 {key} 必须是三个有限数值')
    if not isinstance(profile.get('publish_rate_hz'), (int, float)) or profile['publish_rate_hz'] <= 0:
        raise ValueError(f'{name} 的 publish_rate_hz 必须为正数')
    if not isinstance(profile.get('feedback_timeout'), (int, float)) or profile['feedback_timeout'] <= 0:
        raise ValueError(f'{name} 的 feedback_timeout 必须为正数')
    return profile


class JointStateBridge(Node):
    """A read-only Unitree DDS subscriber with an explicit static fallback."""

    def __init__(self, hardware, profile, connect_dds):
        super().__init__('unitree_joint_state_bridge')
        self.profile = profile
        self.names = [joint['name'] for joint in profile['joints']]
        self.indices = [joint['index'] for joint in profile['joints']]
        self.timeout = float(profile['feedback_timeout'])
        self.publisher = self.create_publisher(JointState, '/joint_states', 10)
        status_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_publisher = self.create_publisher(String, '/robot_state_source', status_qos)
        self.lock = threading.Lock()
        self.latest = None
        self.latest_stamp = None
        self.generation = 0
        self.published_generation = -1
        self.last_valid = None
        self.last_any = None
        self.problem = None
        self.last_hold_publish = -math.inf
        self.last_wait_warning = -math.inf
        self.status_kind = None
        self.status_text = None
        self.last_status_publish = -math.inf
        self.subscriber = None
        self.crc = None

        self._set_status('STATIC', '等待 Unitree rt/lowstate，当前显示零位静态模型')
        self._publish_sample(([0.0] * len(self.names), [0.0] * len(self.names),
                              [0.0] * len(self.names)))
        if connect_dds:
            self._start_dds(hardware)
        else:
            self.get_logger().warning('enable_joint_feedback=false：不连接实机，RViz 仅显示零位静态模型')
        self.create_timer(1.0 / float(profile['publish_rate_hz']), self._tick)

    def _start_dds(self, hardware):
        try:
            # Imports and ChannelFactoryInitialize are deliberately absent in static mode.
            from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
            from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
            from unitree_sdk2py.utils.crc import CRC
            ChannelFactoryInitialize(0, hardware['network_interface'])
            self.crc = CRC()
            self.subscriber = ChannelSubscriber(self.profile['lowstate_topic'], LowState_)
            self.subscriber.Init(self._on_lowstate, 1)
            self.get_logger().info(
                f"只读订阅 {self.profile['lowstate_topic']}，不创建任何 Unitree 命令发布者")
        except Exception as error:
            self.problem = f'DDS 初始化失败：{error}'
            self.get_logger().error(self.problem + '；继续显示零位静态模型')

    def _on_lowstate(self, message):
        now = time.monotonic()
        received_stamp = self.get_clock().now().to_msg()
        try:
            if int(message.crc) != int(self.crc.Crc(message)):
                raise ValueError('CRC 校验失败')
            mode_machine = int(message.mode_machine)
            mode_pr = int(message.mode_pr)
            if mode_machine not in self.profile['expected_mode_machine']:
                raise ValueError(
                    f'mode_machine={mode_machine} 与模型期望 {self.profile["expected_mode_machine"]} 不符')
            if mode_pr not in self.profile['accepted_mode_pr']:
                raise ValueError(
                    f'mode_pr={mode_pr} 不是可直接映射到 URDF 的 PR 模式；拒绝把 A/B 电机角伪装成踝关节角')
            if len(message.motor_state) <= max(self.indices):
                raise ValueError('motor_state 长度不足')
            motors = [message.motor_state[index] for index in self.indices]
            sample = ([float(motor.q) for motor in motors],
                      [float(motor.dq) for motor in motors],
                      [float(motor.tau_est) for motor in motors])
            if not all(math.isfinite(value) for values in sample for value in values):
                raise ValueError('关节状态含 NaN 或 Inf')
        except Exception as error:
            with self.lock:
                self.last_any = now
                self.problem = str(error)
            return

        with self.lock:
            self.latest = sample
            self.latest_stamp = received_stamp
            self.generation += 1
            self.last_valid = now
            self.last_any = now
            self.problem = None
            self.latest_modes = (mode_machine, mode_pr)

    def _publish_sample(self, sample, stamp=None):
        message = JointState()
        # LowState has no synchronized acquisition time here. Preserve its
        # ROS receive time rather than making timer/processing delay look
        # like a later measured posture. Held real samples keep that stamp.
        message.header.stamp = stamp if stamp is not None else self.get_clock().now().to_msg()
        message.name = list(self.names)
        message.position = list(sample[0])
        message.velocity = list(sample[1])
        message.effort = list(sample[2])
        self.publisher.publish(message)

    def _set_status(self, kind, detail):
        text = f'{kind}: {detail}'
        now = time.monotonic()
        changed = text != self.status_text
        if not changed and now - self.last_status_publish < 1.0:
            return
        self.status_kind = kind
        self.status_text = text
        self.last_status_publish = now
        self.status_publisher.publish(String(data=text))
        if changed:
            if kind == 'REAL':
                self.get_logger().info(text)
            else:
                self.get_logger().warning(text)

    def _tick(self):
        now = time.monotonic()
        with self.lock:
            latest = self.latest
            latest_stamp = self.latest_stamp
            generation = self.generation
            last_valid = self.last_valid
            problem = self.problem
            modes = getattr(self, 'latest_modes', None)

        if latest is not None and generation != self.published_generation:
            self._publish_sample(latest, latest_stamp)
            self.published_generation = generation
        if problem is None and last_valid is not None and now - last_valid <= self.timeout:
            self._set_status('REAL',
                f'Unitree rt/lowstate，mode_machine={modes[0]}，mode_pr={modes[1]}')
            return

        # Before the first valid sample, show an explicitly STATIC zero pose.
        # A held real posture keeps its original time; it must not make stale
        # measurements look fresh to TF consumers.
        if now - self.last_hold_publish >= 1.0:
            held = latest if latest is not None else (
                [0.0] * len(self.names), [0.0] * len(self.names), [0.0] * len(self.names))
            self._publish_sample(held, latest_stamp)
            self.last_hold_publish = now
        if problem:
            self._set_status('STATIC' if latest is None else 'STALE', problem)
        elif last_valid is None:
            self._set_status('STATIC', '尚未收到兼容的 Unitree rt/lowstate，显示零位静态模型')
        else:
            self._set_status('STALE',
                f'Unitree rt/lowstate 已超过 {self.timeout:.1f}s，保持最后一次真实姿态')
        if now - self.last_wait_warning >= 10.0:
            self.get_logger().warning('当前不是实时步态；状态详情见 /robot_state_source')
            self.last_wait_warning = now

    def close_dds(self):
        if self.subscriber is not None:
            self.subscriber.Close()
            self.subscriber = None


def parse_arguments():
    parser = argparse.ArgumentParser()
    parser.add_argument('--hardware-config', required=True)
    parser.add_argument('--model-config', required=True)
    parser.add_argument('--profile')
    parser.add_argument('--connect-dds', type=boolean, default=True)
    args, ros_args = parser.parse_known_args()
    hardware = yaml.safe_load(Path(args.hardware_config).read_text())
    if not isinstance(hardware, dict) or not hardware.get('network_interface'):
        raise ValueError('hardware.yaml 缺少 network_interface')
    return args, ros_args, hardware, load_profile(args.model_config, args.profile)


def main():
    args, ros_args, hardware, profile = parse_arguments()
    rclpy.init(args=ros_args)
    node = JointStateBridge(hardware, profile, args.connect_dds)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.close_dds()
            node.destroy_node()
        except KeyboardInterrupt:
            # launch may deliver SIGINT while rclpy is already tearing down services.
            pass
        if rclpy.ok():
            try:
                rclpy.shutdown()
            except KeyboardInterrupt:
                pass


if __name__ == '__main__':
    main()
