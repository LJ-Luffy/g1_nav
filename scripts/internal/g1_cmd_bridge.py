#!/usr/bin/env python3
"""将 Nav2 速度指令转给 G1 高层行走接口；默认仅模拟输出，不连接机器人。"""
import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from common import read_config_argument, validate_config


def blocking_reasons(command, now, received, config):
    # 指令、里程计、原始点云和地图定位必须全部有效且未超时。
    reasons = []
    for name, limit in [('cmd', config['command_timeout']), ('odom', config['sensor_timeout']),
                        ('cloud', config['sensor_timeout']), ('localization', config['localization_timeout'])]:
        age = now-received[name]
        if not 0.0 <= age <= limit:
            reasons.append(name)
    if not all(math.isfinite(value) for value in command):
        reasons.append('nonfinite_command')
    return reasons


def limited_command(command, now, received, config):
    if blocking_reasons(command, now, received, config):
        return 0.0, 0.0, 0.0
    return (max(-min(config['max_forward_speed'], 0.25), min(config['max_forward_speed'], command[0])),
            max(-config['max_lateral_speed'], min(config['max_lateral_speed'], command[1])),
            max(-config['max_yaw_speed'], min(config['max_yaw_speed'], command[2])))


class CommandBridge(Node):
    def __init__(self, config):
        super().__init__('g1_cmd_bridge')
        self.config = config
        # dry_run=true 时仍检查整条导航数据链，但不会加载 SDK 或连接 G1。
        self.dry_run = self.declare_parameter('dry_run', True).value
        self.command = (0.0, 0.0, 0.0)
        self.measured_velocity = None
        self.motionless_since = None
        self.received = dict(cmd=-math.inf, odom=-math.inf, cloud=-math.inf, localization=-math.inf)
        self.invalid_inputs = dict.fromkeys(self.received, '尚未收到有效消息')
        self.stamps = dict.fromkeys(('odom', 'cloud', 'localization'))
        self.client = None
        self.last_log = -math.inf
        self.last_log_key = None
        self.last_sdk_log = -math.inf
        self.last_status = -math.inf
        self.status_publisher = self.create_publisher(String, '/g1_cmd_status', 10)
        # 四路输入共同组成运动安全看门狗，任一路失效都会停下。
        self.create_subscription(Twist, '/cmd_vel', self.on_command, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        cloud_topic = self.declare_parameter('cloud_topic', '/livox/points').value
        self.create_subscription(PointCloud2, cloud_topic, self.on_cloud, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, '/localization_pose', self.on_localization, 10)
        if not self.dry_run:
            # 只有显式启用真实运动后才校验硬件并初始化宇树 SDK。
            validate_config(config, require_verified=True)
            from unitree_sdk2py.core.channel import ChannelFactoryInitialize
            from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
            ChannelFactoryInitialize(0, config['network_interface'])
            client = LocoClient()
            client.SetTimeout(2.0)
            client.Init()
            code, fsm = client.GetFsmId()
            # 仅接受允许调用速度接口的 G1 行走状态（FSM 500/501）。
            if code != 0 or fsm not in (500, 501):
                raise RuntimeError(f'G1 行走服务尚未就绪：code={code}, fsm={fsm}。需先确认本机固件接口和遥控器的行走状态')
            client.SetTimeout(0.2)
            self.client = client
            self.get_logger().info('G1 速度接口已连接，等待有效的导航指令、点云、里程计和定位')
        else:
            self.get_logger().info('dry_run=true：只显示拟输出速度，不创建 G1 SDK 连接')
        # 20 Hz 更新输出，并持续执行超时检查。
        self.create_timer(0.05, self.tick)

    def mark(self, name):
        self.received[name] = time.monotonic()
        self.invalid_inputs.pop(name, None)

    def reject(self, name, reason):
        self.received[name] = -math.inf
        self.invalid_inputs[name] = reason

    def remember_stamp(self, name, stamp):
        self.stamps[name] = stamp.sec + stamp.nanosec * 1e-9

    def fresh_stamp(self, stamp, limit):
        age = self.get_clock().now().nanoseconds*1e-9 - (stamp.sec + stamp.nanosec*1e-9)
        return -0.2 <= age <= limit

    def on_command(self, msg):
        self.command = (msg.linear.x, msg.linear.y, msg.angular.z)
        self.mark('cmd')

    def on_odom(self, msg):
        self.remember_stamp('odom', msg.header.stamp)
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        values = [p.x, p.y, p.z, q.x, q.y, q.z, q.w]
        if (all(math.isfinite(x) for x in values) and sum(x*x for x in values[3:]) > 1e-12
                and self.fresh_stamp(msg.header.stamp, self.config['sensor_timeout'])):
            self.mark('odom')
            v = msg.twist.twist
            measured = (v.linear.x, v.linear.y, v.angular.z)
            self.measured_velocity = measured if all(math.isfinite(x) for x in measured) else None
        else:
            self.reject('odom', '位姿无效或消息时间戳超限')
            self.measured_velocity = None

    def on_cloud(self, msg):
        self.remember_stamp('cloud', msg.header.stamp)
        if (msg.header.frame_id == 'livox_frame' and msg.width*msg.height > 0
                and self.fresh_stamp(msg.header.stamp, self.config['sensor_timeout'])):
            self.mark('cloud')
        else:
            self.reject('cloud', '点云为空、frame_id 不是 livox_frame 或消息时间戳超限')

    def on_localization(self, msg):
        self.remember_stamp('localization', msg.header.stamp)
        cov = msg.pose.covariance
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        values = [p.x, p.y, p.z, q.x, q.y, q.z, q.w]
        # 协方差对角线索引 0、7、35 分别对应 x、y 和 yaw。
        if (msg.header.frame_id == 'map' and
                all(math.isfinite(value) for value in values) and
                sum(value * value for value in values[3:]) > 1e-12 and
                self.fresh_stamp(msg.header.stamp, self.config['localization_timeout']) and
                all(math.isfinite(cov[i]) and 0.0 <= cov[i] < limit
                    for i, limit in [(0, 0.5), (7, 0.5), (35, 1.0)])):
            self.mark('localization')
        else:
            self.reject('localization', '位姿、协方差、map 坐标系或消息时间戳无效')

    def tick(self):
        now = time.monotonic()
        output = limited_command(self.command, now, self.received, self.config)
        blocked = blocking_reasons(self.command, now, self.received, self.config)
        code = None
        if self.client is not None:
            # 有限指令有效期；不调用起立、舞蹈、关节控制或运控模式切换。
            code = self.client.SetVelocity(*output, duration=0.30)
            if code != 0 and now-self.last_sdk_log > 1.0:
                self.get_logger().error(f'G1 SetVelocity 返回错误码：{code}')
                self.last_sdk_log = now
        state = ('sdk_error' if code not in (None, 0) else
                 'blocked' if blocked else 'commanding_motion' if any(output) else 'nav2_zero_command')
        requested_motion = math.hypot(*output[:2]) >= 0.02 or abs(output[2]) >= 0.03
        measured_motion = (self.measured_velocity is not None and
                           (math.hypot(*self.measured_velocity[:2]) >= 0.02 or
                            abs(self.measured_velocity[2]) >= 0.03))
        if (self.client is not None and code == 0 and not blocked and requested_motion and
                self.measured_velocity is not None and not measured_motion):
            if self.motionless_since is None:
                self.motionless_since = now
        else:
            self.motionless_since = None
        no_motion_s = 0.0 if self.motionless_since is None else now-self.motionless_since
        # Observe physical response without overriding obstacle avoidance speeds.
        # Stationary dry-run tests are not physical-response failures.
        low_motion = no_motion_s >= 3.0
        log_key = (state, tuple(blocked), code, low_motion)
        if log_key != self.last_log_key or now-self.last_log > 2.0:
            reasons = {name: self.invalid_inputs.get(name, '输入超时或接收时钟异常') for name in blocked}
            if 'nonfinite_command' in blocked:
                reasons['nonfinite_command'] = '导航速度包含 NaN/Inf'
            mode = '拟输出' if self.dry_run else '实机请求'
            self.get_logger().info(
                f'{mode} state={state}, vx={output[0]:.3f}, vy={output[1]:.3f}, '
                f'yaw_rate={output[2]:.3f}；导航输入={self.command}；'
                f'停车原因={reasons}；SDK code={code}；'
                f'实际里程计速度={self.measured_velocity}；连续无明显运动={no_motion_s:.1f}s')
            if low_motion:
                self.get_logger().warning('速度请求已接受但机器人无明显运动：检查局部障碍和低速行走响应')
            self.last_log = now
            self.last_log_key = log_key
        if now-self.last_status >= 0.5:
            ros_now = self.get_clock().now().nanoseconds * 1e-9
            finite = lambda value: round(value, 3) if math.isfinite(value) else None
            status = dict(mode='dry_run' if self.dry_run else 'hardware', state=state,
                          input=[finite(value) for value in self.command], output=list(output),
                          blocked=blocked, invalid_inputs=self.invalid_inputs.copy(),
                          measured_velocity=(list(self.measured_velocity)
                                             if self.measured_velocity is not None else None),
                          requested_without_motion_s=round(no_motion_s, 3),
                          low_motion_response=low_motion,
                          last_valid_age_s={name: finite(now-stamp) for name, stamp in self.received.items()},
                          stamp_age_s={name: finite(ros_now-stamp) if stamp is not None else None
                                       for name, stamp in self.stamps.items()}, sdk_return_code=code)
            msg = String()
            msg.data = json.dumps(status, ensure_ascii=False, allow_nan=False)
            self.status_publisher.publish(msg)
            self.last_status = now

    def stop(self):
        # 正常退出或 Ctrl+C 时再主动发送一次零速度。
        if self.client is not None:
            self.client.SetVelocity(0.0, 0.0, 0.0, duration=0.20)


if __name__ == '__main__':
    config, ros_args = read_config_argument()
    rclpy.init(args=ros_args)
    node = None
    try:
        node = CommandBridge(config)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            try: node.stop()
            finally: node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
