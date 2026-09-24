#!/usr/bin/env python3
"""将 Nav2 速度指令转给 G1 高层行走接口；默认仅模拟输出，不连接机器人。"""
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from common import read_config_argument, validate_config


def limited_command(command, now, received, config):
    # 指令、里程计、原始点云和地图定位必须全部有效且未超时。
    for name, limit in [('cmd', config['command_timeout']), ('odom', config['sensor_timeout']),
                        ('cloud', config['sensor_timeout']), ('localization', config['localization_timeout'])]:
        age = now-received[name]
        if not 0.0 <= age <= limit:
            return 0.0, 0.0, 0.0
    if not all(math.isfinite(value) for value in command):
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
        self.received = dict(cmd=-math.inf, odom=-math.inf, cloud=-math.inf, localization=-math.inf)
        self.client = None
        self.last_log = -math.inf
        self.last_output = None
        # 四路输入共同组成运动安全看门狗，任一路失效都会停下。
        self.create_subscription(Twist, '/cmd_vel', self.on_command, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/livox/points', self.on_cloud, qos_profile_sensor_data)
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

    def fresh_stamp(self, stamp, limit):
        age = self.get_clock().now().nanoseconds*1e-9 - (stamp.sec + stamp.nanosec*1e-9)
        return -0.2 <= age <= limit

    def on_command(self, msg):
        self.command = (msg.linear.x, msg.linear.y, msg.angular.z)
        self.mark('cmd')

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        values = [p.x, p.y, p.z, q.x, q.y, q.z, q.w]
        if (all(math.isfinite(x) for x in values) and sum(x*x for x in values[3:]) > 1e-12
                and self.fresh_stamp(msg.header.stamp, self.config['sensor_timeout'])):
            self.mark('odom')
        else:
            self.received['odom'] = -math.inf

    def on_cloud(self, msg):
        if (msg.header.frame_id == 'livox_frame' and msg.width*msg.height > 0
                and self.fresh_stamp(msg.header.stamp, self.config['sensor_timeout'])):
            self.mark('cloud')
        else:
            self.received['cloud'] = -math.inf

    def on_localization(self, msg):
        cov = msg.pose.covariance
        # 协方差对角线索引 0、7、35 分别对应 x、y 和 yaw。
        if (msg.header.frame_id == 'map' and
                self.fresh_stamp(msg.header.stamp, self.config['localization_timeout']) and
                all(math.isfinite(cov[i]) and 0.0 <= cov[i] < limit
                    for i, limit in [(0, 0.5), (7, 0.5), (35, 1.0)])):
            self.mark('localization')
        else:
            self.received['localization'] = -math.inf

    def tick(self):
        now = time.monotonic()
        output = limited_command(self.command, now, self.received, self.config)
        if self.client is not None:
            # 有限指令有效期；不调用起立、舞蹈、关节控制或运控模式切换。
            code = self.client.SetVelocity(*output, duration=0.30)
            if code != 0 and now-self.last_log > 1.0:
                self.get_logger().error(f'G1 SetVelocity 返回错误码：{code}')
                self.last_log = now
        elif output != self.last_output or now-self.last_log > 2.0:
            # 模拟模式只记录本应发送的速度和阻止运动的数据源。
            limits = dict(cmd=self.config['command_timeout'], odom=self.config['sensor_timeout'],
                          cloud=self.config['sensor_timeout'], localization=self.config['localization_timeout'])
            stale = [name for name in self.received if not 0 <= now-self.received[name] <= limits[name]]
            self.get_logger().info(f'拟输出 vx={output[0]:.3f}, vy={output[1]:.3f}, yaw_rate={output[2]:.3f}；缺失或超时={stale}')
            self.last_log = now
        self.last_output = output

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
