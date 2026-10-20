#!/usr/bin/env python3
"""检查Nav2速度、传感器时效和刹停轨迹；仅在启用运动时调用G1高层接口。"""
import json
import math
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist, TwistStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from common import read_config_argument, validate_config, rotation_from_quaternion
from motion_safety import MotionSafety, pointcloud_xyz, ramp_rearmed_command

PROTECTION_REASONS = {
    'collision_stopping_distance': '当前速度或候选指令的制动扫掠接近实测障碍',
    'collision_release_wait': '近障停车后的短暂解除确认',
    'obstacle_geometry_stale': '用于避碰的点云几何已过期',
    'obstacle_geometry': '避碰点云与里程计尚未完成对齐',
}

def blocking_reasons(command, now, received, config):
    # 指令、里程计、去地面点云和地图定位必须全部有效且未超时。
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
        self.last_approved=(0.,0.,0.)
        self.last_approved_ros=None
        self.controller_received = -math.inf
        self.controller_zero = True
        self.safety = MotionSafety(config)
        self.marking_received = -math.inf
        self.marking_stamp = -math.inf
        self.last_valid_stamps = {}
        self.output_lock = threading.Lock()
        self.output_stop = threading.Event()
        self.safe_output = ((0.0, 0.0, 0.0), -math.inf)
        self.sdk_code = None
        self.output_thread = None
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
        self.input_metrics = {}
        self.status_publisher = self.create_publisher(String, '/g1_cmd_status', 10)
        # Gazebo consumes only approved output; this topic never invokes the SDK.
        self.safe_command_publisher = self.create_publisher(TwistStamped, '/cmd_vel_safe', 1)
        # 原始控制、平滑速度、里程计、两路过滤点云和定位共同组成停车条件。
        self.create_subscription(Twist, '/cmd_vel', self.on_command, 1)
        self.create_subscription(Twist, '/cmd_vel_nav', self.on_controller_command, 1)
        simulation = self.get_parameter('use_sim_time').value and config.get('simulation')
        sensor_qos = QoSProfile(depth=2 if simulation else 1, reliability=(
            ReliabilityPolicy.RELIABLE if simulation else ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(Odometry, '/odom', self.on_odom, sensor_qos)
        cloud_topic = self.declare_parameter('cloud_topic', '/livox/points').value
        # The isolated simulator offers reliable dense clouds. A best-effort
        # reader cannot request missing UDP fragments, even with a reliable
        # writer, and was intermittently tripping the unchanged freshness gate.
        cloud_qos = QoSProfile(depth=1, reliability=(ReliabilityPolicy.RELIABLE
            if simulation
            else ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(PointCloud2, cloud_topic, self.on_cloud, cloud_qos)
        self.create_subscription(PointCloud2, '/livox/obstacle_marking_points', self.on_marking, cloud_qos)
        self.create_subscription(PoseWithCovarianceStamped, '/localization_pose', self.on_localization, 1)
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
            client.SetTimeout(0.1)
            self.client = client
            self.output_thread = threading.Thread(target=self.send_loop, name='g1-velocity-watchdog', daemon=True)
            self.output_thread.start()
            self.get_logger().info('G1 速度接口已连接，等待有效的导航指令、点云、里程计和定位')
        else:
            self.get_logger().info('dry_run=true：只显示拟输出速度，不创建 G1 SDK 连接')
        # 20 Hz 更新输出，并持续执行超时检查。
        self.create_timer(0.05, self.tick)

    def mark(self, name):
        self.received[name] = time.monotonic()
        self.invalid_inputs.pop(name, None)
        self.observe_input(name, self.received[name])

    def observe_input(self, name, now):
        """Only counters/timestamps; evaluation never subscribes to full point clouds."""
        metric = self.input_metrics.setdefault(name, dict(count=0, last=now, max_gap=0.0))
        if metric['count']:
            metric['max_gap'] = max(metric['max_gap'], now-metric['last'])
        metric['count'] += 1
        metric['last'] = now

    def reject(self, name, reason):
        self.received[name] = -math.inf
        self.invalid_inputs[name] = reason
        self.set_output((0.0, 0.0, 0.0))

    def remember_stamp(self, name, stamp):
        self.stamps[name] = stamp.sec + stamp.nanosec * 1e-9

    def fresh_stamp(self, stamp, limit):
        age = self.get_clock().now().nanoseconds*1e-9 - (stamp.sec + stamp.nanosec*1e-9)
        return -0.2 <= age <= limit

    def advancing_stamp(self, name, stamp):
        value = stamp.sec + stamp.nanosec * 1e-9
        if value <= self.last_valid_stamps.get(name, -math.inf):
            return False
        self.last_valid_stamps[name] = value
        return True

    def set_output(self, output, checked_at=None):
        if not any(output):
            # A callback can send an immediate stop between output ticks.
            # The next acceleration ramp must start at that actual zero too.
            self.last_approved = (0.0, 0.0, 0.0)
            self.last_approved_ros = self.get_clock().now().nanoseconds * 1e-9
        with self.output_lock:
            self.safe_output = tuple(output), time.monotonic() if checked_at is None else checked_at

    def send_loop(self):
        # DDS callbacks, parsing, rendering and the ROS executor cannot keep a
        # previous nonzero velocity alive. A stalled gate expires independently.
        while not self.output_stop.is_set():
            started = time.monotonic()
            with self.output_lock:
                output, checked = self.safe_output
            if not 0 <= started - checked <= 0.15:
                output = (0.0, 0.0, 0.0)
            if self.sdk_code not in (None, 0):
                output = (0.0, 0.0, 0.0)
            try:
                self.sdk_code = self.client.SetVelocity(*output, duration=0.20)
            except Exception as error:
                self.sdk_code = 'exception'
                with self.output_lock:
                    self.safe_output = (0.0, 0.0, 0.0), -math.inf
                if started - self.last_sdk_log > 1.0:
                    self.get_logger().error(f'G1 SetVelocity 调用异常：{error}')
                    self.last_sdk_log = started
            self.output_stop.wait(max(0.0, 0.05 - (time.monotonic() - started)))

    def on_controller_command(self, msg):
        self.controller_received = time.monotonic()
        values = msg.linear.x, msg.linear.y, msg.angular.z
        if all(math.isfinite(value) for value in values):
            self.observe_input('controller', self.controller_received)
        self.controller_zero = not all(math.isfinite(v) for v in values) or not any(values)
        if self.controller_zero:
            # A Nav2 stop/failure must bypass the smoother's deceleration tail.
            self.set_output((0.0, 0.0, 0.0))

    def on_command(self, msg):
        self.command = (msg.linear.x, msg.linear.y, msg.angular.z)
        self.mark('cmd')

    def on_odom(self, msg):
        self.remember_stamp('odom', msg.header.stamp)
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        values = [p.x, p.y, p.z, q.x, q.y, q.z, q.w]
        if (msg.header.frame_id == 'odom' and msg.child_frame_id == 'base_link' and
                all(math.isfinite(x) for x in values) and sum(x*x for x in values[3:]) > 1e-12
                and self.fresh_stamp(msg.header.stamp, self.config['sensor_timeout']) and
                self.advancing_stamp('odom', msg.header.stamp)):
            self.mark('odom')
            self.safety.add_odometry(self.stamps['odom'], [p.x, p.y, p.z], rotation_from_quaternion(q))
            v = msg.twist.twist
            measured = (v.linear.x, v.linear.y, v.angular.z)
            self.measured_velocity = measured if all(math.isfinite(x) for x in measured) else None
            if self.measured_velocity is None:
                self.reject('odom', '实际速度包含 NaN/Inf')
        else:
            self.reject('odom', '位姿无效或消息时间戳超限')
            self.measured_velocity = None

    def on_cloud(self, msg):
        self.remember_stamp('cloud', msg.header.stamp)
        if (msg.header.frame_id == 'livox_frame' and msg.width*msg.height > 0
                and msg.point_step >= 12 and msg.row_step >= msg.width * msg.point_step
                and len(msg.data) >= msg.row_step * msg.height
                and self.fresh_stamp(msg.header.stamp, self.config['sensor_timeout']) and
                self.advancing_stamp('cloud', msg.header.stamp)):
            self.mark('cloud')
        else:
            self.reject('cloud', '点云为空、frame_id 不是 livox_frame 或消息时间戳超限')

    def on_marking(self, msg):
        try:
            if (msg.header.frame_id != 'livox_frame' or
                    not self.fresh_stamp(msg.header.stamp, self.config['sensor_timeout']) or
                    not self.advancing_stamp('marking', msg.header.stamp)):
                raise ValueError('障碍点云坐标系、时间戳或测量顺序无效')
            # An empty, well-formed marking cloud is valid free-space evidence.
            self.safety.add_cloud(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
                                  pointcloud_xyz(msg))
            self.marking_received = time.monotonic()
            self.observe_input('marking', self.marking_received)
            self.marking_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self.invalid_inputs.pop('marking', None)
        except (ValueError, TypeError, BufferError) as error:
            self.marking_received = -math.inf
            self.invalid_inputs['marking'] = str(error)
            self.set_output((0.0, 0.0, 0.0))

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
        ros_now = self.get_clock().now().nanoseconds * 1e-9
        # Check acquisition age again on every output tick, not only when a
        # queued callback happens to arrive and refreshes its receipt time.
        for name, limit in [('odom', self.config['sensor_timeout']),
                            ('cloud', self.config['sensor_timeout']),
                            ('localization', self.config['localization_timeout'])]:
            stamp = self.stamps[name]
            if stamp is None or not -0.2 <= ros_now - stamp <= limit:
                if name not in blocked:
                    blocked.append(name)
        if not 0 <= now - self.controller_received <= self.config['command_timeout']:
            blocked.append('controller')
        if (not 0 <= now - self.marking_received <= self.config['sensor_timeout'] or
                not -0.2 <= ros_now - self.marking_stamp <= self.config['sensor_timeout']):
            blocked.append('marking')
        guard_scale = 0.0
        if not blocked and not self.controller_zero:
            dt=.05 if self.last_approved_ros is None else ros_now-self.last_approved_ros
            output=ramp_rearmed_command(output,self.last_approved,dt,self.config)
            output, reason, guard_scale = self.safety.limit(output, self.measured_velocity, ros_now, now)
            if reason:
                blocked.append(reason)
        else:
            output = (0.0, 0.0, 0.0)
            self.safety.observation = {}  # No collision evaluation in this tick; do not report old geometry.
        if blocked:
            output = (0.0, 0.0, 0.0)
        if time.monotonic() - now > 0.10:
            blocked.append('control_processing_timeout')
            output = (0.0, 0.0, 0.0)
        self.last_approved=output;self.last_approved_ros=ros_now
        self.set_output(output, checked_at=now)
        approved = TwistStamped()
        approved.header.stamp = self.get_clock().now().to_msg()
        approved.header.frame_id = 'base_footprint'
        approved.twist.linear.x, approved.twist.linear.y, approved.twist.angular.z = output
        self.safe_command_publisher.publish(approved)
        code = self.sdk_code
        if self.client is not None:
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
            reasons = {name: self.invalid_inputs.get(name, PROTECTION_REASONS.get(name,
                       '输入过时、停车保护或接收时钟异常')) for name in blocked}
            if 'nonfinite_command' in blocked:
                reasons['nonfinite_command'] = '导航速度包含 NaN/Inf'
            mode = '拟输出' if self.dry_run else '实机请求'
            self.get_logger().info(
                f'{mode} state={state}, vx={output[0]:.3f}, vy={output[1]:.3f}, '
                f'yaw_rate={output[2]:.3f}；导航输入={self.command}；'
                f'停车原因={reasons}；SDK code={code}；'
                f'实际里程计速度={self.measured_velocity}；连续无明显运动={no_motion_s:.1f}s；'
                f'近障速度比例={guard_scale:.2f}')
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
                          collision_observation=self.safety.observation,
                          requested_without_motion_s=round(no_motion_s, 3),
                          low_motion_response=low_motion,
                          collision_guard_scale=guard_scale,
                          input_metrics={name: dict(count=metric['count'],
                              age_s=finite(now-metric['last']),
                              max_gap_s=finite(max(metric['max_gap'], now-metric['last'])))
                              for name, metric in self.input_metrics.items()},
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
            self.output_stop.set()
            if self.output_thread is not None:
                self.output_thread.join(timeout=1.0)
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
