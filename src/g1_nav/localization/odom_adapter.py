#!/usr/bin/env python3
"""将FAST-LIO传感器里程计转换为机器人导航里程计，并发布平面与机身TF。"""
import copy
import math
import signal
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from g1_nav.configuration.common import (base_pose, read_config_argument, rotation_from_rpy,
                    rotation_from_quaternion, quaternion_from_rotation)


def transform(parent, child, xyz, rotation, stamp):
    msg = TransformStamped()
    msg.header.stamp, msg.header.frame_id, msg.child_frame_id = stamp, parent, child
    msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = map(float, xyz)
    q = quaternion_from_rotation(rotation)
    msg.transform.rotation.x, msg.transform.rotation.y, msg.transform.rotation.z, msg.transform.rotation.w = map(float, q)
    return msg


class OdomAdapter(Node):
    def __init__(self, config):
        super().__init__('g1_odom_adapter')
        self.mount = rotation_from_rpy(config['mount_rpy_deg'])
        self.offset = np.asarray(config['imu_position_in_base'], dtype=float)
        self.sensor_timeout = float(config['sensor_timeout'])
        self.previous = None
        self.velocity = np.zeros(3)
        self.yaw_velocity = 0.0
        self.publisher = self.create_publisher(Odometry, '/odom', 20)
        self.static_tf = StaticTransformBroadcaster(self)
        self.dynamic_tf = TransformBroadcaster(self)
        stamp = self.get_clock().now().to_msg()
        self.static_tf.sendTransform([
            transform('odom', 'camera_init', self.offset, self.mount, stamp),
            transform('body', 'livox_frame', config['lidar_in_imu_translation'],
                      np.asarray(config['lidar_in_imu_rotation']).reshape(3, 3), stamp)])
        # The simulator's FAST-LIO writer is reliable. Losing this small pose
        # while dense clouds arrive also prevents time-aligned safety geometry
        # from advancing. Keep real sensor QoS unchanged; old stamps are still
        # rejected by on_odom rather than being replayed as fresh data.
        odom_qos = (QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE)
                    if self.get_parameter('use_sim_time').value and config.get('simulation')
                    else qos_profile_sensor_data)
        self.create_subscription(Odometry, '/Odometry', self.on_odom, odom_qos)

    def on_odom(self, raw):
        if raw.header.frame_id != 'camera_init' or raw.child_frame_id != 'body':
            self.get_logger().error('FAST-LIO 坐标系与已核对版本不同，请检查版本及其他 TF 发布者')
            return
        stamp = raw.header.stamp.sec + raw.header.stamp.nanosec*1e-9
        age = self.get_clock().now().nanoseconds*1e-9-stamp
        if (stamp <= 0 or not -0.2 <= age <= self.sensor_timeout or
                (self.previous is not None and stamp <= self.previous[0])):
            self.get_logger().warning('忽略时间异常、重复或倒序的 FAST-LIO 里程计',
                                      throttle_duration_sec=5.0)
            return
        try:
            raw_r = rotation_from_quaternion(raw.pose.pose.orientation)
        except ValueError:
            return
        raw_p = np.array([raw.pose.pose.position.x, raw.pose.pose.position.y, raw.pose.pose.position.z])
        position, rotation = base_pose(raw_p, raw_r, self.mount, self.offset)
        if not np.all(np.isfinite(position)):
            return
        yaw = math.atan2(rotation[1, 0], rotation[0, 0])
        if self.previous is not None:
            old_stamp, old_position, old_yaw = self.previous
            dt = stamp-old_stamp
            if 0.001 < dt < 0.5:
                alpha = dt/(0.30+dt)
                measured = rotation.T @ ((position-old_position)/dt)
                dyaw = math.atan2(math.sin(yaw-old_yaw), math.cos(yaw-old_yaw))/dt
                self.velocity += alpha*(measured-self.velocity)
                self.yaw_velocity += alpha*(dyaw-self.yaw_velocity)
            else:
                self.velocity[:] = 0.0
                self.yaw_velocity = 0.0
        self.previous = stamp, position.copy(), yaw
        msg = copy.deepcopy(raw)
        msg.header.frame_id, msg.child_frame_id = 'odom', 'base_link'
        msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z = map(float, position)
        q = quaternion_from_rotation(rotation)
        msg.pose.pose.orientation.x, msg.pose.pose.orientation.y, msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = map(float, q)
        cov = np.asarray(raw.pose.covariance, dtype=float).reshape(6, 6)
        # 基本协方差旋转；这是前端近似协方差，不作为标定精度承诺。
        j = np.zeros((6, 6))
        j[:3, :3] = j[3:, 3:] = self.mount
        cov = j @ cov @ j.T if np.all(np.isfinite(cov)) else np.eye(6)
        for i in range(6): cov[i, i] = max(cov[i, i], 0.01 if i < 3 else 0.02)
        msg.pose.covariance = cov.reshape(-1).tolist()
        msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.linear.z = map(float, self.velocity)
        msg.twist.twist.angular.x = msg.twist.twist.angular.y = 0.0
        msg.twist.twist.angular.z = float(self.yaw_velocity)
        msg.twist.covariance = (np.eye(6)*0.04).reshape(-1).tolist()
        # ROS 时间戳与原始点云保持一致，供 RTAB-Map 精确同步。
        self.publisher.publish(msg)
        flat_rotation = rotation_from_rpy([0.0, 0.0, math.degrees(yaw)])
        footprint_position = np.array([position[0], position[1], 0.0])
        # Preserve the full 6-DoF base pose while making the navigation chain literal:
        # map -> odom -> base_footprint -> base_link. FAST-LIO's raw sensor branch stays
        # odom -> camera_init -> body -> livox_frame, so no frame has two parents.
        footprint_to_base_position = flat_rotation.T @ (position-footprint_position)
        footprint_to_base_rotation = flat_rotation.T @ rotation
        self.dynamic_tf.sendTransform([
            transform('odom', 'base_footprint', footprint_position,
                      flat_rotation, raw.header.stamp),
            transform('base_footprint', 'base_link', footprint_to_base_position,
                      footprint_to_base_rotation, raw.header.stamp)])


if __name__ == '__main__':
    config, ros_args = read_config_argument()
    from rclpy.signals import SignalHandlerOptions
    stopping=False
    def request_stop(*_):
        global stopping
        stopping=True
    signal.signal(signal.SIGINT,request_stop);signal.signal(signal.SIGTERM,request_stop)
    # Finish any in-flight odometry callback before destroying DDS handles.
    # Normal pose, velocity, TF, filtering and QoS calculations are unchanged.
    rclpy.init(args=ros_args,signal_handler_options=SignalHandlerOptions.NO)
    node = OdomAdapter(config)
    try:
        while not stopping and rclpy.ok():rclpy.spin_once(node,timeout_sec=.05)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
