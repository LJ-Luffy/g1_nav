#!/usr/bin/env python3
"""常驻 ROS 节点控制仿真行人；不反复创建 ign service 子进程。"""
import argparse
import math
import os
import signal
import sys
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

from lab_scene import get_scene


class Pedestrians(Node):
    def __init__(self, scene, behavior='yielding'):
        super().__init__('simulation_pedestrians')
        if os.getenv('ROS_DOMAIN_ID') != '84' or not self.get_parameter('use_sim_time').value:
            raise RuntimeError('仿真行人仅允许 ROS_DOMAIN_ID=84、use_sim_time=true')
        self.people = []
        self.behavior = behavior
        self.robot = None
        self.robot_received = -math.inf
        # Both person poses and this topic are world poses. FAST-LIO /odom
        # starts at the IMU origin and must never be compared to world positions.
        # This ground truth is used only to control synthetic pedestrians.
        self.create_subscription(Odometry, '/simulation/odometry', self.on_robot, qos_profile_sensor_data)
        for specification in scene['people']:
            person = dict(specification, pose=None, received=-math.inf, target=1, wait_until=0.)
            prefix = '/simulation/'+person['name']
            person['publisher'] = self.create_publisher(Twist, prefix+'/cmd_vel', 1)
            self.create_subscription(Odometry, prefix+'/odometry',
                                     lambda msg, p=person: self.on_pose(p, msg),
                                     qos_profile_sensor_data)
            self.people.append(person)
        # 使用墙钟检查接收是否中断；轨迹停留时间仍按仿真时钟计算。
        self.last_sim = -math.inf
        self.advanced_at = time.monotonic()
        self.create_timer(.1, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f"{scene['label']}：{len(self.people)} 名行人；行为={behavior}，常驻话题控制")

    @staticmethod
    def on_pose(person, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        values = (p.x, p.y, q.x, q.y, q.z, q.w)
        if not all(math.isfinite(v) for v in values):
            person['pose'] = None
            return
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        person['pose'] = (p.x, p.y, yaw)
        person['received'] = time.monotonic()

    def on_robot(self, msg):
        p = msg.pose.pose.position
        if math.isfinite(p.x) and math.isfinite(p.y):
            self.robot = (p.x, p.y)
            self.robot_received = time.monotonic()

    def tick(self):
        now = time.monotonic()
        sim = self.get_clock().now().nanoseconds*1e-9
        if sim > self.last_sim:
            self.advanced_at = now
        self.last_sim = sim
        for person in self.people:
            command = Twist()
            if (person['pose'] is not None and now-person['received'] <= .4
                    and now-self.advanced_at <= .3 and sim >= person['wait_until']
                    and (self.behavior != 'yielding' or
                         (self.robot is not None and now-self.robot_received <= .4))):
                x, y, yaw = person['pose']
                target = person['waypoints'][person['target']]
                dx, dy = target[0]-x, target[1]-y
                distance = math.hypot(dx, dy)
                if distance <= .06:
                    person['target'] = (person['target']+1) % len(person['waypoints'])
                    person['wait_until'] = sim+person['pause']
                else:
                    speed = min(person['speed'], 2.*distance)
                    vx, vy = speed*dx/distance, speed*dy/distance
                    # Ordinary pedestrians do not deliberately ram a stopped
                    # robot. Yield only near physical contact, not throughout
                    # the robot's navigation corridor. Truth is actor control
                    # only; the navigation stack still sees lidar observations.
                    if self.behavior == 'yielding':
                        rx, ry = self.robot[0]-x, self.robot[1]-y
                        # ~0.35 m padded robot radius + 0.28 m person + 0.12 m.
                        if math.hypot(rx, ry) < .75 and vx*rx+vy*ry > 0:
                            vx = vy = 0.
                    command.linear.x = vx*math.cos(yaw)+vy*math.sin(yaw)
                    command.linear.y = -vx*math.sin(yaw)+vy*math.cos(yaw)
                    turn=math.atan2(math.sin(math.atan2(dy,dx)-yaw),math.cos(math.atan2(dy,dx)-yaw))
                    command.angular.z=max(-1.2,min(1.2,2.*turn))
            person['publisher'].publish(command)

    def stop(self):
        if rclpy.ok():
            for person in self.people:
                person['publisher'].publish(Twist())


def main():
    parser = argparse.ArgumentParser(description='仿真实验室行人')
    parser.add_argument('--scene', choices=['normal', 'complex'], default='normal')
    parser.add_argument('--behavior', choices=['crossing', 'yielding'], default='yielding')
    args, ros_args = parser.parse_known_args()
    from rclpy.signals import SignalHandlerOptions
    stopping=[False]
    def request_stop(*_):stopping[0]=True
    signal.signal(signal.SIGINT,request_stop);signal.signal(signal.SIGTERM,request_stop)
    rclpy.init(args=ros_args,signal_handler_options=SignalHandlerOptions.NO)
    node = Pedestrians(get_scene(args.scene), args.behavior)
    try:
        while not stopping[0] and rclpy.ok():rclpy.spin_once(node,timeout_sec=.05)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
