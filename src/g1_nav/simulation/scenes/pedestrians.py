#!/usr/bin/env python3
"""常驻 ROS 节点控制仿真动态障碍；不反复创建 ign service 子进程。"""
import argparse
import math
import os
import signal
import sys
import time
from pathlib import Path
import xml.etree.ElementTree as ET

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

from g1_nav.simulation.scenes.lab_scene import get_scene
from g1_nav.simulation.scenes.pedestrian_routes import WanderRoute, walking_command, whole_map_graph


class Pedestrians(Node):
    def __init__(self, scene, behavior='yielding', seed=42, cache=None):
        super().__init__('simulation_pedestrians')
        if os.getenv('ROS_DOMAIN_ID') != '84' or not self.get_parameter('use_sim_time').value:
            raise RuntimeError('仿真行人仅允许 ROS_DOMAIN_ID=84、use_sim_time=true')
        self.people = []
        self.behavior = behavior
        self.robot = None
        self.robot_received = -math.inf
        self.robot_stamp = -math.inf
        self.previous_sim = None
        graph=None
        if any(p.get('wander',{}).get('full_map') for p in scene['people']):
            if cache is None:raise ValueError('305全图随机行走缺少仿真缓存路径')
            graph=whole_map_graph(ET.parse(Path(cache)/'lab.sdf').find('world'),Path(cache)/'actor_routes',scene)
        # Both person poses and this topic are world poses. FAST-LIO /odom
        # starts at the IMU origin and must never be compared to world positions.
        # This ground truth is used only to control synthetic pedestrians.
        self.create_subscription(Odometry, '/simulation/odometry', self.on_robot, qos_profile_sensor_data)
        for specification in scene['people']:
            person = dict(specification, pose=None, received=-math.inf, target=1, wait_until=0.)
            person.update(stamp=-math.inf,last_velocity=(0.,0.))
            if 'wander' in specification:
                route_graph=specification['wander']
                if route_graph.get('full_map'):
                    start=min(range(len(graph['nodes'])),key=lambda i:math.dist(graph['nodes'][i],specification['start']))
                    route_graph={**graph,'start':start}
                person['route']=WanderRoute(route_graph,seed+len(self.people)*101)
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
        self.get_logger().info(f"{scene['label']}：{len(self.people)} 个动态障碍；行为={behavior}，常驻话题控制")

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
        person['stamp'] = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9

    def on_robot(self, msg):
        p = msg.pose.pose.position
        if math.isfinite(p.x) and math.isfinite(p.y):
            self.robot = (p.x, p.y)
            self.robot_received = time.monotonic()
            self.robot_stamp = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9

    def tick(self):
        now = time.monotonic()
        sim = self.get_clock().now().nanoseconds*1e-9
        dt=0. if self.previous_sim is None else sim-self.previous_sim
        self.previous_sim=sim
        if sim > self.last_sim:
            self.advanced_at = now
        self.last_sim = sim
        for person in self.people:
            command = Twist()
            if (person['pose'] is not None and -.05<=sim-person['stamp'] <= .4
                    and now-self.advanced_at <= .3 and sim >= person['wait_until']
                    and (self.behavior != 'yielding' or
                         (self.robot is not None and -.05<=sim-self.robot_stamp <= .4))):
                x, y, yaw = person['pose']
                route=person.get('route')
                if route and not route.remaining:route.new_trip()
                target = route.target if route else person['waypoints'][person['target']]
                dx, dy = target[0]-x, target[1]-y
                distance = math.hypot(dx, dy)
                if distance <= .06:
                    if route:
                        if route.arrive():person['wait_until']=sim+route.pause
                    else:
                        person['target'] = (person['target']+1) % len(person['waypoints'])
                        person['wait_until'] = sim+person['pause']
                elif route:
                    linear,angular=walking_command(person['pose'],target,route.speed,person['last_velocity'],dt)
                    # Both proxies share the map; keep the existing G1 yielding distance.
                    if self.behavior=='yielding':
                        rx,ry=self.robot[0]-x,self.robot[1]-y
                        if math.hypot(rx,ry)<1.05 and linear*(math.cos(yaw)*rx+math.sin(yaw)*ry)>0:
                            linear=0.
                    command.linear.x=linear;command.angular.z=angular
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
            person['last_velocity']=(command.linear.x,command.angular.z)
            person['publisher'].publish(command)

    def stop(self):
        if rclpy.ok():
            for person in self.people:
                person['publisher'].publish(Twist())


def main():
    parser = argparse.ArgumentParser(description='仿真实验室行人')
    parser.add_argument('--scene', choices=['normal', 'complex','305'], default='normal')
    parser.add_argument('--seed',type=int,default=42)
    parser.add_argument('--cache',type=Path)
    parser.add_argument('--behavior', choices=['crossing', 'yielding'], default='yielding')
    args, ros_args = parser.parse_known_args()
    from rclpy.signals import SignalHandlerOptions
    stopping=[False]
    def request_stop(*_):stopping[0]=True
    signal.signal(signal.SIGINT,request_stop);signal.signal(signal.SIGTERM,request_stop)
    rclpy.init(args=ros_args,signal_handler_options=SignalHandlerOptions.NO)
    node = Pedestrians(get_scene(args.scene), args.behavior,args.seed,args.cache)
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
