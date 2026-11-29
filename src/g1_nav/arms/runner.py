"""One hardware arm experiment; reads feedback only for this process's lifetime."""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from nav_msgs.msg import Odometry
import yaml

from g1_nav.arms.hardware import HardwareArms
from g1_nav.arms.runtime import TRIAL
from g1_nav.bringup.session import active_session, process_identity, write_json
from g1_nav.configuration.common import validate_config
from g1_nav.paths import ROOT


class ArmDemoNode(Node):
    def __init__(self, directory):
        super().__init__('g1_arm_demo')
        self.config = yaml.safe_load((ROOT / 'config/hardware.yaml').read_text())
        validate_config(self.config, require_verified=True)
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize
        from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
        from g1_nav.robot.motion_safety import read_navigation_fsm
        ChannelFactoryInitialize(0, self.config['network_interface'])
        client = LocoClient()
        client.Init()
        client.SetTimeout(2.)
        fsm = read_navigation_fsm(client.GetFsmId)
        if fsm not in (500, 501):
            raise RuntimeError('工位动作使用 G1 常规运控（FSM 500/501）')
        self.measured_velocity = None
        self.received = {'odom': -math.inf}
        self.hardware = HardwareArms(self, directory)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)

    def on_odom(self, message):
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        if not -.2 <= self.get_clock().now().nanoseconds * 1e-9 - stamp <= self.config['sensor_timeout']:
            return
        position, velocity = message.pose.pose.position, message.twist.twist
        values = position.x, position.y, velocity.linear.x, velocity.linear.y, velocity.angular.z
        if all(math.isfinite(value) for value in values):
            self.hardware.odom_xy = values[:2]
            self.measured_velocity = values[2:]
            self.received['odom'] = time.monotonic()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('demo')
    parser.add_argument('--id', required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = None
    closed = False
    stopped = False

    def stop(*_):
        nonlocal stopped
        stopped = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    try:
        node = ArmDemoNode(args.output_dir)
        experiment = node.hardware.experiment
        deadline, started = time.monotonic() + 8., False
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.02)
            session = active_session(False)
            if session.get('id') != os.environ.get('G1_NAV_SESSION_ID') or session.get('phase') != 'running':
                stopped = True
            if stopped:
                if experiment.active:
                    experiment.stop('stopped', '停止测试')
                else:
                    break
            if not started and not experiment.ready_reason():
                experiment.start(args.demo, identifier=args.id)
                started = True
            if not started and time.monotonic() > deadline:
                raise RuntimeError(experiment.ready_reason())
            if started and not experiment.active:
                break
        node.hardware.close()
        closed = True
        status = experiment.snapshot()
        status.update(id=args.id, ready=True, result=status['result'] or 'stopped',
                      pid=os.getpid(), identity=process_identity(os.getpid()))
        write_json(TRIAL, status)
        print(json.dumps(status, ensure_ascii=False), flush=True)
    except Exception as error:
        write_json(TRIAL, dict(id=args.id, session_id=os.environ.get('G1_NAV_SESSION_ID'), demo=args.demo,
                              active=False, ready=True, result='interrupted', phase='finished', message=str(error)))
        raise
    finally:
        if node is not None:
            if not closed:
                node.hardware.close()
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
