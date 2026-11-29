"""Run, inspect or stop a workstation demo in the active navigation session."""
import argparse
import json
import os
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from std_srvs.srv import Trigger

from g1_nav.arms.motion import DEMOS, PHASES
from g1_nav.arms.service import PREFIX, STATUS
from g1_nav.bringup.session import CACHE, active_session, read_json


def call(node, suffix):
    client = node.create_client(Trigger, PREFIX + '/' + suffix)
    if not client.wait_for_service(timeout_sec=2.):
        raise RuntimeError('当前导航会话未开启工位动作。仿真请选择 GR00T 控制器，实机使用常规运控。')
    future = client.call_async(Trigger.Request())
    rclpy.spin_until_future_complete(node, future, timeout_sec=3.)
    if not future.done():
        raise RuntimeError('未收到工位动作响应')
    result = future.result()
    if not result.success:
        raise RuntimeError(result.message)
    return result.message


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--simulation', action='store_true')
    commands = parser.add_subparsers(dest='command', required=True)
    commands.add_parser('run').add_argument('demo', choices=DEMOS)
    commands.add_parser('stop')
    commands.add_parser('status')
    args = parser.parse_args()
    session = active_session(args.simulation)
    if not session.get('running'):
        parser.exit(1, '请先启动导航\n')
    if not args.simulation and args.command in ('status', 'stop'):
        from g1_nav.arms.runtime import snapshot, stop
        print(json.dumps(snapshot(session['id']) if args.command == 'status' else stop(session['id']),
                         ensure_ascii=False, indent=2))
        return
    if args.simulation:
        from g1_nav.simulation.bridge import DDS_URI
        os.environ.update(ROS_DOMAIN_ID='84', ROS_LOCALHOST_ONLY='1', RMW_IMPLEMENTATION='rmw_cyclonedds_cpp',
                          CYCLONEDDS_URI=DDS_URI)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('g1_arm_demo_cli')
    status = {}

    def receive(message):
        value = json.loads(message.data)
        if value.get('session_id') == session['id']:
            status.update(value)

    node.create_subscription(String, STATUS, receive, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    try:
        if args.command == 'status':
            deadline = time.monotonic() + 2.
            while not status and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.2)
            if not status:
                raise RuntimeError('当前会话没有工位动作入口')
            print(json.dumps(status, ensure_ascii=False, indent=2))
        elif args.command == 'stop':
            print(call(node, 'stop'))
        else:
            if args.simulation:
                trial = json.loads(call(node, 'run/' + args.demo))
            else:
                from g1_nav.arms.runtime import launch
                trial = launch(args.demo, session)
            print(trial['label'], flush=True)
            phase = None
            deadline = time.monotonic() + 15.
            while True:
                try:
                    rclpy.spin_once(node, timeout_sec=.2)
                except KeyboardInterrupt:
                    if args.simulation:
                        print(call(node, 'stop'), flush=True)
                    else:
                        from g1_nav.arms.runtime import stop
                        print(stop(session['id'])['message'], flush=True)
                if not args.simulation:
                    from g1_nav.arms.runtime import snapshot
                    cached = snapshot(session['id'])
                    if cached.get('id') == trial['id'] and cached.get('result'):
                        status.update(cached)
                if status.get('id') == trial['id']:
                    if status['phase'] != phase:
                        phase = status['phase']
                        print(status.get('phase_label') or PHASES.get(phase, phase), flush=True)
                    if status.get('result'):
                        print(status['result'])
                        report = read_json(CACHE / session['id'] / 'arm_report.json')
                        if status.get('report') and report:
                            print(report['directory'] + '/report.html')
                        if status['result'] == 'interrupted':
                            raise SystemExit(1)
                        break
                    deadline = time.monotonic() + 6.
                if not active_session(args.simulation).get('running') or time.monotonic() > deadline:
                    raise RuntimeError('工位动作会话已结束')
    except RuntimeError as error:
        parser.exit(1, str(error) + '\n')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
