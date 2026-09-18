#!/usr/bin/env python3
"""Collect Nav2 navigation outcomes and write live and persistent metrics."""
import argparse
import csv
import fcntl
import json
import math
import os
import time
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path

import rclpy
import yaml
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import NavigateThroughPoses, NavigateToPose
from nav_msgs.msg import Odometry, Path as PathMessage
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_action_status_default, qos_profile_sensor_data
from std_msgs.msg import String


TERMINAL_OUTCOMES = {
    GoalStatus.STATUS_SUCCEEDED: 'succeeded',
    GoalStatus.STATUS_CANCELED: 'canceled',
    GoalStatus.STATUS_ABORTED: 'aborted',
}
ACTIVE_STATUSES = {
    GoalStatus.STATUS_ACCEPTED,
    GoalStatus.STATUS_EXECUTING,
    GoalStatus.STATUS_CANCELING,
}
CSV_FIELDS = [
    'action', 'goal_id', 'started_at', 'finished_at', 'outcome', 'status_code',
    'navigation_time_s', 'actual_distance_m', 'average_speed_mps',
    'initial_plan_length_m', 'latest_plan_length_m', 'path_efficiency',
    'replan_count', 'last_distance_remaining_m', 'recoveries',
    'last_poses_remaining', 'localization_issue_count',
]


def duration_seconds(duration):
    return float(duration.sec) + float(duration.nanosec) * 1e-9


def uuid_text(goal_id):
    return bytes(goal_id.uuid).hex()


def path_length(path):
    points = [(pose.pose.position.x, pose.pose.position.y) for pose in path.poses]
    if len(points) < 2 or not all(math.isfinite(value) for point in points for value in point):
        return None
    return sum(math.hypot(x1-x0, y1-y0) for (x0, y0), (x1, y1) in zip(points, points[1:]))


def iso_time(epoch):
    return datetime.fromtimestamp(epoch, timezone.utc).astimezone().isoformat(timespec='milliseconds')


def rounded(value):
    return '' if value is None or not math.isfinite(value) else round(float(value), 3)


def read_metrics_config(filename):
    path = Path(filename).expanduser().resolve()
    config = yaml.safe_load(path.read_text())
    if not isinstance(config, dict):
        raise ValueError('navigation_metrics.yaml 必须是映射')

    defaults = {
        'publish_topic': '/navigation_metrics',
        'output_directory': 'metrics',
        'summary_publish_period': 2.0,
        'include_canceled_as_failure': False,
        'odom_jump_threshold': 1.0,
        'localization_timeout': 5.0,
        'localization_variance_limits': [0.5, 0.5, 1.0],
    }
    unknown = set(config) - set(defaults)
    if unknown:
        raise ValueError('未知的导航指标配置：'+', '.join(sorted(unknown)))
    defaults.update(config)
    config = defaults

    if not isinstance(config['publish_topic'], str) or not config['publish_topic']:
        raise ValueError('publish_topic 必须是非空字符串')
    if not isinstance(config['output_directory'], str) or not config['output_directory']:
        raise ValueError('output_directory 必须是非空字符串')
    if not isinstance(config['include_canceled_as_failure'], bool):
        raise ValueError('include_canceled_as_failure 必须是 true 或 false')
    for key in ('summary_publish_period', 'odom_jump_threshold', 'localization_timeout'):
        value = config[key]
        if not isinstance(value, (int, float)) or isinstance(value, bool) or not math.isfinite(value) or value <= 0:
            raise ValueError(f'{key} 必须是正数')
        config[key] = float(value)
    limits = config['localization_variance_limits']
    if (not isinstance(limits, list) or len(limits) != 3 or
            any(not isinstance(x, (int, float)) or isinstance(x, bool) or
                not math.isfinite(x) or x <= 0 for x in limits)):
        raise ValueError('localization_variance_limits 必须是 x、y、yaw 的三个正数上限')
    config['localization_variance_limits'] = [float(x) for x in limits]

    output = Path(config['output_directory']).expanduser()
    if not output.is_absolute():
        output = path.parents[1] / output
    config['output_directory'] = output.resolve()
    return config


@dataclass
class GoalRun:
    action: str
    goal_id: str
    accepted_epoch: float
    first_seen_monotonic: float
    status: int = GoalStatus.STATUS_UNKNOWN
    navigation_time_s: float | None = None
    actual_distance_m: float = 0.0
    last_odom_xy: tuple | None = None
    initial_plan_length_m: float | None = None
    latest_plan_length_m: float | None = None
    plans_received: int = 0
    last_distance_remaining_m: float | None = None
    recoveries: int = 0
    last_poses_remaining: int | None = None
    localization_issue_count: int = 0
    localization_issue_active: bool = False


class NavigationMetrics(Node):
    def __init__(self, config):
        super().__init__('navigation_metrics')
        self.config = config
        self.output_dir = Path(config['output_directory'])
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.csv_path = self.output_dir / 'navigation_runs.csv'
        self.summary_path = self.output_dir / 'navigation_summary.json'
        self.lock_stream = (self.output_dir / 'navigation_metrics.lock').open('a')
        try:
            fcntl.flock(self.lock_stream.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            self.lock_stream.close()
            raise RuntimeError('已有另一个导航指标节点在写入同一目录') from exc

        self.records = self.load_records()
        self.finalized = {(row['action'], row['goal_id']) for row in self.records}
        self.active = {}
        self.last_odom_xy = None
        self.last_localization_at = -math.inf
        self.last_localization_valid = False
        self.closed = False

        self.publisher = self.create_publisher(String, config['publish_topic'], 10)
        self.create_subscription(
            GoalStatusArray, '/navigate_to_pose/_action/status',
            lambda msg: self.on_status('navigate_to_pose', msg), qos_profile_action_status_default)
        self.create_subscription(
            GoalStatusArray, '/navigate_through_poses/_action/status',
            lambda msg: self.on_status('navigate_through_poses', msg), qos_profile_action_status_default)
        self.create_subscription(
            NavigateToPose.Impl.FeedbackMessage, '/navigate_to_pose/_action/feedback',
            lambda msg: self.on_feedback('navigate_to_pose', msg), 10)
        self.create_subscription(
            NavigateThroughPoses.Impl.FeedbackMessage, '/navigate_through_poses/_action/feedback',
            lambda msg: self.on_feedback('navigate_through_poses', msg), 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(PathMessage, '/plan', self.on_plan, 10)
        self.create_subscription(
            PoseWithCovarianceStamped, '/rtabmap/localization_pose', self.on_localization, 10)
        self.create_timer(config['summary_publish_period'], self.on_timer)

        if not self.csv_path.exists():
            self.write_records()
        self.write_summary()
        self.publish_summary()
        self.get_logger().info(
            f'导航指标统计已启动；历史任务={len(self.records)}，输出目录={self.output_dir}')

    def load_records(self):
        if not self.csv_path.exists():
            return []
        with self.csv_path.open(newline='', encoding='utf-8') as stream:
            reader = csv.DictReader(stream)
            if reader.fieldnames != CSV_FIELDS:
                raise ValueError(f'已有指标 CSV 的字段与当前版本不匹配：{self.csv_path}')
            return list(reader)

    def atomic_write(self, path, writer):
        temporary = path.with_name(path.name+'.tmp')
        with temporary.open('w', newline='', encoding='utf-8') as stream:
            writer(stream)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)

    def write_records(self):
        def write(stream):
            writer = csv.DictWriter(stream, fieldnames=CSV_FIELDS)
            writer.writeheader()
            writer.writerows(self.records)
        self.atomic_write(self.csv_path, write)

    def write_summary(self):
        summary = self.summary()
        self.atomic_write(
            self.summary_path,
            lambda stream: json.dump(summary, stream, ensure_ascii=False, indent=2))

    def summary(self):
        succeeded = sum(row['outcome'] == 'succeeded' for row in self.records)
        aborted = sum(row['outcome'] == 'aborted' for row in self.records)
        canceled = sum(row['outcome'] == 'canceled' for row in self.records)
        evaluated = succeeded + aborted + (canceled if self.config['include_canceled_as_failure'] else 0)

        def numeric(field, outcome=None):
            values = []
            for row in self.records:
                if outcome is not None and row['outcome'] != outcome:
                    continue
                try:
                    value = float(row[field])
                except (TypeError, ValueError):
                    continue
                if math.isfinite(value):
                    values.append(value)
            return values

        success_times = numeric('navigation_time_s', 'succeeded')
        success_distances = numeric('actual_distance_m', 'succeeded')
        efficiencies = numeric('path_efficiency', 'succeeded')
        return {
            'updated_at': iso_time(time.time()),
            'total_finished_goals': len(self.records),
            'active_goals': len(self.active),
            'succeeded': succeeded,
            'aborted': aborted,
            'canceled': canceled,
            'evaluated_goals': evaluated,
            'include_canceled_as_failure': self.config['include_canceled_as_failure'],
            'success_rate': round(succeeded/evaluated, 6) if evaluated else None,
            'success_rate_percent': round(100.0*succeeded/evaluated, 2) if evaluated else None,
            'average_success_time_s': rounded(sum(success_times)/len(success_times)) if success_times else None,
            'average_success_distance_m': rounded(sum(success_distances)/len(success_distances)) if success_distances else None,
            'average_path_efficiency': rounded(sum(efficiencies)/len(efficiencies)) if efficiencies else None,
            'total_replans': int(sum(numeric('replan_count'))),
            'total_recoveries': int(sum(numeric('recoveries'))),
            'total_localization_issues': int(sum(numeric('localization_issue_count'))),
            'runs_file': str(self.csv_path),
        }

    def publish_summary(self):
        msg = String()
        msg.data = json.dumps(self.summary(), ensure_ascii=False, separators=(',', ':'))
        self.publisher.publish(msg)

    def goal_from_info(self, action, goal_info):
        goal_id = uuid_text(goal_info.goal_id)
        key = action, goal_id
        if key in self.finalized:
            return None
        accepted_epoch = float(goal_info.stamp.sec) + float(goal_info.stamp.nanosec)*1e-9
        if accepted_epoch <= 0:
            accepted_epoch = time.time()
        run = self.active.get(key)
        if run is None:
            run = GoalRun(action, goal_id, accepted_epoch, time.monotonic(), last_odom_xy=self.last_odom_xy)
            self.active[key] = run
            self.update_goal_localization_state(run, self.localization_problem(time.monotonic()))
        else:
            run.accepted_epoch = accepted_epoch
        return run

    def goal_from_id(self, action, goal_id_message):
        goal_id = uuid_text(goal_id_message)
        key = action, goal_id
        if key in self.finalized:
            return None
        run = self.active.get(key)
        if run is None:
            run = GoalRun(action, goal_id, time.time(), time.monotonic(), last_odom_xy=self.last_odom_xy)
            self.active[key] = run
            self.update_goal_localization_state(run, self.localization_problem(time.monotonic()))
        return run

    def on_status(self, action, msg):
        for status in msg.status_list:
            key = action, uuid_text(status.goal_info.goal_id)
            if key in self.finalized:
                continue
            if status.status not in ACTIVE_STATUSES and status.status not in TERMINAL_OUTCOMES:
                continue
            run = self.goal_from_info(action, status.goal_info)
            if run is None:
                continue
            run.status = status.status
            if status.status in TERMINAL_OUTCOMES:
                self.finalize(run, status.status)

    def on_feedback(self, action, msg):
        run = self.goal_from_id(action, msg.goal_id)
        if run is None:
            return
        feedback = msg.feedback
        navigation_time = duration_seconds(feedback.navigation_time)
        if math.isfinite(navigation_time) and navigation_time >= 0:
            run.navigation_time_s = navigation_time
        remaining = float(feedback.distance_remaining)
        if math.isfinite(remaining) and remaining >= 0:
            run.last_distance_remaining_m = remaining
        run.recoveries = max(run.recoveries, int(feedback.number_of_recoveries))
        if hasattr(feedback, 'number_of_poses_remaining'):
            run.last_poses_remaining = int(feedback.number_of_poses_remaining)

    def on_odom(self, msg):
        point = msg.pose.pose.position
        xy = float(point.x), float(point.y)
        if not all(math.isfinite(value) for value in xy):
            return
        self.last_odom_xy = xy
        for run in self.active.values():
            if run.last_odom_xy is not None:
                step = math.hypot(xy[0]-run.last_odom_xy[0], xy[1]-run.last_odom_xy[1])
                if step <= self.config['odom_jump_threshold']:
                    run.actual_distance_m += step
            run.last_odom_xy = xy

    def on_plan(self, msg):
        if not self.active:
            return
        length = path_length(msg)
        if length is None:
            return
        run = max(self.active.values(), key=lambda item: item.first_seen_monotonic)
        if run.initial_plan_length_m is None:
            run.initial_plan_length_m = length
        run.latest_plan_length_m = length
        run.plans_received += 1

    def on_localization(self, msg):
        pose = msg.pose.pose
        values = [pose.position.x, pose.position.y, pose.position.z,
                  pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]
        covariance = msg.pose.covariance
        limits = self.config['localization_variance_limits']
        covariance_valid = all(
            math.isfinite(covariance[index]) and 0 <= covariance[index] < limit
            for index, limit in zip((0, 7, 35), limits))
        quaternion_norm = sum(value*value for value in values[3:])
        self.last_localization_valid = (
            all(math.isfinite(value) for value in values) and quaternion_norm > 1e-12 and covariance_valid)
        self.last_localization_at = time.monotonic()
        self.update_localization_states(not self.last_localization_valid)

    def localization_problem(self, now):
        return (not self.last_localization_valid or
                now-self.last_localization_at > self.config['localization_timeout'])

    @staticmethod
    def update_goal_localization_state(run, problem):
        if problem and not run.localization_issue_active:
            run.localization_issue_count += 1
            run.localization_issue_active = True
        elif not problem:
            run.localization_issue_active = False

    def update_localization_states(self, problem):
        for run in self.active.values():
            self.update_goal_localization_state(run, problem)

    def on_timer(self):
        self.update_localization_states(self.localization_problem(time.monotonic()))
        self.publish_summary()

    def finalize(self, run, status_code):
        key = run.action, run.goal_id
        if key in self.finalized:
            return
        self.active.pop(key, None)
        duration = run.navigation_time_s
        if duration is None:
            wall_duration = time.time()-run.accepted_epoch
            duration = wall_duration if 0 <= wall_duration <= 7*24*3600 else time.monotonic()-run.first_seen_monotonic
        average_speed = run.actual_distance_m/duration if duration > 1e-6 else None
        efficiency = None
        if run.initial_plan_length_m is not None and run.actual_distance_m > 1e-6:
            efficiency = run.initial_plan_length_m/run.actual_distance_m
        row = {
            'action': run.action,
            'goal_id': run.goal_id,
            'started_at': iso_time(run.accepted_epoch),
            'finished_at': iso_time(time.time()),
            'outcome': TERMINAL_OUTCOMES[status_code],
            'status_code': status_code,
            'navigation_time_s': rounded(duration),
            'actual_distance_m': rounded(run.actual_distance_m),
            'average_speed_mps': rounded(average_speed),
            'initial_plan_length_m': rounded(run.initial_plan_length_m),
            'latest_plan_length_m': rounded(run.latest_plan_length_m),
            'path_efficiency': rounded(efficiency),
            'replan_count': max(0, run.plans_received-1),
            'last_distance_remaining_m': rounded(run.last_distance_remaining_m),
            'recoveries': run.recoveries,
            'last_poses_remaining': '' if run.last_poses_remaining is None else run.last_poses_remaining,
            'localization_issue_count': run.localization_issue_count,
        }
        self.records.append(row)
        self.finalized.add(key)
        self.write_records()
        self.write_summary()
        self.publish_summary()
        summary = self.summary()
        rate = '暂无' if summary['success_rate_percent'] is None else f"{summary['success_rate_percent']:.2f}%"
        self.get_logger().info(
            f"导航结束：{row['outcome']}，耗时={row['navigation_time_s']} s，"
            f"里程={row['actual_distance_m']} m，累计成功率={rate}，goal={run.goal_id}")

    def close(self):
        if self.closed:
            return
        self.closed = True
        self.write_summary()
        fcntl.flock(self.lock_stream.fileno(), fcntl.LOCK_UN)
        self.lock_stream.close()


def main():
    parser = argparse.ArgumentParser(description='统计 Nav2 导航成功率、耗时、里程和路径指标')
    parser.add_argument('--config', required=True, help='navigation_metrics.yaml 路径')
    args, ros_args = parser.parse_known_args()
    config = read_metrics_config(args.config)
    rclpy.init(args=ros_args)
    node = None
    try:
        node = NavigationMetrics(config)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            try:
                node.close()
            finally:
                node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
