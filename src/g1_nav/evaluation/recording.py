"""Navigation evaluation: recording. Read-only with respect to navigation."""
from g1_nav.paths import ROOT
import argparse
from collections import deque
import csv
from datetime import datetime
import gzip
import json
import math
import os
from pathlib import Path
import queue
import shutil
import signal
import subprocess
import tempfile
import threading
import time
import yaml
from g1_nav.evaluation.schema import (OUTPUT, MODE_NAMES, GOAL_FIELDS, TRACE_FIELDS)
from g1_nav.evaluation.metrics import (navigation_setup, session_name, GroundTruthSamples, number, command_snapshot, stamp_seconds, heading, digest, ObservationFreshness, Metrics, session_sort_key)
from g1_nav.evaluation.report import (basic_report, build_report)


def compress_trace(directory):
    """Finalize a closed trace losslessly. Keep the CSV if compression fails."""
    source = Path(directory) / 'trace.csv'
    if not source.is_file():
        return
    target = source.with_suffix('.csv.gz')
    if target.exists():
        return
    with tempfile.TemporaryDirectory(prefix='.trace-', dir=source.parent) as folder:
        compressed = Path(folder) / target.name
        with source.open('rb') as input_stream, gzip.open(compressed, 'wb', compresslevel=5) as output:
            shutil.copyfileobj(input_stream, output)
        compressed.replace(target)
    source.unlink()


class SessionWriter:
    """Bounded, asynchronous CSV writer. Disk failure disables recording only."""
    def __init__(self, directory, limit=100*1024*1024):
        base = Path(directory)
        base.parent.mkdir(parents=True, exist_ok=True)
        sequence = 1
        while True:
            self.directory = base if sequence == 1 else base.with_name(base.name+f'_{sequence:02d}')
            try:
                # Atomic creation also protects concurrent starts in one second.
                self.directory.mkdir()
                break
            except FileExistsError:
                sequence += 1
        self.trace = queue.Queue(maxsize=256)
        self.goals = queue.Queue(maxsize=64)
        self.stop = threading.Event()
        self.error = None
        self.dropped = 0
        self.limit_reached = False
        self.limit = limit
        self.thread = threading.Thread(target=self.work, name='evaluation-csv', daemon=True)
        self.thread.start()

    def put(self, kind, row):
        if self.error or (kind == 'trace' and self.limit_reached):
            self.dropped += 1
            return
        try:
            (self.trace if kind == 'trace' else self.goals).put_nowait(dict(row))
        except queue.Full:
            self.dropped += 1
            if kind == 'goal':
                self.error = '目标结果队列已满，记录不完整；导航继续运行'

    def work(self):
        try:
            with (self.directory / 'goals.csv').open('w', newline='', encoding='utf-8-sig') as gf, \
                    (self.directory / 'trace.csv').open('w', newline='', encoding='utf-8-sig') as tf:
                gw = csv.DictWriter(gf, fieldnames=GOAL_FIELDS, extrasaction='ignore')
                tw = csv.DictWriter(tf, fieldnames=TRACE_FIELDS, extrasaction='ignore')
                gw.writeheader()
                tw.writeheader()
                flushed = 0.0
                while not self.stop.is_set() or not self.goals.empty() or not self.trace.empty():
                    try:
                        row = self.goals.get_nowait()
                        gw.writerow(row)
                        gf.flush()
                    except queue.Empty:
                        pass
                    try:
                        row = self.trace.get(timeout=0.05)
                        if tf.tell() < self.limit:
                            tw.writerow(row)
                        else:
                            self.limit_reached = True
                            self.dropped += 1
                    except queue.Empty:
                        pass
                    if time.monotonic()-flushed >= 1:
                        gf.flush()
                        tf.flush()
                        flushed = time.monotonic()
        except (OSError, csv.Error, ValueError) as error:
            self.error = str(error)

    def close(self):
        self.stop.set()
        self.thread.join(timeout=3)
        if self.thread.is_alive():
            self.error = '磁盘写入未在 3 秒内完成，CSV 可能不完整'


class LoadGauge:
    def __init__(self):
        self.previous = None
        self.last = (time.monotonic(), time.process_time())
        self.values = {}

    def read(self, now):
        if now-self.last[0] < 1:
            return self.values
        try:
            cpu = [int(value) for value in Path('/proc/stat').read_text().splitlines()[0].split()[1:]]
            # guest time is already included in user/nice, so use the first eight.
            total, idle = sum(cpu[:8]), cpu[3]+cpu[4]
            if self.previous and total > self.previous[0]:
                self.values['cpu_pct'] = 100*(1-(idle-self.previous[1])/(total-self.previous[0]))
            self.previous = total, idle
            memory = {line.split(':')[0]: int(line.split()[1])
                      for line in Path('/proc/meminfo').read_text().splitlines()}
            self.values['memory_pct'] = 100*(1-memory['MemAvailable']/memory['MemTotal'])
            used = time.process_time()
            self.values['recorder_cpu_pct'] = 100*(used-self.last[1])/(now-self.last[0])/max(1, os.cpu_count() or 1)
            self.last = now, used
        except (OSError, ValueError, KeyError, IndexError):
            pass
        return self.values


def simulation_alignment(config):
    import numpy as np
    if config.get('simulation',{}).get('map_source')=='scene':return np.eye(4)
    import sys
    from g1_nav.simulation.truth_reference import checked_transform
    return checked_transform(config.get('simulation',{}).get('truth_alignment'))


def session_context(config, mode, started, config_path, map_yaml=None, nav_config=None):
    def git(*args):
        try:
            return subprocess.run(['git', '-C', str(ROOT), *args], capture_output=True,
                                  text=True, timeout=2, check=True).stdout.strip()
        except (OSError, subprocess.SubprocessError):
            return 'unknown'
    context = dict(schema_version=3, source_age_basis='bridge_snapshot',
                   started_at=started.isoformat(timespec='seconds'), started_unix_s=started.timestamp(), mode=mode,
                   map_name=config['map_name'], hardware=config, hardware_sha256=digest(config_path),
                   recorder_cpu_basis='system', logical_cpu_count=os.cpu_count(),
                   code_commit=git('rev-parse', 'HEAD'), working_tree=git('status', '--short'),
                   generated_nav_sha256=digest(nav_config or ROOT / 'config/generated/nav2.yaml'), warnings=[])
    try:
        nav = yaml.safe_load(Path(nav_config or ROOT/'config/generated/nav2.yaml').read_text()) or {}
    except (OSError, yaml.YAMLError):
        nav = {}
    context['navigation_setup'] = navigation_setup(config, nav)
    wireless_session = os.environ.get('G1_WIRELESS_SESSION')
    if wireless_session and mode in ('hardware', 'dry_run'):
        context['wireless_session'] = wireless_session
    if mode == 'mujoco':
        source = config.get('simulation', {}).get('localization', 'ground_truth')
        context['localization_source'] = source
        context['map_source'] = config.get('simulation', {}).get('map_source', 'scene')
        construction=config.get('simulation',{}).get('map_construction')
        context['map_construction']=construction
        context['truth_reference']=dict(topic='/simulation/odometry',frame='world',reference='base_footprint',
            time_association='interpolate_at_estimated_pose_stamp_without_extrapolation',
            map_alignment=('scene_identity' if context['map_source']=='scene' else
                'synchronized_mapping_keyframe' if simulation_alignment(config) is not None else 'unknown'),
            registration=config.get('simulation',{}).get('truth_alignment'))
        if source == 'lio':
            map_description = ('仿真传感器经实机建图链导出的地图' if context['map_source'] == 'slam'
                               else '场景几何先验地图')
            if (construction or {}).get('method')=='measured_keyframes_registered_to_static_scene':
                map_description='经静态场景几何约束校准的传感器地图（不用于评价纯SLAM建图精度）'
            gait = ('关节来自公开策略和MuJoCo接触动力学，不是实机SDK步态' if mode == 'mujoco'
                    else '关节为运动显示动画，不是双足动力学')
            context['warnings'].append(MODE_NAMES[mode]+'使用模拟雷达/IMU与 FAST-LIO + GICP，使用'+map_description+
                '；'+gait+'，不代表实机精度。')
        else:
            context['warnings'].append(MODE_NAMES[mode]+'使用真值定位；本报告不代表实机定位精度或原厂步态表现。')
    map_yaml = Path(map_yaml) if map_yaml else ROOT / 'maps' / config['map_name'] / 'map.yaml'
    if map_yaml.is_file():
        info = yaml.safe_load(map_yaml.read_text())
        image = (map_yaml.parent / info['image']).resolve()
        context['map'] = dict(image=str(image), sha256=digest(image),
                              resolution=info['resolution'], origin=info['origin'])
    return context


def record(config_path, mode, output_dir, use_sim_time=False, map_yaml=None, nav_config=None):
    from g1_nav.configuration.common import validate_config, dds_settings, dds_environment, require_dds
    config = yaml.safe_load(Path(config_path).read_text())
    validate_config(config)
    choice = dds_settings(config)['navigation']
    require_dds(choice)
    environment = dds_environment(choice, domain=config['ros_domain_id'],
        cyclone_uri=os.environ.get('CYCLONEDDS_URI') if mode == 'mujoco' else None)
    os.environ.clear()
    os.environ.update(environment)
    os.nice(10)
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.duration import Duration
    from rclpy.clock import Clock, ClockType
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.time import Time
    from rclpy.signals import SignalHandlerOptions
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from action_msgs.msg import GoalStatusArray
    from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry, Path as NavPath
    from nav2_msgs.action import NavigateToPose, NavigateThroughPoses
    from rcl_interfaces.msg import Log
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformException
    from tf2_msgs.msg import TFMessage
    import numpy as np
    from scipy.spatial.transform import Rotation

    started = datetime.now().astimezone()
    directory = Path(output_dir) / session_name(started, mode, config['map_name'])
    context = session_context(config, mode, started, config_path, map_yaml, nav_config)
    writer = SessionWriter(directory)
    directory = writer.directory  # Same-second starts may have a numbered suffix.
    basic_report(directory, context)
    from g1_nav.bringup.session import report_status
    report_status(phase='recording', directory=str(directory))
    stop_requested = False

    def stop(*_):
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    best = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
    status_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL)

    class Recorder(Node):
        def __init__(self):
            super().__init__('g1_navigation_metrics', parameter_overrides=[
                Parameter('use_sim_time', value=use_sim_time)])
            self.metrics = Metrics(config, mode, self.get_clock().now().nanoseconds*1e-9, writer)
            self.buffer = Buffer(cache_time=Duration(seconds=5))
            # Late subscribers need reliable transient-local delivery of latched static TF.
            static_tf_qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(TFMessage, '/tf', lambda msg: self.on_tf(msg, False), best)
            self.create_subscription(TFMessage, '/tf_static', lambda msg: self.on_tf(msg, True), static_tf_qos)
            self.odom = None
            self.observation_freshness=ObservationFreshness(mode == 'mujoco' and use_sim_time)
            self.loc = None
            self.command = None
            self.recovery = None
            self.camera = None
            self.camera_summary = {}
            self.simulation_failure=None
            self.controller_timing = None
            self.obstacle_status = {}
            self.quality = None
            self.pose_stamp=None
            self.truth_samples=GroundTruthSamples()
            self.truth_received=-math.inf
            self.truth_stamp=-math.inf
            self.truth_transform=simulation_alignment(config) if mode == 'mujoco' else None
            self.truth_aligned=self.truth_transform is not None
            self.events = deque(maxlen=32)
            self.warnings = deque(maxlen=100)
            self.rates = {}
            self.source_counters = {}
            self.source_stats = {}
            self.feedback_seen = {}
            self.feedback_recoveries = {}
            self.gauge = LoadGauge()
            self.last_disk_warning = None
            self.create_subscription(Odometry, '/odom', self.on_odom, best)
            if mode == 'mujoco':
                self.create_subscription(Odometry,'/simulation/odometry',self.on_truth,best)
            self.create_subscription(PoseWithCovarianceStamped, '/localization_pose', self.on_localization, best)
            self.create_subscription(PoseStamped, '/goal_pose', self.on_target, best)
            self.create_subscription(String,'/g1_navigation/goal_request',self.on_named_target,
                QoSProfile(depth=20,durability=DurabilityPolicy.TRANSIENT_LOCAL))
            # Native planner publishes reliable/volatile Path; the restored
            # controller no longer exposes a separate active-path publisher.
            self.create_subscription(NavPath, '/plan', self.on_plan,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
            self.create_subscription(String, '/g1_cmd_status', self.on_command, best)
            self.create_subscription(String, '/g1_navigation/recovery_status', self.on_recovery, best)
            self.create_subscription(String, '/g1_camera/status', self.on_camera, best)
            self.create_subscription(String, '/g1_navigation/controller_timing', self.on_controller_timing, best)
            self.create_subscription(String, '/g1_navigation/obstacle_status', self.on_obstacle_status, best)
            self.create_subscription(String, '/localization_status', self.on_quality, best)
            if mode == 'mujoco':
                self.create_subscription(String, '/simulation/locomotion_status',self.on_simulation,
                    QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.create_subscription(Log, '/rosout', self.on_log, best)
            for name, action in [('navigate_to_pose', NavigateToPose), ('navigate_through_poses', NavigateThroughPoses)]:
                self.create_subscription(GoalStatusArray, '/'+name+'/_action/status',
                    lambda message, name=name: self.on_status(message, name), status_qos)
                self.create_subscription(action.Impl.FeedbackMessage, '/'+name+'/_action/feedback',
                    lambda message, name=name: self.on_feedback(message, name), best)
            for name in ['compute_path_to_pose', 'compute_path_through_poses']:
                self.create_subscription(GoalStatusArray, '/'+name+'/_action/status', self.on_planner, status_qos)
            # Record at 5 Hz of real time even when physics is slower. Using
            # the ROS timer here made normal .2 sim-second samples look like
            # >.6 real-second outages and incorrectly reported zero distance.
            self.recording_clock=Clock(clock_type=ClockType.STEADY_TIME)
            self.create_timer(1/config.get('evaluation', {}).get('sample_rate', 5.0), self.tick,clock=self.recording_clock)
            self.get_logger().info(f'导航评价已启动（{MODE_NAMES[mode]}，只读监听）：{directory}')

        def ros_time(self):
            return self.get_clock().now().nanoseconds*1e-9

        def on_tf(self, message, static):
            # Evaluation only needs this two-link chain. Do not populate a second
            # full-body TF tree with all joint transforms at every model update.
            for transform in message.transforms:
                if (transform.header.frame_id, transform.child_frame_id) in (
                        ('map', 'odom'), ('odom', 'base_footprint')):
                    if static:
                        self.buffer.set_transform_static(transform, 'navigation_metrics')
                    else:
                        self.buffer.set_transform(transform, 'navigation_metrics')

        def on_odom(self, message):
            try:
                p, v = message.pose.pose.position, message.twist.twist
                value = dict(x=p.x, y=p.y, velocity=(v.linear.x, v.linear.y, v.angular.z),
                             stamp=stamp_seconds(message.header.stamp), received=time.monotonic())
                if (message.header.frame_id == 'odom' and message.child_frame_id in ('base_link', 'base_footprint')
                        and all(number(item) is not None for item in [p.x, p.y, *value['velocity']])
                        and (self.odom is None or value['stamp'] > self.odom['stamp'])):
                    self.odom = value
            except (ValueError, AttributeError):
                pass

        def on_localization(self, message):
            p = message.pose.pose.position
            if message.header.frame_id == 'map' and number(p.x) is not None and number(p.y) is not None:
                self.loc = stamp_seconds(message.header.stamp), time.monotonic()

        def on_named_target(self,message):
            value=self.decode(message)
            if isinstance(value,dict):
                if value.get('kind') == 'preview':
                    self.metrics.ignore_planner(value.get('goal_id'))
                else:
                    self.metrics.named_target(value)

        def fresh_odom(self, now):
            value = self.odom
            return value if (value is not None and self.observation_freshness.valid(
                value['stamp'],value['received'],now,self.ros_time(),config['sensor_timeout'])) else None

        def on_truth(self, message):
            # Both simulation bridges publish the base_link origin in world.
            # base_footprint has the same XY origin; only Z/roll/pitch differ.
            if message.header.frame_id!='world' or message.child_frame_id!='base_link':
                return
            try:
                p,q=message.pose.pose.position,message.pose.pose.orientation
                v=message.twist.twist
                position=np.array([p.x,p.y,p.z]);angle=heading(q)
                if self.truth_transform is not None:
                    position=self.truth_transform[:3,:3]@position+self.truth_transform[:3,3]
                    rotation=self.truth_transform[:3,:3]@Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix()
                    angle=math.atan2(rotation[1,0],rotation[0,0])
                self.truth_samples.add(stamp_seconds(message.header.stamp),(*position[:2],angle),
                    (v.linear.x,v.linear.y,v.angular.z))
                self.truth_received=time.monotonic()
                self.truth_stamp=stamp_seconds(message.header.stamp)
            except (ValueError,AttributeError):
                pass

        def truth_snapshot(self, now=None):
            now=time.monotonic() if now is None else now
            if not self.observation_freshness.valid(self.truth_stamp,self.truth_received,
                    now,self.ros_time(),config['sensor_timeout']):
                return {}
            latest=self.truth_samples.latest(self.ros_time(),config['sensor_timeout'])
            if latest is None:
                return {}
            paired=self.truth_samples.at(self.pose_stamp)
            # Only a saved mapping reference (or explicit scene prior) permits
            # position comparison. Never fit the navigation trajectory itself.
            return dict(pose=paired['pose'] if paired and self.truth_aligned else None,
                        velocity=(paired or latest)['velocity'])

        def pose(self, now=None):
            self.pose_stamp=None
            now = time.monotonic() if now is None else now
            if self.quality and self.quality[0].get('healthy') is False:
                return None
            if (self.fresh_odom(now) is None or self.loc is None
                    or not self.observation_freshness.valid(self.loc[0],self.loc[1],
                        now,self.ros_time(),config['localization_timeout'])):
                return None
            try:
                transform = self.buffer.lookup_transform('map', 'base_footprint', Time())
                if not -0.2 <= self.ros_time()-stamp_seconds(transform.header.stamp) <= config['sensor_timeout']:
                    return None
                t, q = transform.transform.translation, transform.transform.rotation
                if number(t.x) is not None and number(t.y) is not None:
                    self.pose_stamp=stamp_seconds(transform.header.stamp)
                    return t.x, t.y, heading(q)
            except (TransformException, ValueError):
                pass
            return None

        def on_target(self, message):
            try:
                if message.header.frame_id != 'map':
                    self.events.append('目标坐标不是 map，未将其作为地图误差参考')
                    return
                p = message.pose.position
                target = p.x, p.y, heading(message.pose.orientation)
                if not all(number(value) is not None for value in target):
                    return
                # A fixed map goal is a request, not a sensor measurement.
                # Match on this host's receipt clock: RViz's computer may be
                # ahead of the Nav2 server while its clock is being corrected.
                self.metrics.target(target, self.ros_time())
            except ValueError:
                pass

        def on_status(self, message, name):
            values = [(bytes(item.goal_info.goal_id.uuid).hex(), stamp_seconds(item.goal_info.stamp), item.status)
                      for item in message.status_list]
            pose=self.pose();truth=self.truth_snapshot()
            self.metrics.status(name, values, time.monotonic(), self.ros_time(), pose,
                self.feedback_recoveries,truth.get('pose'))

        def on_feedback(self, message, name):
            goal_id = bytes(message.goal_id.uuid).hex()
            now = time.monotonic()
            self.feedback_recoveries[goal_id] = max(self.feedback_recoveries.get(goal_id, 0),
                                                   int(message.feedback.number_of_recoveries))
            if now-self.feedback_seen.get(goal_id, -math.inf) < 0.2:
                return
            self.feedback_seen[goal_id] = now
            feedback = message.feedback
            self.metrics.feedback(goal_id, name,
                feedback.navigation_time.sec+feedback.navigation_time.nanosec*1e-9,
                feedback.number_of_recoveries, now, self.ros_time())

        def on_planner(self, message):
            for item in message.status_list:
                self.metrics.planner(bytes(item.goal_info.goal_id.uuid).hex(), stamp_seconds(item.goal_info.stamp))

        def on_plan(self, message):
            if message.header.frame_id == 'map' and self.metrics.active():
                stride = max(1, math.ceil(len(message.poses)/300))
                points = [[pose.pose.position.x, pose.pose.position.y] for pose in message.poses[::stride]]
                if points and all(number(value) is not None for point in points for value in point):
                    signature = json.dumps([[p.pose.position.x,p.pose.position.y,heading(p.pose.orientation)]
                                            for p in message.poses],separators=(',', ':'))
                    self.metrics.plan(points, signature)

        def decode(self, message):
            if len(message.data) > 64000:
                return None
            try:
                value = json.loads(message.data)
                return value if isinstance(value, dict) else None
            except (ValueError, TypeError):
                return None

        def on_command(self, message):
            data = self.decode(message)
            if data is None:
                return
            now = time.monotonic()
            self.command = data, now
            for name, metric in data.get('input_metrics', {}).items():
                count = number(metric.get('count'))
                if count is None:
                    continue
                previous = self.source_counters.get(name)
                if previous and count >= previous[0] and now > previous[1]:
                    self.rates[name] = (count-previous[0])/(now-previous[1])
                self.source_counters[name] = count, now
                summary = self.source_stats.setdefault(name, dict(max_gap_s=0.0))
                summary['max_gap_s'] = max(summary['max_gap_s'], number(metric.get('max_gap_s')) or 0)

        def on_recovery(self, message):
            value = self.decode(message)
            if value is not None:
                self.recovery = value, time.monotonic()
                self.metrics.recovery(value, self.recovery[1])

        def on_camera(self, message):
            value = self.decode(message)
            if value is not None:
                self.camera = value, time.monotonic()
                self.camera_summary = {key: value.get(key) for key in
                    ('received_frames', 'displayed_frames', 'receive_max_gap_s', 'receive_stall_count')}

        def on_quality(self, message):
            value = self.decode(message)
            if value is not None:
                self.quality = value, time.monotonic()

        def on_simulation(self, message):
            value=self.decode(message)
            if value and value.get('failed'):
                self.simulation_failure=value
                pose=self.pose()
                self.metrics.simulation_failure(value,time.monotonic(),pose,self.ros_time(),
                    self.truth_snapshot().get('pose'))

        def on_log(self, message):
            if message.name.endswith('bt_navigator') and 'Received goal preemption request' in message.msg:
                # /rosout stamps use the logging system clock, including when
                # Actions use /clock. Correlate this observed event in the
                # Action clock, still requiring a separate new Action UUID.
                self.metrics.preemptions.append(self.ros_time())
            if message.level >= 30 and message.name != self.get_name():
                self.metrics.diagnostic(message.name, message.msg, time.monotonic())
                text = message.name+': '+message.msg[:350]
                if not self.warnings or self.warnings[-1]['text'] != text:
                    self.warnings.append(dict(t_s=round(time.monotonic()-self.metrics.start_mono, 3), text=text))
                    self.events.append(text)

        def on_controller_timing(self, message):
            try:
                data = json.loads(message.data)
                if isinstance(data, dict):
                    self.controller_timing = data, time.monotonic()
            except (ValueError, TypeError):
                pass

        def on_obstacle_status(self, message):
            try:
                data = json.loads(message.data)
                if isinstance(data, dict) and data.get('costmap') in ('local', 'global'):
                    self.obstacle_status[data['costmap']] = data, time.monotonic()
            except (ValueError, TypeError):
                pass

        def tick(self):
            now = time.monotonic()
            pose, odom = self.pose(now), self.fresh_odom(now)
            row = dict(self.gauge.read(now))
            truth=self.truth_snapshot(now)
            if mode == 'mujoco':
                row['truth_pose_valid']=int(truth.get('pose') is not None)
            if truth.get('velocity') is not None:
                vx,vy,wz=truth['velocity']
                row.update(truth_vx_mps=vx,truth_vy_mps=vy,truth_wz_rps=wz,truth_speed_mps=math.hypot(vx,vy))
            if odom:
                row.update(odom_x_m=odom['x'], odom_y_m=odom['y'],
                           **dict(zip(['vx_mps', 'vy_mps', 'wz_rps'], odom['velocity'])))
            if self.command:
                data, received = self.command
                age = now-received
                row.update(command_snapshot(data, age, self.rates))
            if self.recovery and now-self.recovery[1] <= 1.5:
                data = self.recovery[0]
                row.update(recovery_state=data.get('state'), recovery_reason=data.get('reason'),
                           route_wait_s=data.get('waiting_s'), route_attempts=data.get('attempts'))
            if self.loc:
                row['localization_age_s'] = self.ros_time()-self.loc[0]
            if self.camera:
                data, received = self.camera
                age = now-received
                row.update(camera_state=data.get('state') if age <= 2 else 'unknown',
                           camera_receive_fps=data.get('receive_fps') if age <= 2 else None,
                           camera_display_fps=data.get('display_fps') if age <= 2 else None,
                           camera_age_s=(data['age_s']+age if number(data.get('age_s')) is not None else None),
                           camera_source_age_s=data.get('age_s'), camera_received_frames=data.get('received_frames'),
                           camera_last_stall_s=data.get('receive_last_stall_s'),
                           camera_stall_count=data.get('receive_stall_count'))
            if self.quality and now-self.quality[1] <= config['localization_timeout']:
                row.update(fitness_m2=self.quality[0].get('fitness_m2'), inlier_ratio=self.quality[0].get('inlier_ratio'))
            if self.controller_timing and now-self.controller_timing[1] <= 2.0:
                data = self.controller_timing[0]
                row.update(controller_compute_p99_ms=data.get('compute_p99_ms'),
                           controller_compute_max_ms=data.get('compute_max_ms'),
                           controller_compute_overruns=data.get('overruns'))
            for role, (data, received) in self.obstacle_status.items():
                if now-received <= 2.0:
                    row[role+'_nearby_evidence']=json.dumps(data.get('nearby_evidence'),separators=(',',':'))
                    row.update({role+'_'+field: data.get(source) for field, source in [
                        ('obstacle_layer_peak_ms', 'layer_peak_ms'),
                        ('obstacle_active_cells', 'active_cells'),
                        ('near_retained_cells', 'near_retained_cells'),
                        ('ray_cleared_bands', 'ray_cleared_bands'), ('expired_bands', 'expired_bands')]})
            row['event'] = ' | '.join(self.events)
            self.events.clear()
            self.metrics.sample(row, now, pose, odom, self.ros_time(),truth.get('pose'))
            problem = writer.error or ('轨迹达到 100 MiB 上限，停止增加过程数据，目标结果继续保存' if writer.limit_reached else None)
            if problem and problem != self.last_disk_warning:
                self.get_logger().warning('评价记录受限：'+problem+'；导航不受记录进程控制')
                self.last_disk_warning = problem

    node = None
    executor = SingleThreadedExecutor()
    try:
        node = Recorder()
        executor.add_node(node)
        while not stop_requested and rclpy.ok():
            executor.spin_once(timeout_sec=0.05)
    finally:
        if node:
            final_pose=node.pose()
            node.metrics.close(time.monotonic(), final_pose, node.ros_time(),node.truth_snapshot().get('pose'))
            context.update(first_localization_s=node.metrics.first_localization_s,
                           recorded_samples=node.metrics.samples, source_metrics=node.source_stats,
                           recorder_max_sample_gap_s=node.metrics.max_sample_gap_s,
                           camera_receiver_summary=node.camera_summary,
                           simulation_failure=node.simulation_failure,
                           goal_pose_requests=node.metrics.target_requests,
                           unmatched_goal_pose_requests=node.metrics.target_requests-sum(
                               goal.get('target_source') == 'goal_pose' for goal in node.metrics.goals.values()),
                           navigation_warnings=list(node.warnings))
            node.destroy_node()
        executor.shutdown(timeout_sec=1)
        rclpy.try_shutdown()
        writer.close()
        context.update(finished_at=datetime.now().astimezone().isoformat(timespec='seconds'),
                       dropped_samples=writer.dropped, trace_limit_reached=writer.limit_reached,
                       recording_error=writer.error)
        if writer.error:
            context['warnings'].append('写入受限：'+writer.error)
        if writer.dropped:
            context['warnings'].append(f'{writer.dropped} 条记录未保存，统计可能不完整。')
        if context.get('wireless_session') and not writer.thread.is_alive():
            try:
                compress_trace(directory)
            except OSError as error:
                context['warnings'].append('过程记录压缩失败，CSV 已保留。'+str(error))
        if context.get('unmatched_goal_pose_requests'):
            context['warnings'].append(f"有 {context['unmatched_goal_pose_requests']} 次目标话题请求未关联到已接受任务，"
                                       '可能未被导航接受或相关消息缺失。')
        if mode == 'mujoco':
            trial=Path(config_path).resolve().parent.parent/'scenario_results.json'
            if trial.is_file() and trial.stat().st_size<=1024*1024:
                try:
                    value=json.loads(trial.read_text())
                    if isinstance(value,dict) and value.get('backend')==mode:context['simulation_test']=value
                except (OSError,ValueError):context['warnings'].append('固定目标测试摘要读取失败；目标CSV仍是原始记录。')
        report_status(phase='generating', directory=str(directory))
        try:
            path = build_report(directory, context)
        except (OSError, ValueError, csv.Error, EOFError) as error:
            report_status(phase='failed', directory=str(directory), error=str(error))
            basic_report(directory, context, '记录已保存。报告生成失败，可用 report 命令重试。')
            raise
        report_status(phase='ready', directory=str(directory))
        print(f'导航评价报告：{path}', flush=True)


def main():
    parser = argparse.ArgumentParser(description='只读记录导航评价，或从 CSV 重新生成离线报告')
    parser.add_argument('--config', type=Path, default=ROOT / 'config/hardware.yaml')
    parser.add_argument('--mode', choices=('hardware', 'dry_run', 'simulation', 'mujoco'), default='dry_run')
    parser.add_argument('--output-dir', type=Path, default=OUTPUT)
    parser.add_argument('--use-sim-time', action='store_true', help='使用仿真时钟；实机不使用')
    parser.add_argument('--map-yaml', type=Path, help='本次测试地图；默认读取当前地图配置')
    parser.add_argument('--nav-config', type=Path, help='本次运行的Nav2配置，用于记录规划器和频率快照')
    parser.add_argument('--report', nargs='?', const='latest', metavar='测试目录')
    args = parser.parse_args()
    if args.report is not None:
        if args.report == 'latest':
            root = args.output_dir.expanduser()
            candidates = [path.parent for path in root.glob('*/goals.csv')]
            if not candidates:
                parser.error(f'{root} 下还没有导航测试记录')
            directory = max(candidates, key=session_sort_key)
        else:
            directory = Path(args.report).expanduser()
        print('导航评价报告：'+str(build_report(directory)))
    else:
        record(args.config, args.mode, args.output_dir, args.use_sim_time, args.map_yaml, args.nav_config)


