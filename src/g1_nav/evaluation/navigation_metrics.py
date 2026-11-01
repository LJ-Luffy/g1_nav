#!/usr/bin/env python3
"""只读导航评价：记录目标、配置与运行状态，异步保存CSV并生成离线报告。"""
import argparse
import base64
import bisect
from collections import Counter, deque
import csv
from datetime import datetime
import hashlib
import html
import io
import json
import math
import os
from pathlib import Path
import queue
import re
import signal
import statistics
import subprocess
import tempfile
import threading
import time
import xml.etree.ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parents[2]
OUTPUT = ROOT / 'logs/evaluation'
RESULTS = {4: 'succeeded', 5: 'canceled', 6: 'failed'}
RESULT_NAMES = dict(succeeded='成功', inconsistent_success='成功状态异常（未到达）',
                    canceled='取消', replaced='换目标', failed='失败', interrupted='中断')
MODE_NAMES = dict(hardware='实机导航', dry_run='拟发送速度', simulation='离线模拟', gazebo='Gazebo仿真', mujoco='MuJoCo步态仿真')
TERMINAL_REASONS = dict(
    invalid_goal='目标信息无效', goal_outside_map='目标位于地图外',
    goal_unknown='目标位于未建图区，无法确认通路',
    goal_in_static_obstacle='目标位于静态墙体或障碍物内',
    goal_cannot_fit='目标附近没有容纳机器人轮廓的安全站位',
    statically_disconnected='静态墙体隔开了当前位置与目标，没有连通路线',
    sdk_error='机器人运动接口报错', blocked_timeout='等待通路超过设置的时限')


def log_failure_clue(text):
    """Translate explicit navigation logs, without inventing their root cause."""
    if not re.search(r'(controller_server|planner_server|bt_navigator|behavior_server)', text):
        return None
    for pattern, reason in [
        (r'Failed to make progress', '控制器报告持续无进展'),
        (r'Optimizer fail to compute path|No valid trajectories', '局部控制器未找到可执行的运动轨迹'),
        (r'failed to generate a valid path|failed to create plan|No checked rectangular transit route',
         '全局规划器未找到可通过的路线'),
        (r'Failed to obtain robot pose|Timed out waiting for transform|Lookup would require extrapolation',
         '所需的机器人位姿或坐标变换不可用')]:
        if re.search(pattern, text, re.I):
            return '结束前日志：'+reason+'；具体成因未确认'
    return None


def goal_end_reason(goal, config):
    """Outcome explanation, separate from observations that do not prove cause."""
    result = goal.get('result')
    if result == 'succeeded':
        return '', ''
    if result == 'inconsistent_success':
        nav = config.get('navigation', {})
        parts = []
        for value, limit, label, scale, unit in [
            (number(goal.get('position_error_m')), nav.get('xy_goal_tolerance', .1), '位置', 100, 'cm'),
            (number(goal.get('yaw_error_deg')), math.degrees(nav.get('yaw_goal_tolerance', .15)), '朝向', 1, '°')]:
            if value is not None and value > limit:
                parts.append(f'{label}误差 {value*scale:.1f}{unit}，超过 {limit*scale:.1f}{unit}')
        return '系统返回成功，但'+('；'.join(parts) or '结束位置或朝向未满足到达要求'), 'arrival_check'
    if result == 'canceled':
        return '任务被用户或客户端取消', 'action_status'
    if result == 'replaced':
        reason='原任务完成确认前切换到新目标，不计作导航失败'
        nav=config.get('navigation', {})
        position=number(goal.get('position_error_m'));yaw=number(goal.get('yaw_error_deg'))
        if (position is not None and yaw is not None and
                position<=nav.get('xy_goal_tolerance',.1) and
                yaw<=math.degrees(nav.get('yaw_goal_tolerance',.15))):
            reason+='；切换时位姿快照已在容差内，但系统尚未返回成功'
        return reason, 'action_status'
    if result == 'interrupted':
        reason = '记录结束时任务尚未完成'
        if goal.get('_last_recovery') in ('waiting_route', 'waiting_sensors', 'waiting_map', 'waiting_transform'):
            reason += '，当时仍在等待通路或导航数据恢复'
        return reason, 'recording_end'
    if result == 'failed':
        if goal.get('failure_reason'):
            return goal['failure_reason'], goal.get('failure_source') or 'recorded'
        return '导航返回失败，但本次未记录明确原因', 'unknown'
    return '尚未记录任务结束结果', 'unknown'


def navigation_setup(config, nav, recorded_at=None):
    """Save effective settings now, so future reports never read today's YAML."""
    def params(name):
        item = nav.get(name, {})
        return item.get(name, item).get('ros__parameters', {})
    planner = params('planner_server')
    controller = params('controller_server')
    p = planner.get((planner.get('planner_plugins') or ['GridBased'])[0], {})
    c = controller.get((controller.get('controller_plugins') or ['FollowPath'])[0], {})
    nav_hardware = config.get('navigation', {})
    result = dict(
        global_planner=p.get('primary_planner') or p.get('plugin') or nav_hardware.get('global_planner'),
        local_planner=c.get('primary_controller') or c.get('plugin') or nav_hardware.get('local_planner'),
        rectangular_route_check=p.get('plugin') == 'g1_navigation::G1RoutePlanner' if p else None,
        motion_model=c.get('motion_model'),
        source='runtime_yaml' if nav else 'hardware_only',
        frequencies=dict(controller=controller.get('controller_frequency', nav_hardware.get('controller_frequency')),
                         smoother=params('velocity_smoother').get('smoothing_frequency')))
    # The heading wrapper delegates to MPPI unless another primary is set.
    if result['local_planner'] == 'g1_navigation::G1HeadingController':
        result['local_planner'] = 'nav2_mppi_controller::MPPIController'
    for role in ('local', 'global'):
        cost = params(role+'_costmap')
        for key in ('update_frequency', 'publish_frequency'):
            result['frequencies'][role+'_'+key] = cost.get(key)
    # expected_planner_frequency is a warning threshold, NOT a replan timer.
    paths = [params('bt_navigator').get(key) for key in
             ('default_nav_to_pose_bt_xml', 'default_nav_through_poses_bt_xml')]
    for kind, path in zip(('single', 'multiple'), paths):
        rate = None
        if path:
            try:
                if recorded_at is not None and Path(path).stat().st_mtime > recorded_at:
                    continue  # Old XML may have been replaced after this test.
                values = {number(e.get('hz')) for e in ET.parse(path).iter('RateController')}
                if len(values) == 1:
                    rate = values.pop()
            except (OSError, ET.ParseError):
                pass
        result['frequencies']['replan_'+kind] = rate
    return result


def report_setup(context):
    if isinstance(context.get('navigation_setup'), dict):
        return context['navigation_setup']
    # For older sessions, a matching SHA-256 proves these YAML values belong
    # to that run. Never fill historical settings from an unmatched live file.
    image = Path(context.get('map', {}).get('image') or '.')
    candidates = [ROOT/'config/generated/nav2.yaml']
    if len(image.parents) >= 3:
        candidates.insert(0, image.parents[2]/'config/generated/nav2.yaml')
    saved_hash = context.get('generated_nav_sha256')
    for path in candidates:
        if saved_hash and digest(path) == saved_hash:
            try:
                result = navigation_setup(context.get('hardware', {}), yaml.safe_load(path.read_text()) or {},
                                          recorded_at=number(context.get('started_unix_s')) or 0)
                result['source'] = 'verified_historical_yaml'
                return result
            except (OSError, yaml.YAMLError):
                pass
    return navigation_setup(context.get('hardware', {}), {})


def add_failure_evidence(goals, directory, context):
    """Read full CSV for causes; chart downsampling must not erase an error."""
    by_id = {g['goal_id']: g for g in goals}
    ordered = sorted(goals, key=lambda g: number(g.get('start_s')) or 0)
    starts = [number(g.get('start_s')) or 0 for g in ordered]
    def goal_at(t, goal_id=''):
        if goal_id in by_id:
            return by_id[goal_id]
        index = bisect.bisect_right(starts, t)-1
        if index >= 0:
            goal = ordered[index]
            end = number(goal.get('end_s'))
            if end is not None and t <= end+.5:
                return goal
        return None
    def observe(goal, t, state='', event=''):
        if not goal:
            return
        end = number(goal.get('end_s'))
        if end is None or not (max(number(goal.get('start_s')) or 0, end-3) <= t <= end+.5):
            return
        if state:
            goal['_last_recovery'] = state
        if state in TERMINAL_REASONS:
            goal['_confirmed_reason'] = TERMINAL_REASONS[state]
        clue = log_failure_clue(event)
        if clue:
            goal['_log_clue'] = clue
    path = Path(directory)/'trace.csv'
    if path.is_file():
        with path.open(encoding='utf-8-sig', errors='replace', newline='') as stream:
            for row in csv.DictReader(stream):
                t = number(row.get('t_s'))
                if t is not None:
                    observe(goal_at(t, row.get('goal_id')), t, row.get('recovery_state'), row.get('event') or '')
    for entry in context.get('navigation_warnings', []):
        t = number(entry.get('t_s'))
        if t is not None:
            observe(goal_at(t), t, event=entry.get('text', ''))
    for goal in goals:
        if goal.get('result') == 'failed' and (not goal.get('failure_reason') or
                goal.get('failure_source') in ('unknown', 'log_clue')):
            if goal.get('_confirmed_reason'):
                goal.update(failure_reason=goal['_confirmed_reason'], failure_source='recovery_status')
            elif goal.get('_log_clue'):
                goal.update(failure_reason=goal['_log_clue'], failure_source='log_clue')


def session_name(started, mode, map_name):
    """日期_时-分-秒_中文测试类型_地图；去掉难辨认的紧凑时间和微秒。"""
    label = re.sub(r'[^\w.-]+', '-', str(map_name)).strip('._-') or '未知地图'
    return started.strftime('%Y-%m-%d_%H-%M-%S')+'_'+MODE_NAMES.get(mode, '未知模式')+'_'+label


GOAL_FIELDS = '''goal_id action mode partial result action_status target_source start_s end_s duration_s sim_duration_s
target_x_m target_y_m target_yaw_rad end_x_m end_y_m end_yaw_rad position_error_m
yaw_error_deg measurement first_motion_s distance_m velocity_distance_m mean_speed_mps
max_speed_mps reverse_m reverse_pct lateral_m lateral_pct turn_time_s pause_count
pause_time_s longest_pause_s pause_reasons planning_attempts replans recoveries
guard_stop_count guard_slow_time_s requested_without_motion_s data_missing_time_s
camera_stall_count camera_max_gap_s camera_mean_receive_fps camera_unknown_time_s
manual_position_error_cm manual_yaw_error_deg manual_collision_count manual_takeover_count
manual_note failure_reason failure_source first_plan last_plan
truth_end_x_m truth_end_y_m truth_end_yaw_rad truth_position_error_m truth_yaw_error_deg
truth_measurement truth_arrival_ok end_localization_error_m target_name target_cycle'''.split()
TRACE_FIELDS = '''t_s sample_gap_s goal_id x_m y_m yaw_rad pose_valid odom_x_m odom_y_m vx_mps vy_mps wz_rps
request_vx_mps request_vy_mps request_wz_rps output_vx_mps output_vy_mps output_wz_rps
output_reason nav2_zero_count fsm_id fsm_age_s fsm_read_code sdk_send_hz sdk_send_count
sdk_call_max_ms sdk_send_max_gap_ms sdk_error_count
sdk_approval_timeout_stops sdk_output_reason
state blocked recovery_state recovery_reason route_wait_s route_attempts
guard_scale guard_observed_points guard_retained_points guard_nearest_m guard_braking_time_s
cmd_age_s controller_age_s odom_age_s cloud_age_s marking_age_s
localization_age_s cmd_hz controller_hz odom_hz cloud_hz marking_hz localization_hz
cmd_status_age_s camera_state camera_receive_fps camera_display_fps camera_age_s
camera_source_age_s camera_received_frames camera_last_stall_s camera_stall_count
cpu_pct memory_pct recorder_cpu_pct fitness_m2 inlier_ratio
controller_compute_p99_ms controller_compute_max_ms controller_compute_overruns
local_obstacle_layer_peak_ms global_obstacle_layer_peak_ms
local_obstacle_active_cells global_obstacle_active_cells
local_near_retained_cells global_near_retained_cells
local_ray_cleared_bands global_ray_cleared_bands
local_expired_bands global_expired_bands
speed_mps truth_pose_valid truth_x_m truth_y_m truth_yaw_rad
truth_vx_mps truth_vy_mps truth_wz_rps truth_speed_mps
localization_error_m localization_yaw_error_deg event'''.split()


class GroundTruthSamples:
    """Read-only timestamp association; never extrapolate or fit away drift."""
    def __init__(self):
        self.samples=deque(maxlen=300)

    def add(self, stamp, pose, velocity):
        if (number(stamp) is None or not all(number(v) is not None for v in (*pose,*velocity))
                or (self.samples and stamp<=self.samples[-1]['stamp'])):
            return
        self.samples.append(dict(stamp=stamp,pose=tuple(pose),velocity=tuple(velocity)))

    def at(self, stamp):
        if not self.samples or stamp is None:
            return None
        values=list(self.samples);i=bisect.bisect_left([p['stamp'] for p in values],stamp)
        if i<len(values) and abs(values[i]['stamp']-stamp)<1e-7:
            return values[i]
        if i==0 or i==len(values):
            return None
        a,b=values[i-1],values[i];dt=b['stamp']-a['stamp']
        if dt>.10:
            return None
        f=(stamp-a['stamp'])/dt
        angle=math.atan2(math.sin(b['pose'][2]-a['pose'][2]),math.cos(b['pose'][2]-a['pose'][2]))
        return dict(stamp=stamp,pose=(a['pose'][0]+f*(b['pose'][0]-a['pose'][0]),
            a['pose'][1]+f*(b['pose'][1]-a['pose'][1]),a['pose'][2]+f*angle),
            velocity=tuple(x+f*(y-x) for x,y in zip(a['velocity'],b['velocity'])))

    def latest(self, now, max_age):
        if self.samples and -.2<=now-self.samples[-1]['stamp']<=max_age:
            return self.samples[-1]
        return None


def mean_pose(values):
    return (statistics.mean(p[0] for p in values),statistics.mean(p[1] for p in values),
            math.atan2(sum(math.sin(p[2]) for p in values),sum(math.cos(p[2]) for p in values)))


def number(value):
    try:
        result = float(value)
        return result if math.isfinite(result) else None
    except (TypeError, ValueError):
        return None


def validate_arrival_result(goal, config):
    """Keep raw Action status, but do not score a contradicted success as arrival."""
    if goal.get('result') != 'succeeded' or not goal.get('target_source'):
        return
    distance, yaw = number(goal.get('position_error_m')), number(goal.get('yaw_error_deg'))
    navigation = config.get('navigation', {})
    if ((distance is not None and distance > navigation.get('xy_goal_tolerance', 0.10)) or
            (yaw is not None and yaw > math.degrees(navigation.get('yaw_goal_tolerance', 0.15)))):
        goal['result'] = 'inconsistent_success'


def command_snapshot(data, age, rates):
    """Keep source ages at the bridge's observation time, not the report time.

    The bridge samples at 20 Hz but reports at 2 Hz. Extrapolating source ages
    between reports invents dropouts while those sources keep arriving. Only
    the bridge's actual blocking decisions are evidence of a source timeout.
    """
    row = dict(cmd_status_age_s=age)
    if not 0 <= age <= 1.5:
        row.update(state='status_missing', blocked='status_observation_timeout')
        return row
    row.update(state=data.get('state', ''), blocked='|'.join(data.get('blocked', [])),
               guard_scale=data.get('collision_guard_scale'),
               output_reason=data.get('output_reason'),
               _no_motion_s=data.get('requested_without_motion_s', 0))
    diagnostic = data.get('control_diagnostics') or {}
    for key in ('nav2_zero_count', 'fsm_id', 'fsm_age_s', 'fsm_read_code'):
        row[key] = diagnostic.get(key)
    for key in ('send_hz', 'send_count', 'call_max_ms', 'send_max_gap_ms', 'error_count',
                'approval_timeout_stops'):
        row['sdk_'+key] = diagnostic.get(key)
    row['sdk_output_reason'] = diagnostic.get('last_reason')
    observation = data.get('collision_observation', {})
    nearest = observation.get('nearest_points', [])
    row.update(guard_observed_points=observation.get('observed_points'),
               guard_retained_points=observation.get('retained_points'),
               guard_braking_time_s=observation.get('braking_time_s'),
               guard_nearest_m=min((math.hypot(*p) for p in nearest), default=None))
    for key, prefix in [('input', 'request'), ('output', 'output')]:
        values = data.get(key, [])
        if isinstance(values, list) and len(values) == 3:
            row.update(zip([prefix+'_vx_mps', prefix+'_vy_mps', prefix+'_wz_rps'], values))
    for name in ['cmd', 'controller', 'odom', 'cloud', 'marking', 'localization']:
        info = data.get('input_metrics', {}).get(name, {})
        row[name+'_age_s'] = number(info.get('age_s', data.get('last_valid_age_s', {}).get(name)))
        row[name+'_hz'] = rates.get(name)
    return row


def control_diagnostics_summary(trace):
    """只汇总实际观测；硬件SDK信息缺失时不为仿真或旧报告补零。"""
    def values(key):
        return [v for row in trace if (v := number(row.get(key))) is not None]
    def increments(key):
        samples = values(key)
        return sum(b-a if b>=a else b for a,b in zip(samples,samples[1:])) if len(samples)>1 else None
    modes = []
    for row in trace:
        mode, age = number(row.get('fsm_id')), number(row.get('fsm_age_s'))
        if mode is not None and age is not None and 0<=age<=3 and int(mode) not in modes:
            modes.append(int(mode))
    rates = values('sdk_send_hz')
    return dict(fsm_ids=modes, sdk_hz=statistics.median(rates) if rates else None,
                call_max_ms=max(values('sdk_call_max_ms'), default=None),
                gap_max_ms=max(values('sdk_send_max_gap_ms'), default=None),
                errors=increments('sdk_error_count'), nav2_zeros=increments('nav2_zero_count'),
                approval_stops=increments('sdk_approval_timeout_stops'))


def navigation_fault(row, source):
    # This also repairs charts rebuilt from older CSVs whose ages were
    # extrapolated. Stale status is unknown, never a source timeout diagnosis.
    if row.get('state') in ('', 'status_missing'):
        return False
    # The supervisor deliberately halts FollowPath while waiting. Its absent
    # commands are expected; actual lidar/odometry/localization faults remain.
    if source in ('cmd', 'controller') and row.get('recovery_state') in (
            'waiting_route', 'waiting_sensors', 'waiting_map', 'waiting_transform'):
        return False
    return source in row.get('blocked', '').split('|')


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def heading(q):
    values = [q.x, q.y, q.z, q.w]
    norm = sum(v*v for v in values)
    if not all(math.isfinite(v) for v in values) or norm < 1e-12:
        raise ValueError('invalid orientation')
    x, y, z, w = [v / math.sqrt(norm) for v in values]
    return math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))


def angle_distance(a, b):
    return abs(math.atan2(math.sin(a-b), math.cos(a-b)))


def digest(path):
    path = Path(path)
    return hashlib.sha256(path.read_bytes()).hexdigest() if path.is_file() else None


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


class ObservationFreshness:
    """Read-only recorder: simulated data ages with ROS time, paused clock expires."""
    def __init__(self, simulated=False):
        self.simulated=simulated
        self.last_ros=-math.inf
        self.advanced_wall=-math.inf

    def valid(self, stamp, received_wall, now, ros_now, timeout):
        if self.simulated:
            if ros_now>self.last_ros:self.advanced_wall=now
            elif ros_now<self.last_ros:self.advanced_wall=-math.inf
            self.last_ros=ros_now
            receipt_valid=0<=now-self.advanced_wall<=.6
        else:
            receipt_valid=0<=now-received_wall<=timeout
        return receipt_valid and -.2<=ros_now-stamp<=timeout


class Metrics:
    """Pure aggregation, independent of ROS and the Unitree SDK."""
    def __init__(self, config, mode, start_ros, writer, start_mono=None):
        self.config, self.mode, self.writer = config, mode, writer
        self.start_ros = start_ros
        self.start_mono = time.monotonic() if start_mono is None else start_mono
        self.clock_pairs = deque([(self.start_mono, start_ros)], maxlen=1024)
        self.last_ros = start_ros
        self.goals = {}
        self.targets = deque(maxlen=32)
        self.named_targets = {}
        self.planners = deque(maxlen=4096)
        self.seen_planners = set()
        self.preemptions = deque(maxlen=32)
        self.samples = 0
        self.target_requests = 0
        self.first_localization_s = None
        self.previous_sample = None
        self.max_sample_gap_s = 0.0
        self.gap_limit = max(0.6, 2.5/config.get('evaluation', {}).get('sample_rate', 5.0))

    def observe_clock(self, now, ros_now):
        self.last_ros = ros_now
        if ros_now > self.clock_pairs[-1][1]:
            self.clock_pairs.append((now, ros_now))

    def wall_time(self, ros_stamp):
        # /clock may run slower than wall time. Never add wall seconds to a
        # ROS epoch to identify preemption or backdate an Action's acceptance.
        pairs = self.clock_pairs
        for i in range(len(pairs)-1, 0, -1):
            a, b = pairs[i-1], pairs[i]
            if ros_stamp >= a[1]:
                fraction = min(1., max(0., (ros_stamp-a[1])/(b[1]-a[1])))
                return a[0]+fraction*(b[0]-a[0])
        return pairs[0][0]

    def active(self):
        candidates = [g for g in self.goals.values() if not g.get('_ended')]
        return max(candidates, key=lambda g: g['_start_ros']) if candidates else None

    def diagnostic_goal(self, now):
        goal = self.active()
        if goal:
            return goal
        recent = [g for g in self.goals.values() if g['_ended'] and not g['_written']
                  and 0 <= now-g['_end_mono'] <= .5]
        return max(recent, key=lambda g: g['_end_mono']) if recent else None

    def recovery(self, data, now):
        goal = self.diagnostic_goal(now)
        if goal:
            state = data.get('state', '')
            goal['_last_recovery'] = state
            if state in TERMINAL_REASONS:
                goal['_terminal_reason'] = TERMINAL_REASONS[state], now

    def diagnostic(self, source, message, now):
        goal = self.diagnostic_goal(now)
        clue = log_failure_clue(source+': '+message)
        if goal and clue:
            goal['_failure_clue'] = clue, now

    def simulation_failure(self, data, now, pose, ros_now, truth=None):
        if not data.get('failed'):
            return
        goal=self.active()
        if goal is None:
            return
        reason={'pedestrian_contact':'仿真检测到机器人与行人发生接触',
                'obstacle_contact':'仿真检测到机器人与桌椅或设备发生接触',
                'fallen_or_invalid_state':'仿真检测到跌倒或物理状态异常'}.get(
                    data.get('reason'),'仿真进程明确报告试验失败')
        links=data.get('contact_links') or []
        if links:
            reason+='：'+'；'.join(sorted({str(p.get('robot_link'))+' / '+str(p.get('obstacle')) for p in links}))
        goal.update(failure_reason=reason,failure_source='simulation_contact')
        # Keep the Action status intact; this outcome is independent physical
        # evidence, not a fabricated Action abort.
        self.end_goal(goal,'failed',now,pose,ros_now,truth)
        self.write_goal(goal,pose,'terminal_snapshot' if pose else 'missing_pose',truth)

    def target(self, pose, ros_time):
        # A PoseStamped does not contain the Action UUID. Match by its request time.
        self.target_requests += 1
        self.targets.append(dict(pose=pose, stamp=ros_time, used=False))
        for g in self.goals.values():
            if g['_acceptance_known'] and not g.get('target_source') and not g.get('_written'):
                self.attach_target(g)

    def attach_target(self, g):
        if g['action'] != 'navigate_to_pose':
            return
        exact=self.named_targets.get(g['goal_id'])
        if exact:
            g['target_x_m'],g['target_y_m'],g['target_yaw_rad']=exact['pose']
            g.update(target_source='named_station',target_name=exact['name'],target_cycle=exact['cycle'])
            return
        candidates = [p for p in self.targets if not p['used']
                      and -0.3 <= g['_start_ros']-p['stamp'] <= 3]
        if candidates:
            candidate = min(candidates, key=lambda p: abs(g['_start_ros']-p['stamp']))
            candidate['used'] = True
            g['target_x_m'], g['target_y_m'], g['target_yaw_rad'] = candidate['pose']
            g['target_source'] = 'goal_pose'

    def named_target(self,data):
        """Associate saved poses by Action UUID, independent of message order."""
        key=data.get('goal_id','');pose=data.get('pose',[])
        if (not isinstance(key,str) or not re.fullmatch('[0-9a-f]{32}',key) or data.get('frame_id')!='map'
                or not isinstance(pose,list) or len(pose)!=3 or any(number(v) is None for v in pose)):
            return
        self.named_targets[key]=dict(pose=pose,name=str(data.get('name',''))[:40],cycle=data.get('cycle',''))
        if len(self.named_targets)>500:self.named_targets.pop(next(iter(self.named_targets)))
        goal=self.goals.get(key)
        if goal and not goal.get('_written'):self.attach_target(goal)

    def ensure_goal(self, goal_id, action, accepted_ros, now, ros_now, acceptance_known=True):
        self.observe_clock(now, ros_now)
        accepted_wall = self.wall_time(accepted_ros)
        if goal_id in self.goals:
            g = self.goals[goal_id]
            if acceptance_known and not g['_acceptance_known']:
                g.update(_acceptance_known=True, _start_ros=accepted_ros,
                         _start_mono=accepted_wall,
                         start_s=accepted_wall-self.start_mono, partial=int(accepted_ros < self.start_ros-0.2))
                self.attach_target(g)
            return g
        if len(self.goals) >= 5000:
            raise RuntimeError('单次记录超过 5000 个目标，请结束本轮评价后重新开始')
        g = dict.fromkeys(GOAL_FIELDS, '')
        g.update(goal_id=goal_id, action=action, mode=self.mode,
                 partial=int(accepted_ros < self.start_ros-0.2), start_s=accepted_wall-self.start_mono,
                 planning_attempts=0, replans=0, recoveries=0, pause_count=0,
                 distance_m=0.0, velocity_distance_m=0.0, max_speed_mps=0.0,
                 reverse_m=0.0, lateral_m=0.0, turn_time_s=0.0,
                 pause_time_s=0.0, longest_pause_s=0.0, guard_stop_count=0,
                 guard_slow_time_s=0.0, requested_without_motion_s=0.0, data_missing_time_s=0.0,
                 camera_stall_count=0, camera_max_gap_s=0.0, _camera_baseline=None,
                 camera_unknown_time_s=0.0,
                 _camera_fps_sum=0.0, _camera_fps_count=0, _camera_seen=False,
                 _start_ros=accepted_ros, _start_mono=accepted_wall, _last_sample=None, _last_sample_ros=None,
                 _previous_odom=None, _pause_start=None, _pause_reasons=Counter(),
                 _pause_why=set(), _guard_stopped=False, _planner_ids=set(),
                 _ended=False, _written=False, _settle=[], _terminal_pose=None,
                 _acceptance_known=acceptance_known)
        self.goals[goal_id] = g
        if acceptance_known:
            self.attach_target(g)
        for event in self.planners:
            if accepted_ros-0.05 <= event[1] <= ros_now:
                self.attach_planner(g, *event)
        return g

    def status(self, action, statuses, now, ros_now, terminal_pose=None, recoveries=None, terminal_truth=None):
        # Create newly accepted goals before resolving the old goal's terminal state.
        for goal_id, accepted_ros, state in statuses:
            if state in (1, 2, 3):
                self.ensure_goal(goal_id, action, accepted_ros, now, ros_now)
        for goal_id, accepted_ros, state in sorted(statuses, key=lambda item: item[1]):
            if state not in (1, 2, 3, 4, 5, 6):
                continue
            if goal_id not in self.goals and state >= 4 and accepted_ros < self.start_ros-0.2:
                continue  # Transient-local history from a previous navigation run.
            g = self.ensure_goal(goal_id, action, accepted_ros, now, ros_now)
            if recoveries:
                g['recoveries'] = max(g['recoveries'], int(recoveries.get(goal_id, 0)))
            if not g['_ended'] and state in RESULTS:
                g['action_status'] = state
                self.end_goal(g, RESULTS[state], now, terminal_pose, ros_now, terminal_truth)

    def replaced(self, g):
        return (g['result'] == 'failed' and any(abs(stamp-g['_end_ros']) < 1.0 for stamp in self.preemptions)
                and any(other['action'] == g['action'] and g['_start_ros'] < other['_start_ros'] <= g['_end_ros']+0.1
                        for other in self.goals.values()))

    def feedback(self, goal_id, action, elapsed, recoveries, now, ros_now):
        g = self.ensure_goal(goal_id, action, ros_now-max(0, elapsed), now, ros_now, acceptance_known=False)
        g['recoveries'] = max(g['recoveries'], int(recoveries))

    def attach_planner(self, g, goal_id, accepted_ros):
        if goal_id not in g['_planner_ids']:
            g['_planner_ids'].add(goal_id)
            g['planning_attempts'] = len(g['_planner_ids'])

    def planner(self, goal_id, accepted_ros):
        if goal_id in self.seen_planners or accepted_ros < self.start_ros-0.2:
            return
        if len(self.seen_planners) >= 4096:
            self.seen_planners.clear()
        self.seen_planners.add(goal_id)
        self.planners.append((goal_id, accepted_ros))
        candidates = [g for g in self.goals.values()
                      if g['_start_ros']-0.05 <= accepted_ros
                      and (not g['_ended'] or accepted_ros <= g['_end_ros'])]
        if candidates:
            self.attach_planner(max(candidates, key=lambda g: g['_start_ros']), goal_id, accepted_ros)

    def plan(self, points, signature=None):
        g = self.active()
        if g and points:
            encoded = json.dumps(points, separators=(',', ':'), allow_nan=False)
            signature = signature or encoded
            if not g['first_plan']:
                g['first_plan'] = encoded
            elif signature != g.get('_last_plan_signature'):
                g['replans'] += 1
            g['_last_plan_signature'] = signature
            g['last_plan'] = encoded

    def close_pause(self, g, now):
        if g['_pause_start'] is not None:
            duration = max(0, now-g['_pause_start'])
            if duration >= 1.0:
                g['pause_count'] += 1
                g['pause_time_s'] += duration
                g['longest_pause_s'] = max(g['longest_pause_s'], duration)
                for reason in g['_pause_why']:
                    g['_pause_reasons'][reason] += 1
        g['_pause_start'] = None
        g['_pause_why'] = set()

    def end_goal(self, g, result, now, pose, ros_now=None, truth=None):
        if g['_ended']:
            return
        self.close_pause(g, now)
        g.update(result=result, end_s=now-self.start_mono,
                 duration_s=max(0, now-g['_start_mono']), _ended=True,
                 _end_ros=self.last_ros if ros_now is None else ros_now, _end_mono=now,
                 _terminal_pose=pose,_terminal_truth=truth)
        if result not in ('succeeded', 'failed'):
            self.write_goal(g, pose, 'terminal_snapshot' if pose else 'missing_pose',truth)

    def write_goal(self, g, pose, method, truth=None):
        if g['_written']:
            return
        g['measurement'] = method
        if pose is not None:
            g['end_x_m'], g['end_y_m'], g['end_yaw_rad'] = pose
            if g['target_source']:
                g['position_error_m'] = math.hypot(pose[0]-g['target_x_m'], pose[1]-g['target_y_m'])
                g['yaw_error_deg'] = math.degrees(angle_distance(pose[2], g['target_yaw_rad']))
        if truth is not None:
            g['truth_end_x_m'],g['truth_end_y_m'],g['truth_end_yaw_rad']=truth
            g['truth_measurement']=method
            if pose is not None:
                g['end_localization_error_m']=math.hypot(pose[0]-truth[0],pose[1]-truth[1])
            if g['target_source']:
                g['truth_position_error_m']=math.hypot(truth[0]-g['target_x_m'],truth[1]-g['target_y_m'])
                g['truth_yaw_error_deg']=math.degrees(angle_distance(truth[2],g['target_yaw_rad']))
                nav=self.config.get('navigation',{})
                g['truth_arrival_ok']=int(g['truth_position_error_m']<=nav.get('xy_goal_tolerance',.1) and
                    g['truth_yaw_error_deg']<=math.degrees(nav.get('yaw_goal_tolerance',.15)))
        validate_arrival_result(g, self.config)
        if g['result'] == 'failed':
            for key, source in [('_terminal_reason', 'recovery_status'), ('_failure_clue', 'log_clue')]:
                if key in g and -3 <= g[key][1]-g['_end_mono'] <= .5:
                    g['failure_reason'], g['failure_source'] = g[key][0], source
                    break
        if g['result'] in ('failed', 'inconsistent_success'):
            g['failure_reason'], g['failure_source'] = goal_end_reason(g, self.config)
        g['mean_speed_mps'] = g['velocity_distance_m']/max(g['_end_ros']-g['_start_ros'], 1e-6)
        if self.mode in ('gazebo','mujoco'):
            g['sim_duration_s']=max(0.,g['_end_ros']-g['_start_ros'])
        if g['_camera_fps_count']:
            g['camera_mean_receive_fps'] = g['_camera_fps_sum']/g['_camera_fps_count']
        if not g['_camera_seen']:
            g['camera_stall_count'], g['camera_max_gap_s'], g['camera_mean_receive_fps'] = '', '', ''
        for component in ['reverse', 'lateral']:
            g[component+'_pct'] = (100*g[component+'_m']/g['velocity_distance_m']
                                  if g['velocity_distance_m'] > 0.02 else '')
        g['pause_reasons'] = json.dumps(dict(g['_pause_reasons']), ensure_ascii=False)
        row = {key: round(value, 6) if isinstance(value, float) else value
               for key, value in g.items() if key in GOAL_FIELDS}
        self.writer.put('goal', row)
        g['_written'] = True

    def sample(self, row, now, pose, odom, ros_now=None, truth=None):
        ros_now = self.start_ros+now-self.start_mono if ros_now is None else ros_now
        self.observe_clock(now, ros_now)
        self.samples += 1
        gap = 0 if self.previous_sample is None else max(0, now-self.previous_sample)
        self.previous_sample = now
        self.max_sample_gap_s = max(self.max_sample_gap_s, gap)
        row['sample_gap_s'] = gap
        if pose is not None and self.first_localization_s is None:
            self.first_localization_s = now-self.start_mono
        g = self.active()
        row.update(t_s=round(now-self.start_mono, 4), goal_id=g['goal_id'] if g else '',
                   pose_valid=int(pose is not None))
        if pose is not None:
            row.update(x_m=pose[0], y_m=pose[1], yaw_rad=pose[2])
        if odom is not None:
            row['speed_mps']=math.hypot(*odom['velocity'][:2])
        if truth is not None:
            row.update(truth_pose_valid=1,truth_x_m=truth[0],truth_y_m=truth[1],truth_yaw_rad=truth[2])
            if pose is not None:
                row['localization_error_m']=math.hypot(pose[0]-truth[0],pose[1]-truth[1])
                row['localization_yaw_error_deg']=math.degrees(angle_distance(pose[2],truth[2]))
        if g:
            last = g['_last_sample']
            dt = 0 if last is None else max(0, now-last)
            g['_last_sample'] = now
            motion_dt = 0 if g['_last_sample_ros'] is None else max(0., ros_now-g['_last_sample_ros'])
            g['_last_sample_ros'] = ros_now
            valid = odom is not None and dt <= self.gap_limit
            if not valid:
                g['data_missing_time_s'] += dt
                g['_previous_odom'] = None
                self.close_pause(g, now-dt)
            else:
                vx, vy, wz = odom['velocity']
                speed = math.hypot(vx, vy)
                moving = speed >= 0.02 or abs(wz) >= 0.03
                if moving and g['first_motion_s'] == '':
                    g['first_motion_s'] = now-g['_start_mono']
                if speed >= 0.02:
                    g['velocity_distance_m'] += speed*motion_dt
                    g['reverse_m'] += max(-vx, 0)*motion_dt
                    g['lateral_m'] += abs(vy)*motion_dt
                g['max_speed_mps'] = max(g['max_speed_mps'], speed)
                if speed < 0.02 and abs(wz) >= 0.03:
                    g['turn_time_s'] += dt
                previous = g['_previous_odom']
                if previous and odom['stamp'] > previous['stamp']:
                    distance = math.hypot(odom['x']-previous['x'], odom['y']-previous['y'])
                    bound = 3*self.config['max_forward_speed']*(odom['stamp']-previous['stamp'])+0.05
                    if distance <= bound:
                        g['distance_m'] += distance
                    else:
                        g['data_missing_time_s'] += dt
                g['_previous_odom'] = odom
                near_goal = (pose is not None and g['target_source'] and
                             math.hypot(pose[0]-g['target_x_m'], pose[1]-g['target_y_m']) <= 0.3)
                if not moving and g['first_motion_s'] != '' and not near_goal:
                    if g['_pause_start'] is None:
                        g['_pause_start'] = now-dt
                    reasons = [r for r in row.get('blocked', '').split('|') if r and navigation_fault(row, r)]
                    g['_pause_why'].update(reasons)
                    if row.get('recovery_state', '').startswith('waiting_'):
                        g['_pause_why'].add(row['recovery_state'])
                    elif not reasons:
                        g['_pause_why'].add(row.get('state') or 'unknown')
                else:
                    self.close_pause(g, now)
            scale = number(row.get('guard_scale'))
            stopped = 'collision_' in row.get('blocked', '')
            if stopped and not g['_guard_stopped']:
                g['guard_stop_count'] += 1
            g['_guard_stopped'] = stopped
            if scale is not None and 0 < scale < 1:
                g['guard_slow_time_s'] += min(dt, self.gap_limit)
            g['requested_without_motion_s'] = max(g['requested_without_motion_s'],
                                                row.get('_no_motion_s', 0) or 0)
            counter = number(row.get('camera_stall_count'))
            camera_known = row.get('camera_state') in ('streaming', 'stale')
            g['_camera_seen'] = g['_camera_seen'] or (camera_known and (number(row.get('camera_received_frames')) or 0) > 0)
            if not camera_known:
                g['camera_unknown_time_s'] += min(dt, self.gap_limit)
            if counter is not None:
                if g['_camera_baseline'] is None:
                    g['_camera_baseline'] = counter-(1 if row.get('camera_state') == 'stale' else 0)
                g['camera_stall_count'] = max(g['camera_stall_count'], int(counter-g['_camera_baseline']))
                # Use the receiver's measured gap, not an age extrapolated from
                # a one-Hz status message (which can overstate a resumed freeze).
                if counter > g['_camera_baseline']:
                    gap = (row.get('camera_source_age_s') if row.get('camera_state') == 'stale'
                           else row.get('camera_last_stall_s'))
                    g['camera_max_gap_s'] = max(g['camera_max_gap_s'], number(gap) or 0)
            if row.get('camera_state') in ('streaming', 'stale'):
                rate = number(row.get('camera_receive_fps'))
                if rate is not None:
                    g['_camera_fps_sum'] += rate
                    g['_camera_fps_count'] += 1
        # Allow two motion-clock seconds for a stationary mean; simulations
        # also have a ten-second wall limit if paused or severely overloaded.
        for ended in self.goals.values():
            if not ended['_ended'] or ended['_written']:
                continue
            simulated=self.mode in ('gazebo','mujoco')
            elapsed = ros_now-ended['_end_ros'] if simulated else now-ended['_end_mono']
            if ended['result'] in ('failed', 'replaced'):
                if self.replaced(ended):
                    ended['result'] = 'replaced'
                if elapsed >= 0.5:
                    fallback = ended['_terminal_pose']
                    self.write_goal(ended, fallback, 'terminal_snapshot' if fallback else 'missing_pose',ended.get('_terminal_truth'))
                continue
            stationary = odom is not None and math.hypot(*odom['velocity'][:2]) < 0.02 and abs(odom['velocity'][2]) < 0.03
            if g is None and pose is not None and stationary:
                ended['_settle'].append((ros_now if simulated else now, pose,truth))
                if ended['_settle'][-1][0]-ended['_settle'][0][0] >= 0.8:
                    values = [item[1] for item in ended['_settle']]
                    truth_values=[item[2] for item in ended['_settle'] if item[2] is not None]
                    truth_mean=mean_pose(truth_values) if len(truth_values)==len(values) else None
                    self.write_goal(ended, mean_pose(values), 'stationary_mean_0.8s',truth_mean)
            else:
                ended['_settle'].clear()
            if not ended['_written'] and (g is not None or elapsed >= 2 or now-ended['_end_mono']>=10):
                fallback = ended['_terminal_pose']
                self.write_goal(ended, fallback, 'terminal_snapshot' if fallback else 'missing_pose',ended.get('_terminal_truth'))
        self.writer.put('trace', row)

    def close(self, now, pose, ros_now=None, truth=None):
        for g in self.goals.values():
            if not g['_ended']:
                self.end_goal(g, 'interrupted', now, pose, ros_now,truth)
            if not g['_written']:
                if self.replaced(g):
                    g['result'] = 'replaced'
                fallback = g['_terminal_pose']
                self.write_goal(g, fallback, 'terminal_snapshot' if fallback else 'missing_pose',g.get('_terminal_truth'))


def load_csv(path, limit=None):
    if not Path(path).is_file():
        return []
    rows = []
    with Path(path).open(encoding='utf-8-sig', errors='replace', newline='') as stream:
        for row in csv.DictReader(stream):
            if None in row or None in row.values():
                continue
            rows.append(row)
            if limit and len(rows) > limit*2:
                rows = rows[::2]
    return rows


def context_from_report(path):
    match = re.search(r'<script id="evaluation-context" type="application/json">(.*?)</script>',
                      Path(path).read_text(), re.S)
    return json.loads(match.group(1)) if match else {}


def session_sort_key(directory):
    """按真实测试开始时间选最近一轮，兼容旧目录和用户自行改过的目录名。"""
    directory = Path(directory)
    try:
        context = context_from_report(directory / 'report.html')
        stamp = context.get('started_unix_s')
        if isinstance(stamp, bool) or not isinstance(stamp, (int, float)) or not math.isfinite(stamp):
            stamp = datetime.fromisoformat(context['started_at']).timestamp()
        if math.isfinite(stamp):
            return stamp, directory.name
    except (OSError, ValueError, TypeError, KeyError):
        pass
    for pattern, fmt in [(r'^\d{8}_\d{6}', '%Y%m%d_%H%M%S'),
                         (r'^\d{4}-\d{2}-\d{2}_\d{2}-\d{2}-\d{2}', '%Y-%m-%d_%H-%M-%S')]:
        match = re.match(pattern, directory.name)
        if match:
            try:
                return datetime.strptime(match.group(), fmt).timestamp(), directory.name
            except ValueError:
                pass
    return directory.stat().st_mtime, directory.name


def basic_report(directory, context, message='记录进行中；结束导航后自动生成图表。'):
    payload = json.dumps(context, ensure_ascii=False, allow_nan=False).replace('<', '\\u003c')
    (Path(directory) / 'report.html').write_text(
        '<!doctype html><html lang="zh-CN"><meta charset="utf-8"><title>导航评价</title>'
        '<body><h1>导航评价</h1><p>'+html.escape(message)+'</p>'
        '<script id="evaluation-context" type="application/json">'+payload+'</script></body></html>',
        encoding='utf-8')


def report_speed_trend(trace, window_s=1.):
    """Display-only time averages; keep missing data and goal changes disconnected.

    The raw CSV and task statistics are never smoothed. Each sample may cover
    only the short interval to the next sample, never an unobserved outage.
    """
    if not math.isfinite(window_s) or window_s <= 0:
        raise ValueError('speed display window must be positive')
    gaps = [number(b.get('t_s'))-number(a.get('t_s')) for a,b in zip(trace,trace[1:])
            if number(a.get('t_s')) is not None and number(b.get('t_s')) is not None
            and 0 < number(b.get('t_s'))-number(a.get('t_s')) <= 5]
    gap_limit = max(.6, 3*statistics.median(gaps)) if gaps else .6
    active_only = any(row.get('goal_id') for row in trace)
    buckets, segment = {}, 0
    for row,nxt in zip(trace,trace[1:]):
        a,b = number(row.get('t_s')),number(nxt.get('t_s'))
        vx,vy = number(row.get('vx_mps')),number(row.get('vy_mps'))
        speed = math.hypot(vx,vy) if vx is not None and vy is not None else number(row.get('speed_mps'))
        same_goal = row.get('goal_id','') == nxt.get('goal_id','')
        if (a is None or b is None or not 0 < b-a <= gap_limit or speed is None
                or not same_goal or (active_only and not row.get('goal_id'))):
            segment += 1
            continue
        while a < b-1e-9:
            index = math.floor((a+1e-9)/window_s)
            end = min(b,(index+1)*window_s)
            dt = end-a
            item = buckets.setdefault((segment,index),[0.,0.,0.,0.])
            item[0] += dt;item[1] += speed*dt
            wz = number(row.get('wz_rps'))
            if wz is not None: item[2] += wz*dt;item[3] += dt
            a = end
    times,speeds,turns = [],[],[]
    previous = None
    for (segment,index),v in sorted(buckets.items()):
        if previous is not None and (segment != previous[0] or index > previous[1]+1):
            times.append(math.nan);speeds.append(math.nan);turns.append(math.nan)
        times.append((index+.5)*window_s);speeds.append(v[1]/v[0])
        turns.append(math.degrees(v[2]/v[3]) if v[3] else math.nan)
        previous = segment,index
    return dict(t=times,speed=speeds,turn=turns,window_s=window_s)


def report_arrival_values(goal, is_simulation):
    """Prefer independent simulation truth, explicitly label estimate fallback."""
    pos,yaw = number(goal.get('truth_position_error_m')),number(goal.get('truth_yaw_error_deg'))
    if is_simulation and (pos is not None or yaw is not None):
        return pos,yaw,'仿真真值'
    return number(goal.get('position_error_m')),number(goal.get('yaw_error_deg')),'定位估计'


def build_report(directory, context=None):
    """Runs after recording; all plots are embedded, with no network assets."""
    directory = Path(directory).resolve()
    context = context or context_from_report(directory / 'report.html')
    goals = load_csv(directory / 'goals.csv')
    # Apply the same audit when regenerating an old report. Original CSV status
    # codes remain evidence; this never rewrites historical measurements.
    for goal in goals:
        validate_arrival_result(goal, context.get('hardware', {}))
    add_failure_evidence(goals, directory, context)
    trace = load_csv(directory / 'trace.csv', limit=6000)
    eligible = [g for g in goals if g.get('partial') != '1'
                and g.get('result') in ('succeeded', 'failed', 'inconsistent_success')]
    success = [g for g in eligible if g['result'] == 'succeeded']
    errors = [number(g.get('position_error_m')) for g in success]
    errors = [value*100 for value in errors if value is not None]
    manual_errors = [number(g.get('manual_position_error_cm')) for g in success]
    manual_errors = [value for value in manual_errors if value is not None and value >= 0]
    fmt = lambda value, digits=2: '—' if number(value) is None else f'{float(value):.{digits}f}'
    figures, warnings = [], list(context.get('warnings', []))
    speed_figure=truth_figure=raw_speed_figure=turn_figure=None
    is_simulation=context.get('mode') in ('gazebo','mujoco')
    truth_goals=[g for g in success if number(g.get('truth_position_error_m')) is not None] if is_simulation else []
    if context.get('source_age_basis') != 'bridge_snapshot':
        warnings.append('旧版 CSV 的输入年龄含状态上报等待时间；本报告时间线已改用速度出口实际保护状态，原始 CSV 保留。')
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        import numpy as np
        from matplotlib import font_manager
        font = Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
        if font.exists():
            font_manager.fontManager.addfont(str(font))
            plt.rcParams['font.family'] = font_manager.FontProperties(fname=str(font)).get_name()
        plt.rcParams.update({'axes.unicode_minus': False, 'font.size': 11,
            'axes.spines.top':False,'axes.spines.right':False,
            'axes.labelcolor':'#526779','xtick.color':'#526779','ytick.color':'#526779',
            'axes.edgecolor':'#c2cdd5','grid.color':'#dfe6ec'})

        def save(fig, title):
            buffer = io.BytesIO()
            fig.savefig(buffer, format='png', dpi=120, bbox_inches='tight')
            plt.close(fig)
            figures.append((title, base64.b64encode(buffer.getvalue()).decode()))

        def series(key):
            return np.array([number(row.get(key)) if number(row.get(key)) is not None else np.nan for row in trace])

        if trace:
            t = series('t_s')
            fig, ax = plt.subplots(figsize=(10, 6))
            map_info = context.get('map', {})
            map_path = Path(map_info.get('image', ''))
            if map_info.get('snapshot_png') or (map_path.is_file() and digest(map_path) == map_info.get('sha256')):
                from PIL import Image
                from matplotlib.transforms import Affine2D
                if map_info.get('snapshot_png'):
                    image = Image.open(io.BytesIO(base64.b64decode(map_info['snapshot_png'])))
                    width, height = map_info['source_size']
                else:
                    image = Image.open(map_path)
                    width, height = image.size
                    image.thumbnail((1200, 1200))
                    snapshot = io.BytesIO()
                    image.save(snapshot, format='PNG')
                    map_info.update(snapshot_png=base64.b64encode(snapshot.getvalue()).decode(), source_size=[width, height])
                resolution = map_info['resolution']
                ox, oy, yaw = map_info['origin']
                transform = Affine2D().rotate(yaw).translate(ox, oy)+ax.transData
                ax.imshow(image, cmap='gray', origin='upper', extent=(0, width*resolution, 0, height*resolution),
                          transform=transform, alpha=0.65)
                corners = np.array([[0, 0], [width*resolution, 0], [0, height*resolution], [width*resolution, height*resolution]])
                rotation = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
                ax.update_datalim(corners @ rotation.T+[ox, oy])
            elif map_info:
                warnings.append('地图文件缺失或已更换，轨迹图未叠加地图。')
            valid = series('pose_valid') == 1
            x, y = series('x_m'), series('y_m')
            x[~valid], y[~valid] = np.nan, np.nan
            ax.plot(x, y, color='#146b84', linewidth=2, label='定位估计轨迹')
            if is_simulation and any(number(r.get('truth_x_m')) is not None for r in trace):
                ax.plot(series('truth_x_m'),series('truth_y_m'),color='#36a06b',linewidth=1.5,label='仿真真值轨迹')
            shown_results = set()
            for index, goal in enumerate(goals):
                gx, gy = number(goal.get('target_x_m')), number(goal.get('target_y_m'))
                if gx is not None and gy is not None:
                    result = goal.get('result')
                    if result == 'succeeded' and str(goal.get('truth_arrival_ok'))=='0':
                        color, marker, label = '#ae651d', 'D', '系统成功、真值超差'
                    elif result == 'succeeded':
                        color, marker, label = '#258461', '*', '成功目标'
                    elif result in ('failed', 'inconsistent_success'):
                        color, marker, label = '#bf5144', 'X', '未到达目标'
                    else:
                        color, marker, label = '#b78027', 'D', '取消/中断等其他目标'
                    ax.scatter([gx], [gy], marker=marker, s=95, color=color,
                               label=label if label not in shown_results else None, zorder=5)
                    shown_results.add(label)
                    ax.annotate(str(index+1), (gx, gy), xytext=(5, 5), textcoords='offset points')
            ax.set(xlabel='地图 x / m', ylabel='地图 y / m', title='机器人走过的路线与目标位置')
            plot_x = list(x[np.isfinite(x)])
            plot_y = list(y[np.isfinite(y)])
            for goal in goals:
                gx, gy = number(goal.get('target_x_m')), number(goal.get('target_y_m'))
                if gx is not None and gy is not None:
                    plot_x.append(gx)
                    plot_y.append(gy)
            if plot_x and plot_y:
                padding = max(0.5, 0.12*max(max(plot_x)-min(plot_x), max(plot_y)-min(plot_y)))
                ax.set_xlim(min(plot_x)-padding, max(plot_x)+padding)
                ax.set_ylim(min(plot_y)-padding, max(plot_y)+padding)
            ax.set_aspect('equal', adjustable='box')
            ax.legend(loc='best')
            ax.grid(alpha=0.15)
            save(fig, '蓝线：定位估计轨迹；绿线：仿真真值轨迹（如有）。编号对应目标结果表，路径空白处表示定位数据缺失。')

            # User-facing speed: one readable trend. Instantaneous gait motion
            # belongs in diagnostics, not on top of the navigation estimate.
            duration=max(0.,float(np.nanmax(t)-np.nanmin(t))) if np.isfinite(t).any() else 0.
            window=max(1.,math.ceil(duration/1200))
            trend=report_speed_trend(trace,window)
            if trend['t']:
                fig,ax=plt.subplots(figsize=(10,2.8))
                if len(goals)<=10:
                    for i,g in enumerate(goals,1):
                        start,end=number(g.get('start_s')),number(g.get('end_s'))
                        if start is not None and end is not None and end>start:
                            if i%2: ax.axvspan(start,end,color='#edf3f8',alpha=.6,zorder=0)
                            ax.text((start+end)/2,1.02,f'目标 {i}',transform=ax.get_xaxis_transform(),
                                    ha='center',va='bottom',fontsize=9,color='#617586')
                ax.plot(trend['t'],trend['speed'],color='#2478a9',linewidth=2)
                ax.set(xlabel='本轮记录时间 / s',ylabel='行走速度 / m/s',ylim=(0,None))
                ax.grid(axis='y',alpha=.65)
                save(fig,f'蓝线表示里程计估计的行走速度，每 {window:g} 秒取平均。0 表示平移很小；空白表示没有有效数据或任务切换。上方目标编号（如有）用于区分不同任务。')
                speed_figure=figures.pop()
                fig,ax=plt.subplots(figsize=(10,2.5))
                ax.plot(trend['t'],trend['turn'],color='#976b33',linewidth=1.6)
                ax.axhline(0,color='#b6c2cb',linewidth=.8)
                ax.set(xlabel='本轮记录时间 / s',ylabel='转向速度 / °/s')
                ax.grid(axis='y',alpha=.65)
                save(fig,f'里程计估计，每 {window:g} 秒取时间加权平均。正数为向左转，负数为向右转；接近 0 表示基本不转向。')
                turn_figure=figures.pop()

            fig,axes=plt.subplots(3 if is_simulation and any(number(r.get('truth_speed_mps')) is not None for r in trace) else 2,
                                  1,figsize=(10,6),sharex=True)
            axes[0].plot(t,np.hypot(series('output_vx_mps'),series('output_vy_mps')),color='#6c7886',linewidth=1.1)
            axes[0].set_ylabel('指令 / m/s');axes[0].set_title('安全检查后指令：系统希望机器人走多快',loc='left',fontsize=11)
            axes[1].plot(t,np.hypot(series('vx_mps'),series('vy_mps')),color='#2478a9',linewidth=1.1)
            axes[1].set_ylabel('估计 / m/s');axes[1].set_title('里程计估计：导航使用的速度反馈',loc='left',fontsize=11)
            if is_simulation and any(number(r.get('truth_speed_mps')) is not None for r in trace):
                axes[2].plot(t,series('truth_speed_mps'),color='#39877b',linewidth=.8,alpha=.7)
                axes[2].set_ylabel('真值 / m/s');axes[2].set_title('仿真真值：机身参考点速度，可能包含步态摆动',loc='left',fontsize=11)
            axes[-1].set_xlabel('本轮记录时间 / s')
            finite_speed=np.concatenate([line.get_ydata() for ax in axes for line in ax.lines])
            finite_speed=finite_speed[np.isfinite(finite_speed)]
            upper=max(.1,float(max(finite_speed))*1.05) if len(finite_speed) else .1
            for ax in axes: ax.grid(axis='y',alpha=.5);ax.set_ylim(0,upper)
            fig.tight_layout(h_pad=1.2)
            save(fig,'各速度来源分开显示，纵轴尺度相同；保留原始采样，不作速度平滑。仿真真值尖峰可能来自步态摆动，不能仅凭尖峰认定导航指令抽搐。')
            raw_speed_figure=figures.pop()
            if is_simulation and any(number(r.get('localization_error_m')) is not None for r in trace):
                fig,axes=plt.subplots(2,1,figsize=(10,4),sharex=True)
                axes[0].plot(t,100*series('localization_error_m'),color='#146b84')
                axes[1].plot(t,series('localization_yaw_error_deg'),color='#d97918')
                axes[0].set_ylabel('定位位置偏差 / cm');axes[1].set_ylabel('定位朝向偏差 / °')
                axes[1].set_xlabel('本轮时间 / s')
                for ax in axes: ax.grid(alpha=.2)
                save(fig,'同一时间、同一地图坐标系下，定位估计与仿真真值的差。未用轨迹拟合消除漂移；缺失或无法对齐时留空。')
                truth_figure=figures.pop()

            fig, axes = plt.subplots(3, 1, figsize=(10, 6), sharex=True)
            for ax,component,label,scale in zip(axes,['vx_mps','vy_mps','wz_rps'],
                    ['前后 / m/s','左右 / m/s','转向 / °/s'],[1,1,180/math.pi]):
                ax.plot(t,scale*series('output_'+component),'--',color='#7c8792',label='安全检查后指令',linewidth=1)
                ax.plot(t,scale*series(component),color='#2478a9',label='里程计估计',linewidth=1)
                ax.set_ylabel(label);ax.axhline(0,color='#c3cdd5',linewidth=.7);ax.grid(axis='y',alpha=.5)
            axes[0].legend(loc='upper left',bbox_to_anchor=(0,1.45),ncol=2,frameon=False)
            axes[-1].set_xlabel('本轮记录时间 / s')
            fig.tight_layout()
            save(fig, '前后、左右和转向分开显示，避免混用纵轴。指令被接受不代表机器人已执行；里程计反馈仍是估计。')

            camera_available=any(number(r.get('camera_receive_fps')) is not None or r.get('camera_state') in ('fresh','stale') for r in trace)
            fig, axes = plt.subplots(2 if camera_available else 1, 1, figsize=(10,5 if camera_available else 2.8),sharex=True,squeeze=False)
            axes=axes[:,0]
            events = [('相机停帧', lambda r: r.get('camera_state') == 'stale'),
                      ('障碍保护', lambda r: 'collision_' in r.get('blocked', '')),
                      ('状态观测中断', lambda r: r.get('state') == 'status_missing'),
                      ('点云无效/过时', lambda r: navigation_fault(r, 'cloud') or navigation_fault(r, 'marking')),
                      ('里程计无效/过时', lambda r: navigation_fault(r, 'odom')),
                      ('控制等待/超时', lambda r: navigation_fault(r, 'controller') or navigation_fault(r, 'cmd')),
                      ('定位异常', lambda r: navigation_fault(r, 'localization_health') or
                       navigation_fault(r, 'localization'))]
            if not camera_available: events=events[1:]
            cadence=statistics.median([b-a for a,b in zip(t,t[1:]) if b>a]) if len(t)>1 else .2
            for index, (name, predicate) in enumerate(events):
                active = np.array([predicate(row) and (name=='相机停帧' or bool(row.get('goal_id'))) for row in trace])
                spans=[]
                for i in np.flatnonzero(active):
                    if not math.isfinite(t[i]): continue
                    right=t[i]+min(cadence,t[i+1]-t[i] if i+1<len(t) else cadence)
                    if spans and t[i]<=sum(spans[-1])+1e-6: spans[-1]=(spans[-1][0],right-spans[-1][0])
                    else: spans.append((t[i],max(.001,right-t[i])))
                axes[0].broken_barh(spans,(index-.24,.48),facecolors='#ae7133' if name=='障碍保护' else '#577d9c')
            axes[0].set_yticks(range(len(events)), [item[0] for item in events])
            axes[0].set_title('诊断标记出现的时段',loc='left',fontsize=11)
            axes[0].grid(axis='x',alpha=.3)
            if camera_available:
                axes[1].plot(t, series('camera_receive_fps'),label='相机接纳',color='#2478a9')
                axes[1].plot(t, series('camera_display_fps'),label='本机发布',color='#ae7133',linestyle='--')
                axes[1].set_ylabel('相机 / FPS');axes[1].legend(frameon=False,ncol=2)
            axes[-1].set_xlabel('本轮记录时间 / s')
            fig.tight_layout()
            save(fig, '色条表示相应诊断标记出现，不等于一次任务失败，也不直接证明停顿原因。导航只标记活动目标时段；相机帧率不是 RViz 帧率。')

            fig, ax = plt.subplots(figsize=(10, 3))
            recorder_label = ('记录进程 CPU（整机口径）' if context.get('recorder_cpu_basis') == 'system'
                              else '记录进程 CPU（单核=100%）')
            for key, label in [('cpu_pct', '整机 CPU'), ('memory_pct', '整机内存'), ('recorder_cpu_pct', recorder_label)]:
                ax.plot(t, series(key), label=label)
            ax.set(xlabel='本轮时间 / s', ylabel='使用率 / %', title='资源开销')
            ax.legend(loc='best')
            ax.grid(alpha=0.2)
            save(fig, '资源曲线，用于与关闭记录时的同路线测试对照。')
    except (ImportError, OSError, ValueError, KeyError) as error:
        warnings.append('图表生成受限，CSV 与结果表仍保留：'+str(error))

    def esc(value):
        return html.escape(str(value))

    setup = report_setup(context)
    # Persist a verified old snapshot too: later cache cleanup must not change
    # this report's settings. Unknown historical values stay unknown.
    context['navigation_setup'] = setup
    planner_names = {'smac_2d': 'Smac 2D', 'navfn': 'NavFn', 'mppi': 'MPPI', 'rpp': 'RPP',
        'nav2_smac_planner/SmacPlanner2D': 'Smac 2D', 'nav2_smac_planner::SmacPlanner2D': 'Smac 2D',
        'nav2_navfn_planner/NavfnPlanner': 'NavFn', 'nav2_navfn_planner::NavfnPlanner': 'NavFn',
        'nav2_mppi_controller::MPPIController': 'MPPI',
        'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController': 'RPP'}
    global_name = planner_names.get(setup.get('global_planner'), setup.get('global_planner') or '未记录')
    if setup.get('rectangular_route_check'):
        global_name += ' · 含矩形路线复核'
    local_name = planner_names.get(setup.get('local_planner'), setup.get('local_planner') or '未记录')
    if setup.get('motion_model') == 'Omni':
        local_name += ' · 全向'
    frequencies = setup.get('frequencies', {})
    def hz(key):
        value = number(frequencies.get(key))
        return f'{value:g} Hz' if value is not None else '未记录'
    single, multiple = hz('replan_single'), hz('replan_multiple')
    replan = single if single == multiple else f'单点 {single} / 多点 {multiple}'
    frequency_rows = [('路线重规划', replan), ('局部控制', hz('controller')),
        ('速度平滑', hz('smoother')),
        ('局部地图', '更新 '+hz('local_update_frequency')+' / 发布 '+hz('local_publish_frequency')),
        ('全局地图', '更新 '+hz('global_update_frequency')+' / 发布 '+hz('global_publish_frequency'))]
    setup_html = '<section><h2>本次导航设置</h2><div class="planners"><div><span>全局规划器 · 找路</span><strong>'+esc(global_name)+'</strong></div><div><span>局部规划器 · 跟踪与避障</span><strong>'+esc(local_name)+'</strong></div></div>'
    setup_html += '<div class="frequency-grid">'+''.join('<div><span>'+esc(k)+'</span><strong>'+esc(v)+'</strong></div>' for k,v in frequency_rows)+'</div>'
    setup_html += '<p class="muted">以上为本轮保存的配置值，不是实测运行频率；地图更新是计算，地图发布是向 RViz 等发送结果。'
    if setup.get('source') == 'hardware_only':
        setup_html += '旧记录未保存完整运行配置，缺失项标为“未记录”。'
    elif setup.get('source') == 'verified_historical_yaml':
        setup_html += '旧记录已用配置文件校验值核对，无法核对的项仍留空。'
    setup_html += '</p></section>'

    rows, details, concerns = [], [], []
    reason_labels = dict(recovery_status='明确终止状态', log_clue='日志线索，具体原因未确认',
                         unknown='原因未确认', arrival_check='到达核验', simulation_contact='仿真接触检测')
    for index, goal in enumerate(goals, 1):
        result = goal.get('result', '')
        reason, source = goal_end_reason(goal, context.get('hardware', {}))
        label = RESULT_NAMES.get(result, result or '未记录')
        if result == 'inconsistent_success': label = '未到达（系统报成功）'
        truth_bad = is_simulation and result == 'succeeded' and str(goal.get('truth_arrival_ok')) == '0'
        needs_attention = result in ('failed','inconsistent_success') or truth_bad
        category = 'other' if goal.get('partial')=='1' else ('attention' if needs_attention else ('success' if result == 'succeeded' else 'other'))
        badge = 'good' if result == 'succeeded' else ('bad' if needs_attention else 'neutral')
        gx, gy = number(goal.get('target_x_m')), number(goal.get('target_y_m'))
        target = f'({gx:.2f}, {gy:.2f}) m' if gx is not None and gy is not None else ('多点任务' if goal.get('action') == 'navigate_through_poses' else '目标坐标未记录')
        if goal.get('target_name'):
            target=str(goal['target_name'])+' · 第'+str(goal.get('target_cycle') or 1)+'轮 · '+target
        status = '<span class="badge '+badge+'">'+esc(label)+'</span>'
        if truth_bad:
            status += '<small class="attention-text">真值超出容差</small>'
            reason = '系统按定位估计报告成功，但仿真真值位置或朝向超出容差。'
        pos,yaw,basis = report_arrival_values(goal,is_simulation)
        if result in ('succeeded','inconsistent_success'):
            error_html = '<strong>'+fmt(100*pos if pos is not None else None,1)+' cm</strong><small>朝向 '+fmt(yaw,1)+'° · '+basis+'</small>'
        else:
            error_html = '未到达' if result == 'failed' else '—'
        reason_html = esc(reason or '系统报告到达')
        if reason and source in reason_labels: reason_html += '<small>'+esc(reason_labels[source])+'</small>'
        if goal.get('partial') == '1': status += '<small>中途加入记录</small>'
        cells = ['<a href="#goal-detail-'+str(index)+'"><strong>目标 '+str(index)+'</strong></a><small>'+esc(target)+'</small>',status,
                 fmt(goal.get('duration_s'),1)+' s'+('<small>仿真 '+fmt(goal['sim_duration_s'],1)+' s</small>' if number(goal.get('sim_duration_s')) is not None else ''),
                 fmt(goal.get('distance_m'),2)+' m', error_html,
                 '<strong>'+fmt(goal.get('mean_speed_mps'))+' m/s</strong><small>最高采样 '+fmt(goal.get('max_speed_mps'))+' m/s</small>',
                 fmt(goal.get('pause_count'),0)+' 次<small>'+fmt(goal.get('pause_time_s'),1)+' s</small>',reason_html]
        rows.append('<tr data-result="'+category+'"'+(' class="attention-row"' if needs_attention else '')+'>'+''.join(
            '<td'+(' class="reason"' if k==len(cells)-1 else '')+'>'+v+'</td>' for k,v in enumerate(cells))+'</tr>')
        if needs_attention: concerns.append('<li><a href="#goal-detail-'+str(index)+'">目标 '+str(index)+'</a>：'+esc(reason or '原因尚未确认')+'</li>')
        extra = dict(结束说明=reason or '到达目标', 行走距离米=goal.get('distance_m'),
                     平均速度米每秒=goal.get('mean_speed_mps'),最高采样速度米每秒=goal.get('max_speed_mps'),
                     最长停顿秒=goal.get('longest_pause_s'),起步等待秒=goal.get('first_motion_s'),
                     横移里程占比百分比=goal.get('lateral_pct'),后退里程占比百分比=goal.get('reverse_pct'),
                     规划请求次数=goal.get('planning_attempts'),路径更新次数=goal.get('replans'),
                     恢复次数=goal.get('recoveries'),保护停车次数=goal.get('guard_stop_count'),
                     位置估计误差厘米=(100*number(goal.get('position_error_m')) if number(goal.get('position_error_m')) is not None else None),
                     朝向估计误差度=goal.get('yaw_error_deg'),
                     人工实测位置误差厘米=goal.get('manual_position_error_cm'),人工实测朝向误差度=goal.get('manual_yaw_error_deg'),
                     人工碰撞次数=goal.get('manual_collision_count'),人工接管次数=goal.get('manual_takeover_count'),人工备注=goal.get('manual_note'))
        details.append('<details class="goal-detail" id="goal-detail-'+str(index)+'"><summary>目标 '+str(index)+' · '+esc(label)+' · 详细记录</summary><dl>'+''.join(
            '<dt>'+esc(k)+'</dt><dd>'+esc(v if v not in ('',None) else '—')+'</dd>' for k,v in extra.items())+'</dl></details>')
    failed = len(eligible)-len(success)
    other = len(goals)-len(eligible)
    rate = f'{100*len(success)/len(eligible):.1f}%' if eligible else '—'
    means=[number(g.get('mean_speed_mps')) for g in goals if number(g.get('mean_speed_mps')) is not None]
    peaks=[number(g.get('max_speed_mps')) for g in goals if number(g.get('max_speed_mps')) is not None]
    pauses=[number(g.get('pause_count')) for g in goals if number(g.get('pause_count')) is not None]
    pause_times=[number(g.get('pause_time_s')) for g in goals if number(g.get('pause_time_s')) is not None]
    main_errors=[100*float(g['truth_position_error_m']) for g in truth_goals] if truth_goals else errors
    error_basis='仿真真值' if truth_goals else '定位估计'
    truth_checked=[g for g in success if str(g.get('truth_arrival_ok')) in ('0','1')] if is_simulation else []
    truth_passed=sum(str(g.get('truth_arrival_ok'))=='1' for g in truth_checked)
    cards=[('系统成功率',rate,f'成功 {len(success)} / 已完成 {len(eligible)} 个'),
           ('到达位置误差',fmt(statistics.mean(main_errors) if main_errors else None,1)+' cm',error_basis+f' · 成功目标中 {len(main_errors)} 个有效样本'),
           ('各目标平均速度',fmt(statistics.mean(means) if means else None)+' m/s','任务均值的平均，包含停车等待'),
           ('途中停顿',fmt(sum(pauses) if pauses else None,0)+' 次','累计 '+fmt(sum(pause_times) if pause_times else None,1)+' s，排除终点附近调整')]
    mode = MODE_NAMES.get(context.get('mode'), context.get('mode','未知模式'))
    payload = json.dumps(context,ensure_ascii=False,allow_nan=False).replace('<','\\u003c')
    page = '''<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>G1 导航测试报告</title><style>
*{box-sizing:border-box}html{scroll-behavior:smooth;scroll-padding-top:70px}body{font:15px/1.65 system-ui,sans-serif;color:#263b49;background:#f3f6f8;margin:0}main{max-width:1190px;margin:auto;padding:32px 24px}h1{font-size:30px;line-height:1.3;margin:10px 0}h2{font-size:20px;margin:0 0 12px}h3{font-size:16px;margin:16px 0 8px}p{margin:8px 0}header{margin-bottom:20px}.eyebrow{font-size:13px;color:#4b718b;letter-spacing:.04em}.muted,small,figcaption{color:#617586;font-size:13px}small{display:block}.lead{font-size:18px;font-weight:600;margin:0 0 8px}.tags{display:flex;flex-wrap:wrap;gap:8px}.tag{font-size:12px;color:#526a7c;background:#e9f0f5;padding:3px 9px;border-radius:4px}nav{display:flex;gap:25px;padding:12px 2px;border-block:1px solid #dce5eb;margin:20px 0 24px;font-size:14px;flex-wrap:wrap}a{color:#206c95;text-decoration:none}a:hover{text-decoration:underline}a:focus-visible,button:focus-visible,summary:focus-visible{outline:3px solid #2478a9;outline-offset:3px}section,.panel{background:#fff;border:1px solid #dfe7ed;border-radius:12px;padding:22px;margin-bottom:20px;scroll-margin-top:20px}.cards{display:grid;grid-template-columns:repeat(4,minmax(0,1fr));gap:12px;margin:18px 0}.card{padding:16px;background:#f7fafc;border-radius:8px}.card span,.card small{display:block;color:#617586}.card strong{font-size:29px;line-height:1.4;display:block;margin:7px 0}.guide{color:#617586;font-size:13px;margin-bottom:16px}.notice{padding:12px 16px;border-left:3px solid #b77b2d;background:#fff8eb;margin:12px 0}.notice ul{padding-left:20px;margin:8px 0}.notice strong{color:#915c16}.success-note{padding:10px 14px;background:#edf6f3;border-left:3px solid #3c8973}.scroll{overflow-x:auto}table{width:100%;border-collapse:collapse;font-size:14px}th,td{text-align:left;padding:14px 10px;vertical-align:top;border-bottom:1px solid #e5ecf1;white-space:nowrap}th{font-size:12px;color:#617586;background:#f7fafb}.reason{white-space:normal;min-width:180px;max-width:310px}.badge{display:inline-block;padding:3px 8px;border-radius:4px;font-size:12px}.good{color:#206c54;background:#eaf5ef}.bad{color:#a34436;background:#faede9}.neutral{color:#796641;background:#f5f0e4}.attention-row{background:#fffaf4}.attention-text{color:#a36721;font-weight:600;margin-top:5px}.filterbar{display:flex;gap:8px;flex-wrap:wrap;align-items:center;margin-bottom:14px}.filterbar button{font:inherit;font-size:13px;color:#496578;background:white;border:1px solid #d5e0e8;border-radius:5px;padding:6px 11px;cursor:pointer}.filterbar button[aria-pressed="true"]{background:#e8f2f9;border-color:#2478a9;color:#165a82}.filterbar small{margin-left:auto}figure{margin:12px 0 0}img{display:block;width:100%;height:auto}figcaption{padding:8px 0}.panel>summary{font-size:17px;font-weight:600;cursor:pointer}.panel[open]>summary{margin-bottom:16px}summary small{display:inline;font-weight:400;margin-left:10px}.goal-detail{padding:14px 0;border-bottom:1px solid #e5ecf1}.goal-detail summary{font-size:14px;font-weight:600;cursor:pointer}.goal-detail[open] summary{margin-bottom:12px}dl{display:grid;grid-template-columns:minmax(175px,1fr) 3fr;gap:7px;font-size:13px}dt{color:#617586}dd{margin:0;overflow-wrap:anywhere}.planners{display:grid;grid-template-columns:1fr 1fr;gap:16px;padding-bottom:16px;border-bottom:1px solid #e5ecf1}.planners span,.frequency-grid span{display:block;font-size:12px;color:#617586}.planners strong{font-size:17px}.frequency-grid{display:flex;flex-wrap:wrap;gap:16px 28px;margin-top:16px}.frequency-grid strong{font-size:14px}.data-links{display:flex;gap:20px;flex-wrap:wrap;font-size:13px}.empty{padding:18px;text-align:center;color:#617586}.reading-key{display:flex;gap:18px;flex-wrap:wrap;font-size:13px;margin-top:12px}.reading-key strong{color:#415c70}footer{font-size:12px;color:#6e8190;padding:8px 0 24px}#configuration>section{border:0;padding:0;margin:0}[hidden]{display:none!important}@media(max-width:780px){main{padding:18px 12px}h1{font-size:25px}section,.panel{padding:16px}.cards{grid-template-columns:repeat(2,minmax(0,1fr))}.card strong{font-size:24px}.planners{grid-template-columns:1fr}.filterbar small{margin-left:0;width:100%}nav{gap:18px}dl{grid-template-columns:1fr 1fr}}@media print{body{background:white}main{padding:0;max-width:none}nav,.filterbar{display:none!important}section,.panel{border-color:#ddd;break-inside:avoid}.scroll{overflow:visible}table{font-size:10px}th,td{padding:7px 5px}.reason{min-width:100px}.card strong{font-size:23px}}
</style></head><body><main>'''
    started_label=context.get('started_at','')
    try: started_label=datetime.fromisoformat(started_label).strftime('%Y-%m-%d %H:%M:%S')
    except (ValueError,TypeError): pass
    page += '<header><div class="eyebrow">G1 · 导航测试</div><h1>导航测试报告</h1><p class="muted">'+esc(started_label)+' · '+esc(mode)+' · 地图 '+esc(context.get('map_name',''))+'</p>'
    page += '<p class="muted">先看目标是否完成，再看误差与行走是否连续。点击目标编号可查看详细记录。</p></header>'
    page += '<nav aria-label="报告导航"><a href="#overview">测试概况</a><a href="#goal-results">目标结果</a><a href="#trajectory">行走轨迹</a><a href="#motion-speed">速度趋势</a><a href="#diagnostics">详细诊断</a></nav>'
    page += '<section id="overview"><h2>测试概况</h2><p class="lead">'+(f'{len(eligible)} 个已完成目标：{len(success)} 个成功，{failed} 个未到达。' if eligible else '本轮尚无可计入成功率的已完成目标。')+'</p>'
    if context.get('simulation_test'):
        test=context['simulation_test']
        page += '<p class="muted">固定目标测试：'+esc(test.get('label',''))+' · '+esc(
            '目标序列执行完成' if test.get('action_sequence_completed') else '未执行完：'+str(test.get('error') or '测试中断'))+'。精度仍按下方误差与真值核验判断。</p>'
    if context.get('simulation_failure'):
        failure=context['simulation_failure']
        reason={'pedestrian_contact':'与行人发生接触','obstacle_contact':'与桌椅或设备发生接触',
                'fallen_or_invalid_state':'跌倒或物理状态异常'}.get(failure.get('reason'),'物理引擎报告试验失败')
        page += '<p class="notice"><strong>仿真已终止：</strong>'+esc(reason)+'。即使当时没有活动目标，也不作为一次正常完成的测试。</p>'
    if other: page += '<p class="muted">另有 '+str(other)+' 个取消、换目标、中断或中途加入的记录，单独保留，不计入上述成功率。</p>'
    if not context.get('finished_at'): page += '<p class="notice">记录尚未结束，当前仅为已保存数据的快照。</p>'
    if context.get('recording_error') or context.get('dropped_samples') or context.get('trace_limit_reached'):
        page += '<p class="notice">本轮记录不完整，汇总仅基于已保存数据。缺失数据不能解释为零误差或无异常。</p>'
    page += '<div class="cards">'+''.join('<div class="card"><span>'+esc(title)+'</span><strong>'+esc(value)+'</strong><small>'+esc(note)+'</small></div>' for title,value,note in cards)+'</div>'
    if is_simulation:
        if truth_checked:
            page += '<p class="'+('notice' if truth_passed<len(truth_checked) else 'success-note')+'"><strong>仿真真值核验：'+f'{truth_passed} / {len(truth_checked)} 个达标。</strong> 同时检查位置和朝向，独立于系统成功状态。'
            if len(truth_checked)<len(success): page += f'另有 {len(success)-len(truth_checked)} 个系统成功目标缺少完整真值核验。'
            page += '</p>'
    else:
        page += '<p class="guide">实机误差来自定位估计；实际作业精度仍需卷尺、标记点等独立测量。</p>'
        if context.get('mode')=='dry_run': page += '<p class="notice">本轮为拟发送速度测试，没有输出实机运动指令，不能作为实体机器人导航成绩。</p>'
    if concerns:
        page += '<div class="notice"><strong>需要关注的目标</strong><ul>'+''.join(concerns[:5])+'</ul>'
        if len(concerns)>5: page += '<p>另有 '+str(len(concerns)-5)+' 个需关注目标，可在下方结果表中筛选查看。</p>'
        page += '</div>'
    nav_config=context.get('hardware',{}).get('navigation',{})
    xy_limit,yaw_limit=number(nav_config.get('xy_goal_tolerance')),number(nav_config.get('yaw_goal_tolerance'))
    tolerance='位置 ≤ '+fmt(100*xy_limit if xy_limit is not None else None,1)+' cm · 朝向 ≤ '+fmt(math.degrees(yaw_limit) if yaw_limit is not None else None,1)+'°'
    page += '<div class="reading-key"><span><strong>全局：</strong>'+esc(global_name)+'</span><span><strong>局部：</strong>'+esc(local_name)+'</span><span>控制 '+esc(hz('controller'))+' · 重规划 '+esc(replan)+'</span><a href="#configuration">完整配置</a></div><p class="muted">本轮到达容差：'+esc(tolerance)+'。缺失项显示“—”，不套用当前配置。</p></section>'
    distances=[number(g.get('distance_m')) for g in goals if number(g.get('distance_m')) is not None]
    page += '<p><strong>本轮各目标累计行走距离：'+fmt(sum(distances) if distances else None,2)+' m</strong>（里程计轨迹累计，包含中断目标；缺测时可能少计）。</p>'
    dimensions=context.get('hardware',{}).get('simulation',{}).get('scene_dimensions',{})
    labels={'length_front_m':'实验室前侧净长','length_mid_m':'中部净长','depth_main_m':'主体净深',
            'depth_left_m':'左侧净深','corridor_width_m':'走廊净宽','length_m':'场景净长','width_m':'场景净宽'}
    dimension_items=[label+' '+fmt(dimensions[k],2)+' m' for k,label in labels.items()
                     if number(dimensions.get(k)) is not None]
    if dimension_items:
        page += '<p>场景尺寸：'+esc('；'.join(dimension_items))+'。</p><p class="muted">'+esc(context['hardware']['simulation'].get('dimension_basis',''))+'。</p>'
    if is_simulation:
        page += '<p class="muted">用时上行为现实等待时间，下行为仿真时间；速度按仿真时钟计算。电脑运行慢时，现实等待会更长。</p>'
    basis='仿真真值（缺少时单独标注）' if truth_goals else '定位估计'
    page += '<section id="goal-results"><h2>每个目标的结果</h2><p class="guide">本轮误差依据：'+basis+'；同时检查位置和朝向。</p>'
    page += '<div class="filterbar" hidden><button type="button" data-filter="all" aria-pressed="true">全部目标</button><button type="button" data-filter="attention" aria-pressed="false">'+('失败 / 真值超差' if truth_goals else '未到达')+'</button><button type="button" data-filter="other" aria-pressed="false">取消 / 换目标 / 中断</button><small>平均速度包含停车等待</small></div>'
    page += '<div class="scroll"><table><thead><tr>'+''.join('<th>'+x+'</th>' for x in ['目标','系统结果','用时','行走距离','到达误差','平均速度','途中停顿','结束说明'])+'</tr></thead><tbody>'+''.join(rows)+'</tbody></table></div><p class="empty" id="filter-empty" hidden>此类别没有目标记录。</p>'
    if not goals: page += '<p class="empty">本轮未记录到已接受的导航目标。</p>'
    page += '<p class="guide">停顿统计排除已知目标 30 cm 内的调整。日志线索说明结束前发生的现象，不能直接当作根因。</p></section>'
    names=list(dict.fromkeys(g.get('target_name') for g in goals if g.get('target_name')))
    if names:
        page += '<section id="stations"><h2>标定点重复测试</h2><div class="scroll"><table><thead><tr><th>点名</th><th>成功 / 已完成</th><th>其他记录</th><th>成功时位置误差范围 / cm</th><th>成功时朝向误差范围 / °</th></tr></thead><tbody>'
        for name in names:
            completed=[g for g in eligible if g.get('target_name')==name]
            reached=[g for g in completed if g['result']=='succeeded']
            def span(key,scale=1.):
                values=[number(g.get(key)) for g in reached]
                values=[v*scale for v in values if v is not None]
                return fmt(min(values),1)+' ～ '+fmt(max(values),1) if values else '—'
            extras=sum(g.get('target_name')==name for g in goals)-len(completed)
            page += '<tr>'+''.join('<td>'+esc(v)+'</td>' for v in (name,f'{len(reached)} / {len(completed)}',str(extras),
                span('position_error_m',100),span('yaw_error_deg')))+'</tr>'
        page += '</tbody></table></div><p class="guide">误差范围来自成功任务的定位估计，不等于卷尺测得的真实精度；缺失值不当成零。取消、换目标、中断和中途加入归入其他记录。每轮明细见上方目标表。</p></section>'
    def picture(item):
        title,data=item
        return '<figure><img alt="'+esc(title)+'" src="data:image/png;base64,'+data+'"><figcaption>'+esc(title)+'</figcaption></figure>'
    if figures: page += '<section id="trajectory"><h2>机器人走过的路线</h2><p class="guide">查看是否绕远、反复调整，及哪些目标没有完成。</p>'+picture(figures[0])+'</section>'
    page += '<section id="motion-speed"><h2>行走速度趋势</h2><p class="guide">看蓝线即可：高一些表示走得快，接近 0 表示平移很小；原地转向也可能接近 0。</p>'
    if speed_figure: page += picture(speed_figure)
    else: page += '<p class="empty">没有足够的有效速度样本，暂不绘制曲线。</p>'
    page += '<p class="muted">这里只对显示曲线取时间平均，原始 CSV、平均/最高速度和停顿统计保持原口径。短时波动请展开原始速度查看。</p>'
    if peaks: page += '<p class="muted">本轮最高采样平移速度：<strong>'+fmt(max(peaks))+' m/s</strong>（里程计估计，受采样频率影响）。</p>'
    if turn_figure: page += '<details class="goal-detail"><summary>转向速度：向左转还是向右转</summary>'+picture(turn_figure)+'</details>'
    page += '</section>'
    if is_simulation and any(number(g.get('truth_position_error_m')) is not None for g in goals):
        page += '<details class="panel" id="simulation-truth"><summary>定位估计与仿真真值对照 <small>检查机器人是否把位置算偏</small></summary><p class="guide">到达误差：离目标还有多远。定位偏差：机器人认为的位置与仿真真实位置相差多远。</p>'
        if any(number(g.get('truth_position_error_m')) is not None for g in goals):
            page += '<div class="scroll"><table><thead><tr>'+''.join('<th>'+x+'</th>' for x in ['目标','估计误差 / cm','真值误差 / cm','真值朝向误差 / °','真值终点 (x, y) / m','定位偏差 / cm','真值容差'])+'</tr></thead><tbody>'
            for i,g in enumerate(goals,1):
                pos,loc=number(g.get('truth_position_error_m')),number(g.get('end_localization_error_m'))
                ep=number(g.get('position_error_m'));tx,ty=number(g.get('truth_end_x_m')),number(g.get('truth_end_y_m'))
                endpoint=f'({tx:.3f}, {ty:.3f})' if tx is not None and ty is not None else '—'
                ok='达标' if str(g.get('truth_arrival_ok'))=='1' else ('超出容差' if str(g.get('truth_arrival_ok'))=='0' else '未核验')
                if g.get('result')!='succeeded':ok='结束快照，非到达成绩'
                page += '<tr>'+''.join('<td>'+esc(v)+'</td>' for v in [str(i),fmt(ep*100 if ep is not None else None,1),fmt(pos*100 if pos is not None else None,1),fmt(g.get('truth_yaw_error_deg'),1),endpoint,fmt(loc*100 if loc is not None else None,1),ok])+'</tr>'
            page += '</tbody></table></div>'
        else:
            reason='SLAM 地图没有独立的 world→map 对齐，位置比较留空。' if context.get('truth_reference',{}).get('map_alignment')=='unknown' else '本轮没有保存可配对的真值位置。历史数据不补成零误差。'
            page += '<p>'+esc(reason)+'</p>'
        if truth_figure: page += picture(truth_figure)
        page += '<p class="muted">真值来自仿真物理引擎，与定位按同一时间、同一测量窗口配对，不参与导航。真值定位模式下的零偏差不能证明定位算法精度。</p></details>'
    page += '<details class="panel" id="diagnostics"><summary>详细诊断 <small>原始速度、保护标记、相机与资源</small></summary><p class="guide">这些曲线用于排查问题，不是额外的失败次数。色条同时出现只表示相关线索。</p>'
    if raw_speed_figure: page += '<h3>原始速度来源对照</h3>'+picture(raw_speed_figure)
    if len(figures)>1: page += ''.join(picture(item) for item in figures[1:])
    if not raw_speed_figure and len(figures)<=1: page += '<p>本轮没有可绘制的过程数据。</p>'
    page += '</details>'
    page += '<details class="panel" id="configuration"><summary>本次配置与运行频率 <small>规划器、重规划、控制及地图设置</small></summary>'+setup_html+'<p class="muted">到达容差：'+esc(tolerance)+'。</p></details>'
    control = control_diagnostics_summary(trace)
    if control['sdk_hz'] is not None or control['fsm_ids'] or control['nav2_zeros'] is not None:
        page += '<details class="panel" id="motion-diagnostics"><summary>运动指令诊断 <small>运控编号、发送状态与清零记录</small></summary>'
        if control['sdk_hz'] is not None or control['fsm_ids']:
            modes = '、'.join(str(v) for v in control['fsm_ids']) or '未记录'
            page += '<p>观测到的实机 FSM：'+esc(modes)+'。</p><p>SDK实测调用频率中位数：'+fmt(control['sdk_hz'],1)+' Hz；最慢一次调用：'+fmt(control['call_max_ms'],1)+' ms；最大调用间隔：'+fmt(control['gap_max_ms'],1)+' ms。</p>'
            page += '<p>记录期间新增SDK调用失败：'+fmt(control['errors'],0)+' 次。</p><p class="muted">频率包含零速度调用，是速度发送线程的观测，不是导航控制频率。FSM仅作低频只读观测；本报告不据此认定固件或步态已验证。</p>'
            if control['approval_stops'] is not None:
                page += '<p>输出批准结果过期后停车：'+fmt(control['approval_stops'],0)+' 段。这表示保护检查没有及时更新；具体时段需与状态时间线核对。</p>'
        if control['nav2_zeros'] is not None:
            page += '<p>记录期间新增Nav2发零片段：'+fmt(control['nav2_zeros'],0)+' 段。</p><p class="muted">包含正常到达、等待与故障停车，不等于异常次数。具体清零原因见trace.csv的output_reason；缺失字段不补零。</p>'
        page += '</details>'
    if details: page += '<details class="panel" id="goal-details"><summary>各目标详细记录 <small>路程、等待、恢复与人工备注</small></summary><p class="guide">规划请求包含正常的周期重规划，不是失败次数。</p>'+''.join(details)+'</details>'
    page += '<details class="panel" id="method"><summary>这些数据如何理解</summary><dl><dt>系统成功率</dt><dd>成功目标 / 已完成目标。取消、换目标、中断和中途加入记录单独保留。</dd><dt>到达误差</dt><dd>脚下导航中心与原始目标的距离、朝向差。优先取站稳后 0.8 秒均值；否则取结束快照。</dd><dt>里程计速度</dt><dd>导航使用的速度估计。平移包含前进、后退和横移，转向另列。</dd><dt>速度趋势</dt><dd>按图注时间窗口取平均，方便看加速、减速和停顿。短时变化仍保存在原始对照图与 CSV。</dd><dt>仿真真值</dt><dd>物理引擎提供的额外参考。机身瞬时速度可能包含步态摆动；不能把尖峰直接当成指令变化。</dd><dt>途中停顿</dt><dd>运动开始后，平移低于 0.02 m/s、转向低于 0.03 rad/s 持续至少 1 秒，排除目标 30 cm 内调整。</dd><dt>缺失数据</dt><dd>显示“—”或曲线空白，不当作零误差、零速度或零异常。</dd></dl>'
    if manual_errors: page += '<p>人工实测平均位置误差：'+fmt(statistics.mean(manual_errors),1)+' cm，'+str(len(manual_errors))+' 个有效样本。</p>'
    if warnings:page += '<h3>本轮记录说明</h3><ul>'+''.join('<li>'+esc(x)+'</li>' for x in warnings)+'</ul>'
    page += '<p class="muted">长测试图表可能抽稀，失败原因检查完整过程数据。相机 FPS 不是 RViz 渲染帧率；历史配置缺失时不使用当前参数补齐。</p></details>'
    page += '<footer><p class="data-links"><a href="goals.csv">下载每个目标的数据 CSV</a><a href="trace.csv">下载过程数据 CSV</a><a href="#overview">返回概况</a></p><p>报告可离线查看。人工实测误差、碰撞、接管和备注可补填 goals.csv，再重新生成。版本与原始配置保存在本报告内。</p></footer>'
    page += '''<script>
(function(){
  const filterbar=document.querySelector('.filterbar');
  if(filterbar){filterbar.hidden=false;filterbar.addEventListener('click',function(e){
    const button=e.target.closest('button[data-filter]');if(!button)return;
    const key=button.dataset.filter;let shown=0;
    document.querySelectorAll('#goal-results tbody tr').forEach(function(row){row.hidden=key!=='all'&&row.dataset.result!==key;if(!row.hidden)shown++;});
    filterbar.querySelectorAll('button').forEach(function(b){b.setAttribute('aria-pressed',String(b===button));});
    document.getElementById('filter-empty').hidden=shown>0;
  });}
  function reveal(){const id=decodeURIComponent(location.hash.slice(1));const target=document.getElementById(id);if(!target)return;
    let node=target;while(node){if(node.tagName==='DETAILS')node.open=true;node=node.parentElement;}
    target.scrollIntoView({block:'start'});
  }
  window.addEventListener('hashchange',reveal);if(location.hash)reveal();
  document.addEventListener('click',function(e){if(e.target.closest('a[href^="#"]'))setTimeout(reveal,0);});
})();
</script>'''
    page += '<script id="evaluation-context" type="application/json">'+payload+'</script></main></body></html>'
    with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=directory,
                                     prefix='.report-', suffix='.tmp', delete=False) as stream:
        temporary = Path(stream.name)
        stream.write(page)
    try:
        temporary.replace(directory / 'report.html')
    finally:
        temporary.unlink(missing_ok=True)
    return directory / 'report.html'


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
    sys.path.insert(0,str(ROOT/'simulation'))
    from truth_reference import checked_transform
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
    if mode in ('gazebo','mujoco'):
        source = config.get('simulation', {}).get('localization', 'ground_truth')
        context['localization_source'] = source
        context['map_source'] = config.get('simulation', {}).get('map_source', 'scene')
        context['truth_reference']=dict(topic='/simulation/odometry',frame='world',reference='base_footprint',
            time_association='interpolate_at_estimated_pose_stamp_without_extrapolation',
            map_alignment=('scene_identity' if context['map_source']=='scene' else
                'synchronized_mapping_keyframe' if simulation_alignment(config) is not None else 'unknown'),
            registration=config.get('simulation',{}).get('truth_alignment'))
        if source == 'lio':
            map_description = ('仿真传感器经实机建图链导出的地图' if context['map_source'] == 'slam'
                               else '场景几何先验地图')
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
    from common import validate_config, dds_settings, dds_environment, require_dds
    config = yaml.safe_load(Path(config_path).read_text())
    validate_config(config)
    choice = dds_settings(config)['navigation']
    require_dds(choice)
    environment = dds_environment(choice, domain=config['ros_domain_id'],
        cyclone_uri=os.environ.get('CYCLONEDDS_URI') if mode in ('gazebo','mujoco') else None)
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
            self.observation_freshness=ObservationFreshness(mode in ('gazebo','mujoco') and use_sim_time)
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
            self.truth_transform=simulation_alignment(config) if mode in ('gazebo','mujoco') else None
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
            if mode in ('gazebo','mujoco'):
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
            if mode in ('gazebo','mujoco'):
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
            if isinstance(value,dict):self.metrics.named_target(value)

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
                stamp = stamp_seconds(message.header.stamp) or self.ros_time()
                self.metrics.target(target, stamp)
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
            if mode in ('gazebo','mujoco'):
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
        if context.get('unmatched_goal_pose_requests'):
            context['warnings'].append(f"有 {context['unmatched_goal_pose_requests']} 次目标话题请求未关联到已接受任务，"
                                       '可能未被导航接受或相关消息缺失。')
        if mode in ('gazebo','mujoco'):
            trial=Path(config_path).resolve().parent.parent/'scenario_results.json'
            if trial.is_file() and trial.stat().st_size<=1024*1024:
                try:
                    value=json.loads(trial.read_text())
                    if isinstance(value,dict) and value.get('backend')==mode:context['simulation_test']=value
                except (OSError,ValueError):context['warnings'].append('固定目标测试摘要读取失败；目标CSV仍是原始记录。')
        print('正在生成导航评价报告……', flush=True)
        basic_report(directory, context, '记录已结束，图表正在生成；CSV 已保存。')
        path = build_report(directory, context)
        print(f'导航评价报告：{path}', flush=True)


def main():
    parser = argparse.ArgumentParser(description='只读记录导航评价，或从 CSV 重新生成离线报告')
    parser.add_argument('--config', type=Path, default=ROOT / 'config/hardware.yaml')
    parser.add_argument('--mode', choices=list(MODE_NAMES), default='dry_run')
    parser.add_argument('--output-dir', type=Path, default=OUTPUT)
    parser.add_argument('--use-sim-time', action='store_true', help='使用仿真时钟；实机不使用')
    parser.add_argument('--map-yaml', type=Path, help='本次测试地图；默认读取当前地图配置')
    parser.add_argument('--nav-config', type=Path, help='本次运行的Nav2配置，用于记录规划器和频率快照')
    parser.add_argument('--report', nargs='?', const='latest', metavar='测试目录')
    args = parser.parse_args()
    if args.report is not None:
        if args.report == 'latest':
            candidates = [path.parent for path in OUTPUT.glob('*/goals.csv')]
            if not candidates:
                parser.error('项目 logs/evaluation/ 中还没有测试记录')
            directory = max(candidates, key=session_sort_key)
        else:
            directory = Path(args.report).expanduser()
        print('导航评价报告：'+str(build_report(directory)))
    else:
        record(args.config, args.mode, args.output_dir, args.use_sim_time, args.map_yaml, args.nav_config)


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError, KeyError, RuntimeError) as error:
        raise SystemExit('导航评价失败（不控制导航）：'+str(error))
