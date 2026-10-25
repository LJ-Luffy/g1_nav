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


GOAL_FIELDS = '''goal_id action mode partial result action_status target_source start_s end_s duration_s
target_x_m target_y_m target_yaw_rad end_x_m end_y_m end_yaw_rad position_error_m
yaw_error_deg measurement first_motion_s distance_m velocity_distance_m mean_speed_mps
max_speed_mps reverse_m reverse_pct lateral_m lateral_pct turn_time_s pause_count
pause_time_s longest_pause_s pause_reasons planning_attempts replans recoveries
guard_stop_count guard_slow_time_s requested_without_motion_s data_missing_time_s
camera_stall_count camera_max_gap_s camera_mean_receive_fps camera_unknown_time_s
manual_position_error_cm manual_yaw_error_deg manual_collision_count manual_takeover_count
manual_note failure_reason failure_source first_plan last_plan'''.split()
TRACE_FIELDS = '''t_s sample_gap_s goal_id x_m y_m yaw_rad pose_valid odom_x_m odom_y_m vx_mps vy_mps wz_rps
request_vx_mps request_vy_mps request_wz_rps output_vx_mps output_vy_mps output_wz_rps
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
local_expired_bands global_expired_bands event'''.split()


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
               _no_motion_s=data.get('requested_without_motion_s', 0))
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

    def simulation_failure(self, data, now, pose, ros_now):
        if not data.get('failed'):
            return
        goal=self.active()
        if goal is None:
            return
        reason={'pedestrian_contact':'仿真检测到机器人与行人发生接触',
                'fallen_or_invalid_state':'仿真检测到跌倒或物理状态异常'}.get(
                    data.get('reason'),'仿真进程明确报告试验失败')
        links=data.get('contact_links') or []
        if links:
            reason+='：'+'；'.join(sorted({str(p.get('robot_link'))+' / '+str(p.get('obstacle')) for p in links}))
        goal.update(failure_reason=reason,failure_source='simulation_contact')
        # Keep the Action status intact; this outcome is independent physical
        # evidence, not a fabricated Action abort.
        self.end_goal(goal,'failed',now,pose,ros_now)
        self.write_goal(goal,pose,'terminal_snapshot' if pose else 'missing_pose')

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
        candidates = [p for p in self.targets if not p['used']
                      and -0.3 <= g['_start_ros']-p['stamp'] <= 3]
        if candidates:
            candidate = min(candidates, key=lambda p: abs(g['_start_ros']-p['stamp']))
            candidate['used'] = True
            g['target_x_m'], g['target_y_m'], g['target_yaw_rad'] = candidate['pose']
            g['target_source'] = 'goal_pose'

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

    def status(self, action, statuses, now, ros_now, terminal_pose=None, recoveries=None):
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
                self.end_goal(g, RESULTS[state], now, terminal_pose, ros_now)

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

    def end_goal(self, g, result, now, pose, ros_now=None):
        if g['_ended']:
            return
        self.close_pause(g, now)
        g.update(result=result, end_s=now-self.start_mono,
                 duration_s=max(0, now-g['_start_mono']), _ended=True,
                 _end_ros=self.last_ros if ros_now is None else ros_now, _end_mono=now,
                 _terminal_pose=pose)
        if result not in ('succeeded', 'failed'):
            self.write_goal(g, pose, 'terminal_snapshot' if pose else 'missing_pose')

    def write_goal(self, g, pose, method):
        if g['_written']:
            return
        g['measurement'] = method
        if pose is not None:
            g['end_x_m'], g['end_y_m'], g['end_yaw_rad'] = pose
            if g['target_source']:
                g['position_error_m'] = math.hypot(pose[0]-g['target_x_m'], pose[1]-g['target_y_m'])
                g['yaw_error_deg'] = math.degrees(angle_distance(pose[2], g['target_yaw_rad']))
        validate_arrival_result(g, self.config)
        if g['result'] == 'failed':
            for key, source in [('_terminal_reason', 'recovery_status'), ('_failure_clue', 'log_clue')]:
                if key in g and -3 <= g[key][1]-g['_end_mono'] <= .5:
                    g['failure_reason'], g['failure_source'] = g[key][0], source
                    break
        if g['result'] in ('failed', 'inconsistent_success'):
            g['failure_reason'], g['failure_source'] = goal_end_reason(g, self.config)
        g['mean_speed_mps'] = g['velocity_distance_m']/max(g['_end_ros']-g['_start_ros'], 1e-6)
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

    def sample(self, row, now, pose, odom, ros_now=None):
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
        # A completed goal has at most two seconds to obtain a stationary mean.
        for ended in self.goals.values():
            if not ended['_ended'] or ended['_written']:
                continue
            elapsed = now-ended['_end_mono']
            if ended['result'] in ('failed', 'replaced'):
                if self.replaced(ended):
                    ended['result'] = 'replaced'
                if elapsed >= 0.5:
                    fallback = ended['_terminal_pose']
                    self.write_goal(ended, fallback, 'terminal_snapshot' if fallback else 'missing_pose')
                continue
            stationary = odom is not None and math.hypot(*odom['velocity'][:2]) < 0.02 and abs(odom['velocity'][2]) < 0.03
            if g is None and pose is not None and stationary:
                ended['_settle'].append((now, pose))
                if ended['_settle'][-1][0]-ended['_settle'][0][0] >= 0.8:
                    values = [item[1] for item in ended['_settle']]
                    mean_pose = (statistics.mean(v[0] for v in values), statistics.mean(v[1] for v in values),
                                 math.atan2(sum(math.sin(v[2]) for v in values), sum(math.cos(v[2]) for v in values)))
                    self.write_goal(ended, mean_pose, 'stationary_mean_0.8s')
            else:
                ended['_settle'].clear()
            if not ended['_written'] and (g is not None or elapsed >= 2):
                fallback = ended['_terminal_pose']
                self.write_goal(ended, fallback, 'terminal_snapshot' if fallback else 'missing_pose')
        self.writer.put('trace', row)

    def close(self, now, pose, ros_now=None):
        for g in self.goals.values():
            if not g['_ended']:
                self.end_goal(g, 'interrupted', now, pose, ros_now)
            if not g['_written']:
                if self.replaced(g):
                    g['result'] = 'replaced'
                fallback = g['_terminal_pose']
                self.write_goal(g, fallback, 'terminal_snapshot' if fallback else 'missing_pose')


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
        plt.rcParams.update({'axes.unicode_minus': False, 'font.size': 10})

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
            ax.plot(x, y, color='#146b84', linewidth=2, label='实际定位轨迹')
            shown_route, shown_results = False, set()
            for index, goal in enumerate(goals):
                try:
                    route = np.array(json.loads(goal.get('first_plan') or '[]'))
                    if len(route):
                        ax.plot(route[:, 0], route[:, 1], '--', color='#8494a0', alpha=0.45,
                                label='首次规划路径' if not shown_route else None)
                        shown_route = True
                except (ValueError, TypeError, IndexError):
                    pass
                gx, gy = number(goal.get('target_x_m')), number(goal.get('target_y_m'))
                if gx is not None and gy is not None:
                    result = goal.get('result')
                    if result == 'succeeded':
                        color, marker, label = '#258461', '*', '成功目标'
                    elif result in ('failed', 'inconsistent_success'):
                        color, marker, label = '#bf5144', 'X', '未到达目标'
                    else:
                        color, marker, label = '#b78027', 'D', '取消/中断等其他目标'
                    ax.scatter([gx], [gy], marker=marker, s=95, color=color,
                               label=label if label not in shown_results else None, zorder=5)
                    shown_results.add(label)
                    ax.annotate(str(index+1), (gx, gy), xytext=(5, 5), textcoords='offset points')
            ax.set(xlabel='地图 x / m', ylabel='地图 y / m', title='规划路径与实际轨迹')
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
            save(fig, '实线为定位轨迹，虚线为首次规划；目标旁的编号与结果表对应，颜色区分结束结果。')

            fig, axes = plt.subplots(2, 1, figsize=(10, 5), sharex=True)
            for key, label, style in [('request_vx_mps', '规划/平滑后请求 vx', '--'),
                                      ('output_vx_mps', '安全检查后指令 vx', '-'), ('vx_mps', '里程计实际 vx', '-')]:
                axes[0].plot(t, series(key), style, label=label, linewidth=1)
            axes[0].set_ylabel('前向速度 / m/s')
            axes[0].legend(loc='best')
            lateral_line = axes[1].plot(t, series('vy_mps'), color='#146b84', label='实际横移 vy')
            turn_axis = axes[1].twinx()
            turn_line = turn_axis.plot(t, series('wz_rps'), color='#d97918', label='实际转向 wz')
            axes[1].set(xlabel='本轮时间 / s', ylabel='横移 / m/s')
            turn_axis.set_ylabel('转向 / rad/s')
            axes[1].legend(lateral_line+turn_line, [line.get_label() for line in lateral_line+turn_line], loc='best')
            for ax in axes:
                ax.grid(alpha=0.2)
            save(fig, '速度对照：指令被接受不代表机器人已经执行，实际响应以里程计为参考。')

            fig, axes = plt.subplots(2, 1, figsize=(10, 5), sharex=True)
            events = [('相机停帧', lambda r: r.get('camera_state') == 'stale'),
                      ('障碍保护', lambda r: 'collision_' in r.get('blocked', '')),
                      ('状态观测中断', lambda r: r.get('state') == 'status_missing'),
                      ('点云无效/过时', lambda r: navigation_fault(r, 'cloud') or navigation_fault(r, 'marking')),
                      ('里程计无效/过时', lambda r: navigation_fault(r, 'odom')),
                      ('控制等待/超时', lambda r: navigation_fault(r, 'controller') or navigation_fault(r, 'cmd')),
                      ('定位异常', lambda r: navigation_fault(r, 'localization_health') or
                       navigation_fault(r, 'localization'))]
            for index, (name, predicate) in enumerate(events):
                active = np.array([predicate(row) and (index == 0 or bool(row.get('goal_id'))) for row in trace])
                axes[0].scatter(t[active], np.full(active.sum(), index), marker='|', s=45)
            axes[0].set_yticks(range(len(events)), [item[0] for item in events])
            axes[0].set_title('异常时间线：同时发生表示相关线索，不直接证明因果')
            axes[1].plot(t, series('camera_receive_fps'), label='相机接纳帧率')
            axes[1].plot(t, series('camera_display_fps'), label='本机图像发布帧率')
            axes[1].set(xlabel='本轮时间 / s', ylabel='帧率 / FPS')
            axes[1].legend(loc='best')
            save(fig, '导航异常依据速度出口实际保护状态，只标记活动目标时段；控制超时也可能发生在规划失败后的正常停车。状态上报间隔不计作传感器超时，相机帧率不是 RViz 渲染帧率。')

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

    rows, details = [], []
    reason_labels = dict(recovery_status='状态记录', log_clue='日志线索，非根因结论',
                         unknown='原因未确认', arrival_check='到达核验', simulation_contact='仿真物理检测')
    for index, goal in enumerate(goals, 1):
        result = goal.get('result', '')
        reason, source = goal_end_reason(goal, context.get('hardware', {}))
        label = RESULT_NAMES.get(result, result or '未记录')
        if result == 'inconsistent_success':
            label = '未到达（系统报成功）'
        badge = 'good' if result == 'succeeded' else ('bad' if result in ('failed', 'inconsistent_success') else 'neutral')
        gx, gy = number(goal.get('target_x_m')), number(goal.get('target_y_m'))
        target = f'({gx:.2f}, {gy:.2f}) m' if gx is not None and gy is not None else ('多点任务' if goal.get('action') == 'navigate_through_poses' else '坐标未记录')
        if goal.get('partial') == '1':
            target += ' · 中途加入记录'
        error = number(goal.get('position_error_m'))
        position = (fmt(error*100 if error is not None else None, 1) if result in ('succeeded','inconsistent_success')
                    else ('未到达' if result == 'failed' else '—'))
        yaw = fmt(goal.get('yaw_error_deg'), 1) if result in ('succeeded','inconsistent_success') else '—'
        reason_html = esc(reason or '—')
        if reason and source in reason_labels:
            reason_html += '<small>'+esc(reason_labels[source])+'</small>'
        cells = ['<strong>目标 '+str(index)+'</strong><small>'+esc(target)+'</small>',
                 '<span class="badge '+badge+'">'+esc(label)+'</span>', esc(fmt(goal.get('duration_s'), 1)),
                 esc(position), esc(yaw), esc(fmt(goal.get('distance_m'), 1)),
                 esc(str(goal.get('pause_count') or '0')+' 次 / '+fmt(goal.get('pause_time_s'),1)+' s'),
                 reason_html]
        rows.append('<tr>'+''.join('<td'+(' class="reason"' if k == 7 else '')+'>'+value+'</td>' for k,value in enumerate(cells))+'</tr>')
        extra = dict(结束说明=reason or '到达目标', 行走距离米=goal.get('distance_m'),
                     最长停顿秒=goal.get('longest_pause_s'), 起步等待秒=goal.get('first_motion_s'),
                     横移里程占比百分比=goal.get('lateral_pct'), 后退里程占比百分比=goal.get('reverse_pct'),
                     规划请求次数=goal.get('planning_attempts'), 路径更新次数=goal.get('replans'),
                     恢复次数=goal.get('recoveries'), 保护停车次数=goal.get('guard_stop_count'),
                     人工实测位置误差厘米=goal.get('manual_position_error_cm'),
                     人工实测朝向误差度=goal.get('manual_yaw_error_deg'),
                     人工碰撞次数=goal.get('manual_collision_count'), 人工接管次数=goal.get('manual_takeover_count'),
                     人工备注=goal.get('manual_note'))
        details.append('<details class="goal-detail"><summary>目标 '+str(index)+'：补充数据</summary><dl>'+''.join(
            '<dt>'+esc(key)+'</dt><dd>'+esc(value if value not in ('', None) else '—')+'</dd>'
            for key,value in extra.items())+'</dl></details>')
    rate = f'{100*len(success)/len(eligible):.1f}%' if eligible else '—'
    failed = sum(g['result'] != 'succeeded' for g in eligible)
    other = len(goals)-len(eligible)
    cards = [('导航成功率', rate, f'成功 {len(success)} / 已完成 {len(eligible)} 个'),
             ('未到达', str(failed)+' 个', f'另有取消、换目标、中断或部分记录 {other} 个，不计成功率'),
             ('平均到达位置误差', fmt(statistics.mean(errors) if errors else None,1)+' cm', f'定位估计 · {len(errors)} 个有效误差样本'),
             ('最大到达位置误差', fmt(max(errors) if errors else None,1)+' cm', '只统计成功到达的目标')]
    if manual_errors:
        cards.append(('人工实测平均误差', fmt(statistics.mean(manual_errors),1)+' cm', f'人工填写 · {len(manual_errors)} 个目标'))
    mode = MODE_NAMES.get(context.get('mode'), context.get('mode', '未知模式'))
    payload = json.dumps(context, ensure_ascii=False, allow_nan=False).replace('<', '\\u003c')
    page = '''<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>G1 导航评价报告</title><style>
*{box-sizing:border-box}body{font:15px/1.65 system-ui,sans-serif;color:#253b48;background:#f2f5f7;margin:0}main{max-width:1240px;margin:auto;padding:30px 24px}h1{margin:0;font-size:28px}h2{font-size:19px;margin:0 0 16px}header{margin-bottom:22px}header p{margin:4px 0;color:#607480}.cards{display:grid;grid-template-columns:repeat(4,minmax(0,1fr));gap:12px;margin-bottom:22px}.card,section,figure,details.panel{background:#fff;border:1px solid #e3e9ed;border-radius:12px;padding:20px}.card span,.card small{display:block;color:#607480}.card strong{display:block;font-size:28px;margin:5px 0}.card small{font-size:12px}.notice{border-left:3px solid #dc9e28;padding:10px 14px;background:#fff7e6;margin:14px 0}.muted,small,figcaption{color:#617783;font-size:13px}.muted{margin-bottom:0}section,figure,details.panel{margin:0 0 20px}.scroll{overflow-x:auto}table{border-collapse:collapse;width:100%;font-size:14px}th,td{padding:12px 9px;text-align:left;vertical-align:top;border-bottom:1px solid #e8eef1;white-space:nowrap}th{font-size:12px;color:#617783;background:#f7fafb}td small{display:block;font-size:12px}.reason{white-space:normal;min-width:210px;max-width:330px;overflow-wrap:anywhere}.badge{display:inline-block;border-radius:5px;padding:2px 8px;font-size:13px}.good{color:#18714e;background:#e9f5ef}.bad{color:#a53c35;background:#fceeea}.neutral{color:#6d6554;background:#f3f0e9}.planners{display:grid;grid-template-columns:1fr 1fr;gap:16px;padding-bottom:16px;border-bottom:1px solid #e8eef1}.planners span,.frequency-grid span{display:block;color:#617783;font-size:12px}.planners strong{font-size:17px}.frequency-grid{display:flex;flex-wrap:wrap;gap:16px 30px;margin-top:16px}.frequency-grid strong{font-size:14px;font-weight:600}figure{padding:12px}img{width:100%;height:auto}figcaption{padding:2px 8px}summary{cursor:pointer;font-weight:600}.panel>summary{font-size:17px}.panel[open]>summary{margin-bottom:16px}.goal-detail{padding:12px 0;border-bottom:1px solid #e8eef1}.goal-detail summary{font-size:14px}dl{display:grid;grid-template-columns:minmax(170px,1fr) 3fr;gap:8px}dd{margin:0;overflow-wrap:anywhere}a{color:#176a82;text-decoration:none}a:hover{text-decoration:underline}.data-links{font-size:13px;margin-bottom:0}.data-links a{margin-right:16px}@media(max-width:780px){main{padding:18px 12px}.cards{grid-template-columns:repeat(2,minmax(0,1fr))}.planners{grid-template-columns:1fr}.card strong{font-size:23px}dl{grid-template-columns:1fr 1fr}}@media print{body{background:white}main{max-width:none;padding:0}.card,section,figure{break-inside:avoid}.scroll{overflow:visible}table{font-size:11px}th,td{padding:7px 4px}}
</style></head><body><main>'''
    started_label = context.get('started_at', '')
    try:
        started_label = datetime.fromisoformat(started_label).strftime('%Y-%m-%d %H:%M:%S')
    except (ValueError, TypeError):
        pass
    page += '<header><h1>G1 导航评价报告</h1><p>'+esc(started_label)+' · '+esc(mode)+' · 地图 '+esc(context.get('map_name', ''))+'</p>'
    page += '<small>位置与朝向误差来自定位估计；真实作业精度需独立实测。'
    if context.get('mode') != 'hardware':
        page += '本轮为'+esc(mode)+'，不能当作实机测试成绩。'
    page += '</small></header>'
    if not context.get('finished_at'):
        page += '<p class="notice">记录尚未结束，当前为已保存数据的快照。</p>'
    if context.get('recording_error') or context.get('dropped_samples') or context.get('trace_limit_reached'):
        page += '<p class="notice">本轮记录不完整，汇总仅基于已保存数据。请查看末尾的数据说明。</p>'
    page += '<div class="cards">'+''.join('<div class="card"><span>'+esc(title)+'</span><strong>'+esc(value)+'</strong><small>'+esc(note)+'</small></div>' for title,value,note in cards)+'</div>'
    page += setup_html
    page += '<section><h2>各目标的结果</h2><div class="scroll"><table><thead><tr>'+''.join('<th>'+name+'</th>' for name in ['目标位置', '结果', '用时 / s', '位置误差 / cm', '朝向误差 / °', '路程 / m', '停顿', '失败原因 / 结束说明'])+'</tr></thead><tbody>'+''.join(rows)+'</tbody></table></div>'
    if not goals:
        page += '<p>本轮未记录到已接受的导航目标。</p>'
    page += '<p class="muted">取消、换目标、中断及中途加入记录的任务不计入成功率。“日志线索”说明结束前发生了什么，不等于已经确认根因。</p>'
    if any(g.get('result') == 'succeeded' and not g.get('target_source') for g in goals):
        page += '<p class="muted">部分目标未记录原始坐标，无法核验误差；这些目标的结果按导航系统返回状态显示。</p>'
    page += '<p class="data-links"><a href="goals.csv">下载目标数据 CSV</a><a href="trace.csv">下载过程数据 CSV</a></p></section>'
    def picture(item):
        title,data = item
        return '<figure><img alt="'+esc(title)+'" src="data:image/png;base64,'+data+'"><figcaption>'+esc(title)+'</figcaption></figure>'
    if figures:
        page += '<section><h2>本次行走轨迹</h2>'+picture(figures[0])+'</section>'
    if len(figures)>1:
        page += '<details class="panel"><summary>速度、异常与资源曲线（排查问题时展开）</summary>'+''.join(picture(item) for item in figures[1:])+'</details>'
    if details:
        page += '<details class="panel"><summary>各目标补充数据</summary><p class="muted">规划请求和路径更新包含正常的周期重规划，并非失败次数。</p>'+''.join(details)+'</details>'
    page += '<details class="panel"><summary>数据说明与记录完整性</summary><ul><li>成功率只统计完整记录且已结束为成功或失败的任务。等待通路的任务仍在执行；退出记录时未完成，记为中断。</li><li>到达同时检查位置与朝向。系统返回成功却超出容差时，标为“未到达（系统报成功）”。未捕获原始目标时不推算误差。</li><li>终点优先取站稳后0.8秒的平均定位；无法等待时使用结束快照。定位缺失时显示“—”。</li><li>停顿指开始运动后平移与转向均很小，持续至少1秒；排除已知目标30 cm内的调整。</li><li>地图轨迹来自定位估计。相机图表是接收和发布帧率，不是RViz帧率或端到端延迟。</li><li>长测试图表会抽稀，失败说明仍检查完整过程数据。未知原因明确标注，不把一般警告当作失败原因。</li></ul>'
    if warnings:
        page += '<ul>'+''.join('<li>'+esc(warning)+'</li>' for warning in warnings)+'</ul>'
    page += '<p class="muted">人工实测误差、碰撞、接管次数及备注可补填到目标CSV，再重新生成报告。版本和原始配置保存在报告的内嵌记录中，原始过程保留在CSV。</p></details>'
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


def session_context(config, mode, started, config_path, map_yaml=None, nav_config=None):
    def git(*args):
        try:
            return subprocess.run(['git', '-C', str(ROOT), *args], capture_output=True,
                                  text=True, timeout=2, check=True).stdout.strip()
        except (OSError, subprocess.SubprocessError):
            return 'unknown'
    context = dict(schema_version=2, source_age_basis='bridge_snapshot',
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
            self.loc = None
            self.command = None
            self.recovery = None
            self.camera = None
            self.camera_summary = {}
            self.controller_timing = None
            self.obstacle_status = {}
            self.quality = None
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
            self.create_subscription(PoseWithCovarianceStamped, '/localization_pose', self.on_localization, best)
            self.create_subscription(PoseStamped, '/goal_pose', self.on_target, best)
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
            self.create_timer(1/config.get('evaluation', {}).get('sample_rate', 5.0), self.tick)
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

        def fresh_odom(self, now):
            value = self.odom
            return value if (value is not None and 0 <= now-value['received'] <= config['sensor_timeout']
                             and -0.2 <= self.ros_time()-value['stamp'] <= config['sensor_timeout']) else None

        def pose(self):
            now = time.monotonic()
            if self.quality and self.quality[0].get('healthy') is False:
                return None
            if (self.fresh_odom(now) is None or self.loc is None
                    or now-self.loc[1] > config['localization_timeout']
                    or not -0.2 <= self.ros_time()-self.loc[0] <= config['localization_timeout']):
                return None
            try:
                transform = self.buffer.lookup_transform('map', 'base_footprint', Time())
                if not -0.2 <= self.ros_time()-stamp_seconds(transform.header.stamp) <= config['sensor_timeout']:
                    return None
                t, q = transform.transform.translation, transform.transform.rotation
                if number(t.x) is not None and number(t.y) is not None:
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
            self.metrics.status(name, values, time.monotonic(), self.ros_time(), self.pose(), self.feedback_recoveries)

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
                self.metrics.simulation_failure(value,time.monotonic(),self.pose(),self.ros_time())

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
            pose, odom = self.pose(), self.fresh_odom(now)
            row = dict(self.gauge.read(now))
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
            self.metrics.sample(row, now, pose, odom, self.ros_time())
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
            node.metrics.close(time.monotonic(), node.pose(), node.ros_time())
            context.update(first_localization_s=node.metrics.first_localization_s,
                           recorded_samples=node.metrics.samples, source_metrics=node.source_stats,
                           recorder_max_sample_gap_s=node.metrics.max_sample_gap_s,
                           camera_receiver_summary=node.camera_summary,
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
