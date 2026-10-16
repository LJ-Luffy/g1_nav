#!/usr/bin/env python3
"""Passive navigation evaluation. Recording never sends goals, velocities or services."""
import argparse
import base64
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

import yaml

ROOT = Path(__file__).resolve().parents[2]
OUTPUT = ROOT / 'logs/evaluation'
RESULTS = {4: 'succeeded', 5: 'canceled', 6: 'failed'}
RESULT_NAMES = dict(succeeded='成功', canceled='取消', replaced='换目标', failed='失败', interrupted='中断')
MODE_NAMES = dict(hardware='实机导航', dry_run='拟发送速度', simulation='离线模拟')
GOAL_FIELDS = '''goal_id action mode partial result action_status target_source start_s end_s duration_s
target_x_m target_y_m target_yaw_rad end_x_m end_y_m end_yaw_rad position_error_m
yaw_error_deg measurement first_motion_s distance_m velocity_distance_m mean_speed_mps
max_speed_mps reverse_m reverse_pct lateral_m lateral_pct turn_time_s pause_count
pause_time_s longest_pause_s pause_reasons planning_attempts replans recoveries
guard_stop_count guard_slow_time_s requested_without_motion_s data_missing_time_s
camera_stall_count camera_max_gap_s camera_mean_receive_fps camera_unknown_time_s
manual_position_error_cm manual_yaw_error_deg manual_collision_count manual_takeover_count
manual_note first_plan last_plan'''.split()
TRACE_FIELDS = '''t_s sample_gap_s goal_id x_m y_m yaw_rad pose_valid odom_x_m odom_y_m vx_mps vy_mps wz_rps
request_vx_mps request_vy_mps request_wz_rps output_vx_mps output_vy_mps output_wz_rps
state blocked guard_scale cmd_age_s controller_age_s odom_age_s cloud_age_s marking_age_s
localization_age_s cmd_hz controller_hz odom_hz cloud_hz marking_hz localization_hz
cmd_status_age_s camera_state camera_receive_fps camera_display_fps camera_age_s
camera_source_age_s camera_received_frames camera_last_stall_s camera_stall_count
cpu_pct memory_pct recorder_cpu_pct fitness_m2 inlier_ratio event'''.split()


def number(value):
    try:
        result = float(value)
        return result if math.isfinite(result) else None
    except (TypeError, ValueError):
        return None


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
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=False)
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

    def active(self):
        candidates = [g for g in self.goals.values() if not g.get('_ended')]
        return max(candidates, key=lambda g: g['_start_ros']) if candidates else None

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
        if goal_id in self.goals:
            g = self.goals[goal_id]
            if acceptance_known and not g['_acceptance_known']:
                g.update(_acceptance_known=True, _start_ros=accepted_ros,
                         _start_mono=now-max(0, ros_now-accepted_ros),
                         start_s=accepted_ros-self.start_ros, partial=int(accepted_ros < self.start_ros-0.2))
                self.attach_target(g)
            return g
        if len(self.goals) >= 5000:
            raise RuntimeError('单次记录超过 5000 个目标，请结束本轮评价后重新开始')
        age = max(0.0, ros_now-accepted_ros)
        g = dict.fromkeys(GOAL_FIELDS, '')
        g.update(goal_id=goal_id, action=action, mode=self.mode,
                 partial=int(accepted_ros < self.start_ros-0.2), start_s=accepted_ros-self.start_ros,
                 planning_attempts=0, replans=0, recoveries=0, pause_count=0,
                 distance_m=0.0, velocity_distance_m=0.0, max_speed_mps=0.0,
                 reverse_m=0.0, lateral_m=0.0, turn_time_s=0.0,
                 pause_time_s=0.0, longest_pause_s=0.0, guard_stop_count=0,
                 guard_slow_time_s=0.0, requested_without_motion_s=0.0, data_missing_time_s=0.0,
                 camera_stall_count=0, camera_max_gap_s=0.0, _camera_baseline=None,
                 camera_unknown_time_s=0.0,
                 _camera_fps_sum=0.0, _camera_fps_count=0, _camera_seen=False,
                 _start_ros=accepted_ros, _start_mono=now-age, _last_sample=None,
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
                self.end_goal(g, RESULTS[state], now, terminal_pose)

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
            g['replans'] = max(0, g['planning_attempts']-1)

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

    def plan(self, points):
        g = self.active()
        if g and points:
            encoded = json.dumps(points, separators=(',', ':'), allow_nan=False)
            if not g['first_plan']:
                g['first_plan'] = encoded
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

    def end_goal(self, g, result, now, pose):
        if g['_ended']:
            return
        self.close_pause(g, now)
        g.update(result=result, end_s=now-self.start_mono,
                 duration_s=max(0, now-g['_start_mono']), _ended=True,
                 _end_ros=self.start_ros+(now-self.start_mono), _end_mono=now,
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
        g['mean_speed_mps'] = g['velocity_distance_m']/max(g['duration_s'], 1e-6)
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

    def sample(self, row, now, pose, odom):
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
                    g['velocity_distance_m'] += speed*dt
                    g['reverse_m'] += max(-vx, 0)*dt
                    g['lateral_m'] += abs(vy)*dt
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
                    g['_pause_why'].update(filter(None, row.get('blocked', '').split('|')))
                    if not row.get('blocked'):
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

    def close(self, now, pose):
        for g in self.goals.values():
            if not g['_ended']:
                self.end_goal(g, 'interrupted', now, pose)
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
    trace = load_csv(directory / 'trace.csv', limit=6000)
    eligible = [g for g in goals if g.get('partial') != '1' and g.get('result') in ('succeeded', 'failed')]
    success = [g for g in eligible if g['result'] == 'succeeded']
    errors = [number(g.get('position_error_m')) for g in success]
    errors = [value*100 for value in errors if value is not None]
    manual_errors = [number(g.get('manual_position_error_cm')) for g in success]
    manual_errors = [value for value in manual_errors if value is not None and value >= 0]
    fmt = lambda value, digits=2: '—' if number(value) is None else f'{float(value):.{digits}f}'
    figures, warnings = [], list(context.get('warnings', []))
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
            for index, goal in enumerate(goals):
                try:
                    route = np.array(json.loads(goal.get('first_plan') or '[]'))
                    if len(route):
                        ax.plot(route[:, 0], route[:, 1], '--', alpha=0.5, label='初始规划路径' if index == 0 else None)
                except (ValueError, TypeError, IndexError):
                    pass
                gx, gy = number(goal.get('target_x_m')), number(goal.get('target_y_m'))
                if gx is not None and gy is not None:
                    ax.scatter([gx], [gy], marker='*', s=100, color='#d97918')
                    ax.annotate(str(index+1), (gx, gy), xytext=(5, 5), textcoords='offset points')
            paused = valid & (np.hypot(series('vx_mps'), series('vy_mps')) < 0.02)
            ax.scatter(x[paused], y[paused], s=8, color='#c75f54', label='低速/停顿采样')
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
            save(fig, '地图轨迹：星号为目标；红点包含正常停车，需结合时间线判断。')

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
            limits = context['hardware']
            events = [('相机停帧', lambda r: r.get('camera_state') == 'stale'),
                      ('障碍保护', lambda r: 'collision_' in r.get('blocked', '')),
                      ('状态观测中断', lambda r: r.get('state') == 'status_missing'),
                      ('点云过时', lambda r: (number(r.get('cloud_age_s')) or 0) > limits['sensor_timeout']),
                      ('里程计过时', lambda r: (number(r.get('odom_age_s')) or 0) > limits['sensor_timeout']),
                      ('控制指令过时', lambda r: (number(r.get('controller_age_s')) or 0) > limits['command_timeout']),
                      ('定位过时', lambda r: (number(r.get('localization_age_s')) or 0) > limits['localization_timeout'])]
            for index, (name, predicate) in enumerate(events):
                active = np.array([predicate(row) and (index == 0 or bool(row.get('goal_id'))) for row in trace])
                axes[0].scatter(t[active], np.full(active.sum(), index), marker='|', s=45)
            axes[0].set_yticks(range(len(events)), [item[0] for item in events])
            axes[0].set_title('异常时间线：同时发生表示相关线索，不直接证明因果')
            axes[1].plot(t, series('camera_receive_fps'), label='相机接纳帧率')
            axes[1].plot(t, series('camera_display_fps'), label='本机图像发布帧率')
            axes[1].set(xlabel='本轮时间 / s', ylabel='帧率 / FPS')
            axes[1].legend(loc='best')
            save(fig, '导航异常只标记活动目标时段，相机统计覆盖全程；这里的帧率不是 RViz 渲染帧率。')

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

    rows, details = [], []
    for index, goal in enumerate(goals, 1):
        error = number(goal.get('position_error_m'))
        rows.append('<tr>'+''.join('<td>'+esc(cell)+'</td>' for cell in [index,
            RESULT_NAMES.get(goal.get('result'), goal.get('result')),
            fmt(error*100 if error is not None else None) if goal.get('result') == 'succeeded' else '未到达',
            fmt(goal.get('yaw_error_deg'), 1), fmt(goal.get('duration_s'), 1),
            f'{goal.get("pause_count", "0")} 次 / {fmt(goal.get("pause_time_s"), 1)} s',
            goal.get('replans', '0'), fmt(goal.get('distance_m'))])+'</tr>')
        extra = dict(目标编号=goal['goal_id'], 导航接口=goal['action'],
                     Action原始状态码=goal.get('action_status'), 结束时距目标米=goal.get('position_error_m'),
                     起步等待秒=goal.get('first_motion_s'), 最长停顿秒=goal.get('longest_pause_s'),
                     停车原因=goal.get('pause_reasons'), 横移里程占比百分比=goal.get('lateral_pct'),
                     后退里程占比百分比=goal.get('reverse_pct'), 原地转向秒=goal.get('turn_time_s'),
                     规划尝试次数=goal.get('planning_attempts'), 恢复次数=goal.get('recoveries'),
                     保护停车次数=goal.get('guard_stop_count'), 保护减速秒=goal.get('guard_slow_time_s'),
                     请求后无运动最长秒=goal.get('requested_without_motion_s'), 数据缺失秒=goal.get('data_missing_time_s'),
                     相机已观测停帧次数=goal.get('camera_stall_count'), 相机最长已观测停帧秒=goal.get('camera_max_gap_s'),
                     相机状态未知或等待秒=goal.get('camera_unknown_time_s'),
                     相机平均接纳帧率=goal.get('camera_mean_receive_fps'),
                     终点测量方法=goal.get('measurement'), 目标坐标来源=goal.get('target_source') or '未捕获，误差留空',
                     记录中途加入=goal.get('partial'), 人工实测位置误差厘米=goal.get('manual_position_error_cm'),
                     人工实测朝向误差度=goal.get('manual_yaw_error_deg'), 人工碰撞次数=goal.get('manual_collision_count'),
                     人工接管次数=goal.get('manual_takeover_count'), 人工备注=goal.get('manual_note'))
        details.append('<details><summary>目标 '+str(index)+'：完整指标</summary><dl>'+''.join(
            '<dt>'+esc(key)+'</dt><dd>'+esc(value if value not in ('', None) else '—')+'</dd>' for key, value in extra.items())+'</dl></details>')
    rate = f'{100*len(success)/len(eligible):.1f}%' if eligible else '—'
    cards = [f'目标 {len(goals)} 个', f'成功 {len(success)} / 完成 {len(eligible)}（{rate}）',
             '平均估计位置误差 '+fmt(statistics.mean(errors) if errors else None)+f' cm（n={len(errors)}）',
             '最大估计位置误差 '+fmt(max(errors) if errors else None)+' cm']
    if manual_errors:
        cards.append(f'人工实测平均/最大误差 {fmt(statistics.mean(manual_errors))} / '
                     f'{fmt(max(manual_errors))} cm（n={len(manual_errors)}）')
    mode = MODE_NAMES.get(context.get('mode'), context.get('mode', '未知模式'))
    warning_html = ''.join('<li>'+esc(warning)+'</li>' for warning in warnings)
    pictures = ''.join('<figure><img alt="'+esc(title)+'" src="data:image/png;base64,'+data+'"><figcaption>'+esc(title)+'</figcaption></figure>' for title, data in figures)
    payload = json.dumps(context, ensure_ascii=False, allow_nan=False).replace('<', '\\u003c')
    page = '''<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>G1 导航评价报告</title><style>
body{font:15px/1.65 system-ui,sans-serif;color:#20333e;background:#f1f5f7;margin:0}main{max-width:1120px;margin:auto;padding:28px}
h1{margin:0}header,p,section,figure,details{margin-bottom:20px}header small{color:#55717e}.cards{display:flex;flex-wrap:wrap;gap:12px}.card,section,figure,details{background:white;border-radius:12px;padding:18px;box-shadow:0 2px 10px #20333e0b}.card{flex:1;min-width:170px;font-weight:650}.notice{background:#fff3d7;padding:14px;border-radius:10px}.scroll{overflow-x:auto}table{border-collapse:collapse;width:100%;white-space:nowrap}th,td{padding:10px;text-align:left;border-bottom:1px solid #e0e8ec}th{color:#47616e}figure{margin:0 0 20px}img{width:100%;height:auto}figcaption,small{color:#55717e}summary{cursor:pointer;font-weight:600}dl{display:grid;grid-template-columns:minmax(160px,1fr) 3fr;gap:8px}dd{margin:0;overflow-wrap:anywhere}pre{white-space:pre-wrap;overflow-wrap:anywhere}a{color:#146b84}
</style></head><body><main>'''
    page += '<header><h1>G1 导航评价报告</h1><small>'+esc(context.get('started_at', ''))+' · '+esc(mode)+' · 地图 '+esc(context.get('map_name', ''))+'</small></header>'
    page += '<p class="notice">位置与朝向误差来自定位估计，不能替代卷尺实测；取消、中断和中途加入的任务不计入成功率分母。缺失数据用“—”显示。'
    if not context.get('finished_at'):
        page += '本轮记录尚未结束，当前报告是已保存数据的快照。'
    if context.get('recording_error') or context.get('dropped_samples'):
        page += '本轮记录不完整，汇总仅基于已保存结果，请结合完整性说明查看。'
    if context.get('mode') != 'hardware':
        page += '本轮为'+esc(mode)+'，结果不代表真实机器人性能。'
    page += '</p><div class="cards">'+''.join('<div class="card">'+esc(card)+'</div>' for card in cards)+'</div>'
    page += '<section><h2>每个目标的成绩</h2><div class="scroll"><table><thead><tr>'+''.join('<th>'+name+'</th>' for name in ['目标', '结果', '估计位置误差/cm', '估计朝向误差/°', '耗时/s', '停顿', '重规划', '路程/m'])+'</tr></thead><tbody>'+''.join(rows)+'</tbody></table></div>'
    if not goals:
        page += '<p>本轮未捕获已接受的导航目标。只打开导航但没有设置目标时，不会生成虚假的成绩。</p>'
    page += '<p><a href="goals.csv">下载每个目标的数据</a> · <a href="trace.csv">下载过程数据</a></p></section>'
    page += pictures+''.join(details)
    page += '<section><h2>统计口径与完整性</h2><p>停顿：开始运动后，平移低于 0.02 m/s 且转向低于 0.03 rad/s 持续至少 1 s；排除已知目标 0.30 m 内的调整。路程由连续有效里程计计算；横移/后退占比按机身速度积分。重规划按规划 Action 的不同 UUID 计数。终点优先使用站稳后的 0.8 s 平均；未能等待时使用完成时刻快照并标注。数据中断、目标未捕获时，不推算精度。</p>'
    page += '<p>原始数据以 CSV 为准，长测试图表会抽稀。相机时间间隔由本机单调时钟统计，不冒充跨电脑端到端延迟；相机已接纳帧率、本机发布帧率与 RViz 渲染帧率不同。</p>'
    page += '<p>测试结束后可在 goals.csv 的 manual_* 列补填真实误差、碰撞和接管次数，再执行 <code>bash scripts/start.sh report '+esc(str(directory.relative_to(ROOT)) if directory.is_relative_to(ROOT) else str(directory))+'</code> 重新生成报告。</p>'
    if warnings:
        page += '<ul>'+warning_html+'</ul>'
    display_context = dict(context)
    if 'map' in context:
        display_context['map'] = {key: value if key != 'snapshot_png' else '地图快照已内嵌到本报告'
                                  for key, value in context['map'].items()}
    page += '<details><summary>配置、版本和运行统计</summary><pre>'+esc(json.dumps(display_context, ensure_ascii=False, indent=2))+'</pre></details></section>'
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


def session_context(config, mode, started, config_path):
    def git(*args):
        try:
            return subprocess.run(['git', '-C', str(ROOT), *args], capture_output=True,
                                  text=True, timeout=2, check=True).stdout.strip()
        except (OSError, subprocess.SubprocessError):
            return 'unknown'
    context = dict(schema_version=1, started_at=started.isoformat(timespec='seconds'), mode=mode,
                   map_name=config['map_name'], hardware=config, hardware_sha256=digest(config_path),
                   recorder_cpu_basis='system', logical_cpu_count=os.cpu_count(),
                   code_commit=git('rev-parse', 'HEAD'), working_tree=git('status', '--short'),
                   generated_nav_sha256=digest(ROOT / 'config/generated/nav2.yaml'), warnings=[])
    map_yaml = ROOT / 'maps' / config['map_name'] / 'map.yaml'
    if map_yaml.is_file():
        info = yaml.safe_load(map_yaml.read_text())
        image = (map_yaml.parent / info['image']).resolve()
        context['map'] = dict(image=str(image), sha256=digest(image),
                              resolution=info['resolution'], origin=info['origin'])
    return context


def record(config_path, mode, output_dir):
    from common import validate_config, dds_settings, dds_environment, require_dds
    config = yaml.safe_load(Path(config_path).read_text())
    validate_config(config)
    choice = dds_settings(config)['navigation']
    require_dds(choice)
    environment = dds_environment(choice, domain=config['ros_domain_id'])
    os.environ.clear()
    os.environ.update(environment)
    os.nice(10)
    import rclpy
    from rclpy.node import Node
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
    directory = Path(output_dir) / (started.strftime('%Y%m%d_%H%M%S_%f')+'_'+mode)
    context = session_context(config, mode, started, config_path)
    writer = SessionWriter(directory)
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
            super().__init__('g1_navigation_metrics')
            self.metrics = Metrics(config, mode, self.get_clock().now().nanoseconds*1e-9, writer)
            self.buffer = Buffer(cache_time=Duration(seconds=5))
            # Late subscribers need reliable transient-local delivery of latched static TF.
            static_tf_qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(TFMessage, '/tf', lambda msg: self.on_tf(msg, False), best)
            self.create_subscription(TFMessage, '/tf_static', lambda msg: self.on_tf(msg, True), static_tf_qos)
            self.odom = None
            self.loc = None
            self.command = None
            self.camera = None
            self.camera_summary = {}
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
            self.create_subscription(NavPath, '/plan', self.on_plan, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
            self.create_subscription(String, '/g1_cmd_status', self.on_command, best)
            self.create_subscription(String, '/g1_camera/status', self.on_camera, best)
            self.create_subscription(String, '/localization_status', self.on_quality, best)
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
                    self.metrics.plan(points)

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

        def on_log(self, message):
            if message.name.endswith('bt_navigator') and 'Received goal preemption request' in message.msg:
                self.metrics.preemptions.append(stamp_seconds(message.stamp))
            if message.level >= 30 and message.name != self.get_name():
                text = message.name+': '+message.msg[:350]
                if not self.warnings or self.warnings[-1]['text'] != text:
                    self.warnings.append(dict(t_s=round(time.monotonic()-self.metrics.start_mono, 3), text=text))
                    self.events.append(text)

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
                row['cmd_status_age_s'] = age
                if age <= 1.5:
                    row.update(state=data.get('state', ''), blocked='|'.join(data.get('blocked', [])),
                               guard_scale=data.get('collision_guard_scale'),
                               _no_motion_s=data.get('requested_without_motion_s', 0))
                    for key, prefix in [('input', 'request'), ('output', 'output')]:
                        values = data.get(key, [])
                        if isinstance(values, list) and len(values) == 3:
                            row.update(zip([prefix+'_vx_mps', prefix+'_vy_mps', prefix+'_wz_rps'], values))
                    for name in ['cmd', 'controller', 'odom', 'cloud', 'marking', 'localization']:
                        info = data.get('input_metrics', {}).get(name, {})
                        value = number(info.get('age_s', data.get('last_valid_age_s', {}).get(name)))
                        row[name+'_age_s'] = value+age if value is not None else None
                        row[name+'_hz'] = self.rates.get(name)
                else:
                    row.update(state='status_missing', blocked='status_observation_timeout')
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
            row['event'] = ' | '.join(self.events)
            self.events.clear()
            self.metrics.sample(row, now, pose, odom)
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
            node.metrics.close(time.monotonic(), node.pose())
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
    parser.add_argument('--report', nargs='?', const='latest', metavar='测试目录')
    args = parser.parse_args()
    if args.report is not None:
        if args.report == 'latest':
            candidates = [path.parent for path in OUTPUT.glob('*/goals.csv')]
            if not candidates:
                parser.error('项目 logs/evaluation/ 中还没有测试记录')
            directory = max(candidates, key=lambda path: path.name)
        else:
            directory = Path(args.report).expanduser()
        print('导航评价报告：'+str(build_report(directory)))
    else:
        record(args.config, args.mode, args.output_dir)


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError, KeyError, RuntimeError) as error:
        raise SystemExit('导航评价失败（不控制导航）：'+str(error))
