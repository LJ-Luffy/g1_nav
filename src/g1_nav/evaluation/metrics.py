"""Navigation evaluation: metrics. Read-only with respect to navigation."""
from g1_nav.paths import ROOT
import bisect
from collections import Counter, deque
import csv
from datetime import datetime
import gzip
import hashlib
import json
import math
from pathlib import Path
import re
import statistics
import time
import xml.etree.ElementTree as ET
import yaml
from g1_nav.evaluation.schema import (RESULTS, MODE_NAMES, TERMINAL_REASONS, GOAL_FIELDS)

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
    if not any(g.get('result') == 'interrupted' or (g.get('result') == 'failed' and
               (not g.get('failure_reason') or g.get('failure_source') in ('unknown', 'log_clue')))
               for g in goals):
        return
    by_id = {g['goal_id']: g for g in goals if g.get('goal_id')}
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
    for row in csv_rows(trace_file(directory)):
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
    for key in ('nav2_zero_count', 'fsm_id', 'fsm_age_s', 'fsm_read_code',
                'gate_compute_ms', 'gate_tick_gap_ms'):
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
    # Preserve the existing bounded safety diagnostics, not another cloud
    # subscriber or point-cloud recording process. These are raw CSV fields.
    row.update(guard_nearest_points_xyz=json.dumps(observation.get('nearest_points_xyz',[])[:8],separators=(',',':')),
               guard_blocking_point_xy=json.dumps(observation.get('blocking_point_xy'),separators=(',',':')),
               guard_geometry_frame=observation.get('geometry_frame'),
               guard_blocking_stage=observation.get('blocking_stage'),
               guard_minimum_gap_m=observation.get('minimum_gap_m'),
               guard_reference_gap_m=observation.get('reference_gap_m'))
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
        self.terminal_events = deque(maxlen=16)
        self.targets = deque(maxlen=32)
        self.named_targets = {}
        self.planners = deque(maxlen=4096)
        self.seen_planners = set()
        self.preview_planners = deque(maxlen=4096)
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
        state = data.get('state', '')
        if state in TERMINAL_REASONS:
            # A rejected goal can finish before its first Action status arrives.
            self.terminal_events.append((TERMINAL_REASONS[state],now))
        goal = self.diagnostic_goal(now)
        if goal:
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
        for reason, observed in self.terminal_events:
            if accepted_wall-.05 <= observed <= now and now-observed <= 1.:
                g['_terminal_reason'] = reason, observed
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
        return (g['result'] == 'failed' and g.get('failure_source')!='simulation_contact' and
                any(abs(stamp-g['_end_ros']) < 1.0 for stamp in self.preemptions)
                and any(other['action'] == g['action'] and g['_start_ros'] < other['_start_ros'] <= g['_end_ros']+0.1
                        for other in self.goals.values()))

    def feedback(self, goal_id, action, elapsed, recoveries, now, ros_now):
        g = self.ensure_goal(goal_id, action, ros_now-max(0, elapsed), now, ros_now, acceptance_known=False)
        g['recoveries'] = max(g['recoveries'], int(recoveries))

    def attach_planner(self, g, goal_id, accepted_ros):
        if goal_id not in g['_planner_ids']:
            g['_planner_ids'].add(goal_id)
            g['planning_attempts'] = len(g['_planner_ids'])

    def ignore_planner(self, goal_id):
        if not isinstance(goal_id, str) or not re.fullmatch('[0-9a-f]{32}', goal_id):
            return
        if goal_id in self.preview_planners:
            return
        self.preview_planners.append(goal_id)
        if goal_id in self.seen_planners:
            # The planner status and preview metadata arrive on independent DDS topics.
            self.planners = deque((item for item in self.planners if item[0] != goal_id), maxlen=self.planners.maxlen)
            for g in self.goals.values():
                g['_planner_ids'].discard(goal_id)
                g['planning_attempts'] = len(g['_planner_ids'])

    def planner(self, goal_id, accepted_ros):
        if goal_id in self.preview_planners or goal_id in self.seen_planners or accepted_ros < self.start_ros-0.2:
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
        if g['result'] == 'failed' and g.get('failure_source')!='simulation_contact':
            for key, source in [('_terminal_reason', 'recovery_status'), ('_failure_clue', 'log_clue')]:
                if key in g and -3 <= g[key][1]-g['_end_mono'] <= .5:
                    g['failure_reason'], g['failure_source'] = g[key][0], source
                    break
        if g['result'] in ('failed', 'inconsistent_success'):
            g['failure_reason'], g['failure_source'] = goal_end_reason(g, self.config)
        g['mean_speed_mps'] = g['velocity_distance_m']/max(g['_end_ros']-g['_start_ros'], 1e-6)
        if self.mode == 'mujoco':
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
                recovery = row.get('recovery_state') or ''
                recovery_pause = recovery.startswith('waiting_') or recovery in ('escaping', 'retrying')
                reasons = [r for r in row.get('blocked', '').split('|') if r and navigation_fault(row, r)]
                # Normal precision work uses the near-goal exemption.
                # A blocked or recovering robot can also stall inside that region.
                if not moving and g['first_motion_s'] != '' and (not near_goal or recovery_pause or reasons):
                    if g['_pause_start'] is None:
                        g['_pause_start'] = now-dt
                    g['_pause_why'].update(reasons)
                    if recovery_pause:
                        g['_pause_why'].add(recovery)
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
            simulated=self.mode == 'mujoco'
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


def trace_file(directory):
    """Resolve live/legacy CSV and the finalized wireless archive."""
    plain = Path(directory) / 'trace.csv'
    compressed = plain.with_suffix('.csv.gz')
    return compressed if compressed.is_file() else plain


def csv_rows(path):
    path = Path(path)
    if not path.is_file():
        return
    opener = gzip.open if path.suffix == '.gz' else open
    with opener(path, 'rt', encoding='utf-8-sig', errors='replace', newline='') as stream:
        for row in csv.DictReader(stream):
            if None not in row and None not in row.values():
                yield row


def load_csv(path, limit=None):
    rows, stride = [], 1
    for index, row in enumerate(csv_rows(path)):
        if index % stride == 0:
            rows.append(row)
            if limit and len(rows) > limit:
                stride *= 2
                rows = rows[::2]
    # The last sample belongs to the session even when it falls between strides.
    if rows and rows[-1] is not row and limit != 1:
        if limit and len(rows) == limit:
            rows[-1] = row
        else:
            rows.append(row)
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


