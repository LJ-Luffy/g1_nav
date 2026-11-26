"""运动准入、指令过渡和最终刹停检查；导入时不连接机器人。"""
from bisect import bisect_left
from collections import deque
import fcntl
import hashlib
import math
import os
from pathlib import Path
import time

import numpy as np
from scipy.spatial.transform import Rotation
from scipy.spatial import ConvexHull, QhullError

from g1_nav.configuration.common import sensor_in_base, COLLISION_QUANTIZATION_MARGIN

ESCAPE_MIN_DISTANCE = .10
ESCAPE_MAX_DISTANCE = .50
ESCAPE_MAX_TIME = 8.
ESCAPE_MAX_SPEED = .15
ESCAPE_SWAY_ALLOWANCE = .01


def validate_navigation_fsm(code, fsm):
    """启动时准入已有行走/走跑状态；只检查回读结果，不切换运控模式。"""
    # 29 DOF设备的ai_sport 8.6.x.x起使用802；同时兼容旧版801。
    if code != 0 or type(fsm) is not int or fsm not in (500, 501, 801, 802):
        raise RuntimeError(
            f'G1 行走服务尚未就绪：code={code}, fsm={fsm}。'
            '导航允许 FSM 500/501（常规运控）或 801/802（走跑运控，802用于新版29 DOF设备）；'
            '请先用遥控器确认已进入对应运控状态')


def read_navigation_fsm(read_state, pause=time.sleep):
    """仅重试DDS发现期的发送失败/超时；不重试或放行不支持的运控状态。"""
    for attempt in range(3):
        code, fsm = read_state()
        if code not in (3102, 3104) or attempt == 2:
            validate_navigation_fsm(code, fsm)
            return fsm
        pause(.25)


def acquire_command_lock(interface, directory=None, role='command'):
    """同一用户、SDK域0和网卡只保留一个速度发送进程；退出自动释放。"""
    root = Path(directory or os.environ.get('XDG_RUNTIME_DIR', f'/tmp/g1-nav-{os.getuid()}'))
    root.mkdir(parents=True, exist_ok=True, mode=0o700)
    key = hashlib.sha256(f'0:{interface}'.encode()).hexdigest()[:16]
    handle = (root / f'g1-nav-{role}-{key}.lock').open('a+')
    try:
        fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        handle.close()
        owner = '导航正在运行' if role == 'navigation' else '实机速度发送进程'
        raise RuntimeError(f'网卡 {interface} 已有{owner}，请先退出原导航') from None
    handle.seek(0); handle.truncate(); handle.write(str(os.getpid())); handle.flush()
    return handle  # 不删除锁文件，避免旧文件与新文件形成两把锁。


class SdkSendMetrics:
    """发送线程的有界统计；调用方用锁保护读写，不进行SDK调用。"""
    def __init__(self):
        self.starts = deque(maxlen=200)
        self.count = self.errors = 0
        self.approval_timeout_stops = 0
        self.max_call_ms = self.max_gap_ms = 0.0
        self.last_reason = ''
        self.last_velocity = None
        self.last_code = None

    def record(self, started, finished, code, reason, velocity=None):
        if self.starts:
            self.max_gap_ms = max(self.max_gap_ms, (started-self.starts[-1])*1000.)
        self.starts.append(started)
        self.max_call_ms = max(self.max_call_ms, (finished-started)*1000.)
        self.count += 1
        self.errors += code != 0
        if reason == 'approval_timeout' and self.last_reason != reason:
            self.approval_timeout_stops += 1
        self.last_reason = reason
        self.last_velocity = list(velocity) if velocity is not None else None
        self.last_code = code

    def snapshot(self, now):
        values = list(self.starts)
        age = now-values[-1] if values else None
        hz = None if len(values)<2 else ((len(values)-1)/(values[-1]-values[0])
              if values[-1]>values[0] and 0<=age<=.5 else 0.)
        return dict(send_count=self.count, error_count=self.errors, send_hz=hz,
                    approval_timeout_stops=self.approval_timeout_stops,
                    send_age_s=age, call_max_ms=self.max_call_ms,
                    send_max_gap_ms=self.max_gap_ms, last_reason=self.last_reason,
                    last_velocity=self.last_velocity, last_code=self.last_code)


def pointcloud_xyz(message):
    """Read xyz without assuming packed rows, little endian, or PCL's point stride."""
    fields = {f.name: f for f in message.fields}
    if not all(k in fields for k in ('x', 'y', 'z')):
        raise ValueError('点云缺少 xyz 字段')
    endian = '>' if message.is_bigendian else '<'
    formats, offsets = [], []
    for key in ('x', 'y', 'z'):
        field = fields[key]
        if field.datatype not in (7, 8) or field.count != 1:
            raise ValueError('点云 xyz 必须是浮点标量')
        fmt = endian + ('f4' if field.datatype == 7 else 'f8')
        if field.offset < 0 or field.offset + np.dtype(fmt).itemsize > message.point_step:
            raise ValueError('点云字段超出 point_step')
        formats.append(fmt)
        offsets.append(field.offset)
    if message.width == 0 or message.height == 0:
        if message.data:
            raise ValueError('空点云带有非空数据')
        return np.empty((0, 3))
    if (message.row_step < message.width * message.point_step or
            len(message.data) < message.height * message.row_step):
        raise ValueError('点云数据长度或 row_step 无效')
    dtype = np.dtype(dict(names=['x', 'y', 'z'], formats=formats, offsets=offsets,
                          itemsize=message.point_step))
    cloud = np.ndarray((message.height, message.width), dtype=dtype,
                       buffer=message.data, strides=(message.row_step, message.point_step))
    xyz = np.column_stack([cloud[k].reshape(-1) for k in ('x', 'y', 'z')])
    valid = np.isfinite(xyz).all(axis=1)
    if not valid.any():
        raise ValueError('非空障碍点云没有任何有效坐标')
    return xyz[valid]


def inside_padded_polygon(points, polygon, padding):
    """Interior plus a distance margin, also supporting concave footprints."""
    result = np.zeros(len(points), dtype=bool)
    close = result.copy()
    for a, b in zip(polygon, np.roll(polygon, -1, axis=0)):
        edge = b - a
        length_sq = float(edge @ edge)
        if length_sq < 1e-12:
            continue
        fraction = np.clip(np.einsum('ij,j->i', points-a, edge) / length_sq, 0, 1)
        delta = points - a - fraction[:, None] * edge
        close |= np.einsum('ij,ij->i', delta, delta) <= padding * padding
        if abs(edge[1]) > 1e-12:
            result ^= ((a[1] > points[:, 1]) != (b[1] > points[:, 1])) & (
                points[:, 0] < a[0] + edge[0] * (points[:, 1] - a[1]) / edge[1])
    return result | close


def polygon_clearance(points, polygon):
    """Signed distance to the physical footprint; negative means inside."""
    distance = np.full(len(points), np.inf)
    inside = np.zeros(len(points), dtype=bool)
    for a, b in zip(polygon, np.roll(polygon, -1, axis=0)):
        edge = b-a; length = float(edge@edge)
        if length < 1e-12: continue
        fraction = np.clip(np.einsum('ij,j->i', points-a, edge)/length, 0., 1.)
        delta = points-a-fraction[:, None]*edge
        distance = np.minimum(distance, np.sqrt(np.einsum('ij,ij->i', delta, delta)))
        if abs(edge[1]) > 1e-12:
            inside ^= ((a[1] > points[:, 1]) != (b[1] > points[:, 1])) & (
                points[:, 0] < a[0]+edge[0]*(points[:, 1]-a[1])/edge[1])
    return np.where(inside, -distance, distance)


def ramp_rearmed_command(command, previous, dt, config):
    """正常速度变化从实际批准值平滑过渡，再进行完整刹停检查。

    分量换向不能突然清零。明确的整车零速度、回调停车与后续避碰保护
    仍直接停车；此处不为保护停车添加减速尾巴。
    """
    if not any(command):
        return 0., 0., 0.
    dt=max(0.,min(.1,dt));result=[]
    for target,last,acceleration in zip(command,previous,
            (config['linear_acceleration'],config['lateral_acceleration'],config['angular_acceleration'])):
        result.append(last+max(-acceleration*dt,min(acceleration*dt,target-last)))
    return tuple(result)


class MotionSafety:
    """Compensate scan motion, then check the requested stopping sweep in 2D."""
    def __init__(self, config):
        self.config = config
        self.sensor_rotation, self.sensor_position = sensor_in_base(config)
        self.footprint = np.asarray(config['footprint'], dtype=float)
        low,high=self.footprint.min(axis=0),self.footprint.max(axis=0)
        corners={(x,y) for x in (low[0],high[0]) for y in (low[1],high[1])}
        edges=np.roll(self.footprint,-1,axis=0)-self.footprint
        self.rectangle_bounds=((low,high) if len(self.footprint)==4 and
            set(map(tuple,self.footprint))==corners and
            np.all(np.count_nonzero(edges,axis=1)==1) else None)
        guard = config.get('collision_guard', {})
        self.padding = float(guard.get('padding', 0.06))
        self.reaction_time = float(guard.get('reaction_time', 0.20))
        self.release_time = float(guard.get('release_time', 0.20))
        self.acceleration = np.array([config['linear_acceleration'],
                                      config['lateral_acceleration'], config['angular_acceleration']])
        self.history = deque(maxlen=100)
        self.pending = None
        self.points = None
        self.recent_scans = deque(maxlen=3)
        self.cloud_stamp = -math.inf
        self.observation = {}

    def add_odometry(self, stamp, position, rotation):
        if self.history and stamp <= self.history[-1][0]:
            return
        self.history.append((stamp, np.asarray(position, dtype=float), rotation,
                             Rotation.from_matrix(rotation).as_quat()))
        self._process_pending()

    def add_cloud(self, stamp, points):
        """Rigid-mount input for offline fixtures; live input uses TF in odom."""
        body = points @ self.sensor_rotation.T + self.sensor_position
        self.pending = (stamp, body)
        self._process_pending()

    def add_world_cloud(self,stamp,points):
        """Accept measurement-time TF geometry without a rigid-mount shortcut."""
        world=np.asarray(points,dtype=float)
        if world.ndim!=2 or world.shape[1]!=3 or not np.isfinite(world).all():
            raise ValueError('避碰世界点云必须是有限的N×3数组')
        self._accept_world_cloud(stamp,world)

    def _process_pending(self):
        if self.pending is None or not self.history:
            return
        stamp, body = self.pending
        times = [p[0] for p in self.history]
        index = bisect_left(times, stamp)
        if index < len(times) and abs(times[index] - stamp) < 1e-6:
            _, position, rotation, _ = self.history[index]
        elif index == 0:
            self.pending = None  # Outside history: never substitute latest TF.
            return
        elif index == len(times):
            return  # Keep only this latest scan until its odometry arrives.
        else:
            left, right = self.history[index - 1], self.history[index]
            dt = right[0] - left[0]
            if dt > self.config['sensor_timeout']:
                self.pending = None
                return
            fraction = (stamp - left[0]) / dt
            position = left[1] + fraction * (right[1] - left[1])
            q1, q2 = left[3], right[3]
            if q1 @ q2 < 0:
                q2 = -q2
            quaternion = (1 - fraction) * q1 + fraction * q2
            rotation = Rotation.from_quat(quaternion).as_matrix()
        world = body @ rotation.T + position
        self._accept_world_cloud(stamp,world)
        self.pending = None

    def _accept_world_cloud(self,stamp,world):
        # Two missing 10 Hz observations must not instantly release a person
        # from the braking sweep. The world-frame memory expires after 0.2 s;
        # it is not a persistent costmap and does not stop for distant people.
        if stamp < self.cloud_stamp or (stamp == self.cloud_stamp and self.points is not None):
            return
        self.recent_scans.append((stamp, world))
        while self.recent_scans and stamp-self.recent_scans[0][0] > self.release_time+1e-6:
            self.recent_scans.popleft()
        self.points = np.concatenate([scan for _, scan in self.recent_scans], axis=0)
        self.cloud_stamp = stamp

    def _footprint_points(self):
        """Project odom points into the yaw-only base_footprint, like Nav2.

        Full 6-DoF poses remain necessary when registering a scan in odom.
        Applying the inverse roll/pitch again before a 2-D test would mix
        obstacle height into XY, unlike the footprint and escape vectors.
        """
        _, position, rotation, _ = self.history[-1]
        yaw = math.atan2(rotation[1, 0], rotation[0, 0])
        cosine, sine = math.cos(yaw), math.sin(yaw)
        yaw_rotation = np.array([[cosine, -sine, 0.],
                                 [sine, cosine, 0.], [0., 0., 1.]])
        relative = self.points-position
        relative = relative.copy()
        relative[:, 2] = self.points[:, 2]  # base_footprint lies at odom Z=0.
        return relative @ yaw_rotation

    def _stopping_poses(self, target, reaction, initial_velocity=None):
        """Shared reaction + braking integration for point and hull checks."""
        target = np.asarray(target, dtype=float)
        velocity = np.asarray(target if initial_velocity is None else initial_velocity,
                              dtype=float).copy()
        dt = .025
        horizon = reaction + max(np.maximum(np.abs(velocity), np.abs(target)) / self.acceleration) + dt
        x = y = yaw = 0.
        for t in np.arange(0., horizon + dt, dt):
            yield x, y, yaw
            c, s = math.cos(yaw), math.sin(yaw)
            x += (velocity[0]*c - velocity[1]*s)*dt
            y += (velocity[0]*s + velocity[1]*c)*dt
            yaw += velocity[2]*dt
            if t >= reaction:
                velocity = np.sign(velocity)*np.maximum(0., np.abs(velocity)-self.acceleration*dt)
            elif initial_velocity is not None:
                velocity += np.clip(target-velocity, -self.acceleration*dt, self.acceleration*dt)

    def _motion_hull(self, target, reaction, initial_velocity=None, with_endpoint=False):
        """Conservative convex envelope of the shared stopping prediction."""
        target=np.asarray(target,dtype=float)
        velocity=np.asarray(target if initial_velocity is None else initial_velocity,dtype=float)
        if target.shape!=(3,) or velocity.shape!=(3,) or not np.isfinite([*target,*velocity]).all():return None
        poses=[]
        for x,y,yaw in self._stopping_poses(target,reaction,initial_velocity):
            c,s=math.cos(yaw),math.sin(yaw)
            poses.append(self.footprint@np.array([[c,s],[-s,c]])+[x,y])
        vertices=np.concatenate(poses)
        try:
            hull=vertices[ConvexHull(vertices).vertices]
            return (hull,poses[-1]) if with_endpoint else hull
        except (QhullError,ValueError):return None

    def _receding_is_free(self, points, command, measured, reaction):
        """Leave an existing margin overlap, never enter a new one.

        This is a velocity admission check, not a controller or motion request.
        The measured stopping sweep must remain physically clear. At least
        one overlapping return must become farther away by the stop.
        """
        if math.hypot(*command[:2])>ESCAPE_MAX_SPEED+1e-6 or abs(command[2])>.120001:return False
        current=polygon_clearance(points,self.footprint)
        overlap=current<self.padding
        if not np.any(overlap):return False
        if np.any(current<=COLLISION_QUANTIZATION_MARGIN):return False
        if not self._sweep_is_free(points,command,reaction,initial_velocity=measured,
                padding=self.padding,margin_exit=True):return False
        prediction=self._motion_hull(command,reaction,measured,with_endpoint=True)
        if prediction is None:return False
        endpoint=polygon_clearance(points,prediction[1])
        return bool(np.all(endpoint[overlap]>=current[overlap]-1e-5) and
                    np.any(endpoint[overlap]>current[overlap]+1e-4))

    def _exit_clearance_floor(self, current):
        """Keep new margins clear; leave existing contact without deepening it.

        Within an existing margin overlap, allow stance sway down to the
        existing quantization budget. Actual contact may only be relieved.
        """
        return np.where(current>=self.padding,self.padding,
                        np.minimum(current,COLLISION_QUANTIZATION_MARGIN))

    def _inside_body(self, points, padding):
        # Exact Euclidean dilation of an axis-aligned rectangle, including
        # rounded corners. Custom/nonrectangular footprints keep the general test.
        if self.rectangle_bounds is None:
            return inside_padded_polygon(points,self.footprint,padding)
        low,high=self.rectangle_bounds
        delta=np.maximum(np.maximum(low-points,points-high),0.)
        return np.einsum('ij,ij->i',delta,delta)<=padding*padding

    def _sweep_is_free(self, points, velocity, reaction, initial_velocity=None, padding=None,
                       margin_exit=False, record=False, escape_target=None):
        if not len(points):
            return True
        padding = self.padding + COLLISION_QUANTIZATION_MARGIN if padding is None else padding
        if margin_exit:
            current=polygon_clearance(points,self.footprint)
            floor=self._exit_clearance_floor(current)
            prediction=self._motion_hull(velocity,reaction,initial_velocity,with_endpoint=True)
            if prediction is None:return False
            hull,stop=prediction
            clearance=polygon_clearance(points,hull)
            hit=clearance<floor-1e-5
            if escape_target is not None and initial_velocity is not None and hit.any():
                # Allow a small measured dip into padding while stepping away.
                # The commanded sweep must keep clearing the same returns,
                # and even the measured stop must recover full padding.
                allowance=min(ESCAPE_SWAY_ALLOWANCE,.25*self.padding)
                sway=hit&(current>=self.padding)&(clearance>=self.padding-allowance)
                if sway.any():
                    commanded=self._motion_hull(velocity,reaction,with_endpoint=True)
                    if commanded is not None:
                        nearby=points[sway];base=current[sway]
                        receding=(polygon_clearance(nearby-escape_target,self.footprint)>base+1e-4)
                        receding&=polygon_clearance(nearby,commanded[0])>=base-1e-5
                        receding&=polygon_clearance(nearby,commanded[1])>base+1e-4
                        receding&=polygon_clearance(nearby,stop)>=self.padding-1e-5
                        hit[sway]=~receding
            if hit.any() and record:
                at=int(np.flatnonzero(hit)[0]);self.observation.update(
                    blocking_point_xy=points[at].round(4).tolist(),blocking_stage='escape_braking_envelope',
                    minimum_gap_m=float(clearance[at]),reference_gap_m=float(floor[at]))
            return not bool(hit.any())
        target = np.asarray(velocity, dtype=float)
        velocity = np.asarray(velocity if initial_velocity is None else initial_velocity, dtype=float).copy()
        if not np.any(np.abs(velocity) > 1e-8) and not np.any(np.abs(target) > 1e-8):
            hit=self._inside_body(points,padding)
            if record and hit.any():
                at=int(np.flatnonzero(hit)[0])
                self.observation.update(blocking_point_xy=points[at].round(4).tolist(),
                    blocking_pose_xyyaw=[0.,0.,0.],blocking_at_start=True,
                    blocking_stage='current_footprint',
                    minimum_gap_m=float(polygon_clearance(points[at:at+1],self.footprint)[0]),
                    reference_gap_m=float(padding))
            return not hit.any()
        # Same 25 ms poses and every original point, checked in small batches.
        # Avoid hundreds of tiny NumPy/polygon calls per velocity proposal;
        # bounded batches retain early rejection for dense nearby obstacles.
        poses=np.asarray(list(self._stopping_poses(target,reaction,initial_velocity)))
        for offset in range(0,len(poses),8):
            batch=poses[offset:offset+8]
            cosine=np.cos(batch[:,2,None]);sine=np.sin(batch[:,2,None])
            dx=points[None,:,0]-batch[:,0,None];dy=points[None,:,1]-batch[:,1,None]
            local=np.stack((dx*cosine+dy*sine,-dx*sine+dy*cosine),axis=-1).reshape(-1,2)
            hit=self._inside_body(local,padding)
            if hit.any():
                if record:
                    flat=int(np.flatnonzero(hit)[0]);step,at=divmod(flat,len(points))
                    x,y,yaw=batch[step]
                    self.observation.update(blocking_point_xy=points[at].round(4).tolist(),
                        blocking_pose_xyyaw=[float(x),float(y),float(yaw)],blocking_at_start=offset+step==0,
                        blocking_stage='current_footprint' if offset+step==0 else 'braking_sweep',
                        minimum_gap_m=float(polygon_clearance(local[flat:flat+1],self.footprint)[0]),
                        reference_gap_m=float(padding))
                return False
        return True

    def escape_geometry(self, start, target, ros_now, measured=(0.,0.,0.), record=False):
        """Validate a bounded odom-frame escape against current ORIGINAL points.

        Existing overlap may be relieved without deepening it. New obstacles
        keep their full margin, including the measured stopping envelope;
        the endpoint recovers full padding. This sends no commands.
        """
        def deny(reason, **details):
            if record:self.observation.update(blocking_stage=reason,**details)
            return None
        if self.points is None or not self.history or len(start)!=3 or len(target)!=2:return deny('escape_missing_geometry')
        values = np.asarray([*start, *target], dtype=float)
        if not np.isfinite(values).all():return deny('escape_nonfinite')
        if not -.2 <= ros_now-self.cloud_stamp <= self.config['sensor_timeout']:return deny('escape_cloud_age')
        stamp, position, rotation, _ = self.history[-1]
        if not -.2 <= ros_now-stamp <= self.config['sensor_timeout']:return deny('escape_odom_age')
        yaw = math.atan2(rotation[1, 0], rotation[0, 0])
        error = math.atan2(math.sin(start[2]-yaw), math.cos(start[2]-yaw))
        if np.linalg.norm(np.asarray(start[:2])-position[:2]) > ESCAPE_MAX_DISTANCE+.06 or abs(error) > .16:
            return deny('escape_start_bounds',start_distance_m=float(np.linalg.norm(np.asarray(start[:2])-position[:2])),yaw_drift_rad=error)
        length = np.linalg.norm(np.asarray(target)-start[:2])
        if not ESCAPE_MIN_DISTANCE-1e-6 <= length <= ESCAPE_MAX_DISTANCE+.011:return deny('escape_length',length_m=float(length))
        vector = (np.asarray(target)-position[:2]) @ np.array([[math.cos(yaw), -math.sin(yaw)],
                                                              [math.sin(yaw), math.cos(yaw)]])
        remaining = np.linalg.norm(vector)
        if remaining > ESCAPE_MAX_DISTANCE+.06:return deny('escape_remaining',remaining_m=float(remaining))
        points = self._footprint_points()[:, :2]
        # Retain the whole nearby neighbourhood, including the obstacle being
        # left behind. A candidate corridor alone can hide the closest object
        # and incorrectly select an exit toward a different obstacle.
        reach=np.linalg.norm(self.footprint,axis=1).max()+max(remaining,ESCAPE_MAX_DISTANCE)+self.padding
        points=points[np.linalg.norm(points,axis=1)<=reach]
        if not len(points):return vector
        floor=self._exit_clearance_floor(polygon_clearance(points,self.footprint))
        def contact(stage, mask, clearance):
            if record and np.any(mask):
                at=int(np.flatnonzero(mask)[0])
                self.observation.update(blocking_stage=stage,
                    blocking_point_xy=points[at].round(4).tolist(),
                    minimum_gap_m=float(clearance[at]),reference_gap_m=float(floor[at]))
        # The complete straight translation sweeps the convex hull of its
        # start/end polygons. Avoid repeated point tests at dozens of poses.
        vertices=np.concatenate([self.footprint,self.footprint+vector])
        try:hull=vertices[ConvexHull(vertices).vertices]
        except (QhullError,ValueError):return None
        clearance=polygon_clearance(points,hull)
        hit=clearance<floor-1e-5
        if np.any(hit):
            contact('escape_translation_envelope',hit,clearance)
            return None
        clearance=polygon_clearance(points-vector,self.footprint)
        if np.any(clearance < self.padding-1e-5):
            contact('escape_endpoint',clearance<self.padding-1e-5,clearance)
            return None
        return vector

    def escape_preflight(self, start, target, ros_now, measured):
        if not self.history:return False
        vector=self.escape_geometry(start,target,ros_now,measured)
        if vector is None or np.linalg.norm(vector)<1e-5: return False
        points=self._footprint_points()[:, :2]
        # The costmap selects the exit. Raw measurements veto new collision
        # and worsening contact, without requiring a visible near return or
        # improvement of the single closest point (which may be a side wall).
        reaction=self.reaction_time+max(0.,ros_now-self.cloud_stamp)
        horizon=reaction+max(np.max(np.abs(measured)/self.acceleration),.025/min(self.acceleration[:2]))+.025
        radius=np.linalg.norm(self.footprint,axis=1).max()+self.padding+max(.025,np.linalg.norm(measured[:2]))*horizon
        points=points[np.linalg.norm(points,axis=1)<=radius]
        command=(*(.025*vector/np.linalg.norm(vector)),0.)
        return self._sweep_is_free(points,command,reaction,
                                   initial_velocity=measured,margin_exit=True,escape_target=vector)

    def limit(self, command, measured, ros_now, monotonic_now, escape=None):
        self.observation = {}
        if self.points is None or not self.history:
            return (0.0, 0.0, 0.0), 'obstacle_geometry', 0.0
        age = ros_now - self.cloud_stamp
        if not -0.2 <= age <= self.config['sensor_timeout']:
            return (0.0, 0.0, 0.0), 'obstacle_geometry_stale', 0.0
        # Include the unseen interval since this scan in the reaction budget.
        reaction = self.reaction_time + max(0.0, age)
        measured = tuple(measured or (0.0, 0.0, 0.0))
        bounds = np.array([self.config['max_forward_speed'], self.config['max_lateral_speed'],
                           self.config['max_yaw_speed']]) * 3 + 0.2
        if not np.isfinite(measured).all() or np.any(np.abs(measured) > bounds):
            return (0.0, 0.0, 0.0), 'measured_velocity_invalid', 0.0
        # The smoother has already finished stopping. Reclassifying a zero
        # request as a blocked recovery pulse cannot make its output safer,
        # but can consume a direction before any movement is requested.
        if not any(command):
            return (0.0, 0.0, 0.0), None, 0.0
        footprint_points = self._footprint_points()
        points = footprint_points[:, :2]
        margin_exit = False
        if escape is not None:
            vector=None
            try:
                vector = self.escape_geometry(escape['start'], escape['target'], ros_now,measured,record=True)
                direction = np.asarray(command[:2]); speed = np.linalg.norm(direction)
                # Independent X/Y acceleration limits can briefly combine
                # into a vector above the escape cap while changing bearing.
                # Limit that vector before the full measured/raw sweep below,
                # instead of injecting a zero and restarting the ramp.
                if speed>ESCAPE_MAX_SPEED:
                    direction=direction*(ESCAPE_MAX_SPEED/speed)
                    command=(float(direction[0]),float(direction[1]),command[2])
                    speed=ESCAPE_MAX_SPEED
                # Acceleration-limited commands can lag a changing bearing,
                # especially in the final centimetres. Require progress toward
                # the fixed endpoint; the actual braking hull still has to
                # pass every clearance check below. A 15-degree cone used to
                # cancel safe exits just before reaching their endpoint.
                margin_exit = bool(vector is not None and 0 < speed <= ESCAPE_MAX_SPEED+1e-6 and
                    abs(command[2]) <= .120001 and
                    direction@vector > 0.)
            except (KeyError,TypeError,ValueError): pass
            if not margin_exit:
                if vector is not None:self.observation.update(blocking_stage='escape_command_bounds',
                    command=list(command),vector=vector.tolist(),speed_mps=float(speed),
                    direction_cosine=float(direction@vector/max(1e-12,speed*np.linalg.norm(vector))))
                return (0.,0.,0.), 'collision_stopping_distance', 0.
        speed = max(math.hypot(*command[:2]), math.hypot(*measured[:2]))
        stopping_time = max(np.max(np.abs(command) / self.acceleration),
                            np.max(np.abs(measured) / self.acceleration))
        reach = np.linalg.norm(self.footprint, axis=1).max() + self.padding + 0.03 + speed * (reaction + stopping_time)
        observed = len(points)
        exact_points = points[np.linalg.norm(points, axis=1) <= reach]
        points = exact_points
        if len(exact_points):
            # Bound CPU cost without discarding a thin obstacle. Cell centres
            # move points by at most 1.42 cm; add 1.5 cm to collision padding.
            cells = np.unique(np.floor(points / 0.02).astype(np.int64), axis=0)
            points = (cells + 0.5) * 0.02
        nearest = exact_points[np.argsort(np.linalg.norm(exact_points, axis=1))[:8]]
        self.observation = dict(observed_points=observed, retained_points=len(exact_points),
                                voxel_points=len(points), nearest_points=nearest.round(3).tolist(),
                                braking_time_s=float(stopping_time), exact_recheck=False)
        # Keep height in diagnostics: a shoulder return and a chair leg can
        # share the same XY projection but need very different root-cause fixes.
        nearby=footprint_points
        if len(nearby):
            closest=np.argsort(np.linalg.norm(nearby[:,:2],axis=1))[:8]
            self.observation['nearest_points_xyz']=nearby[closest].round(3).tolist()
        self.observation['geometry_frame']='base_footprint'
        self.observation['margin_exit'] = margin_exit

        def sweep_is_free(velocity, initial_velocity=None):
            if margin_exit:
                # No voxel shell can authorize this exception: validate the
                # actual measured points, including measured stopping motion.
                return self._sweep_is_free(exact_points,velocity,reaction,initial_velocity,
                                           margin_exit=True,record=True,escape_target=vector)
            if self._sweep_is_free(points, velocity, reaction, initial_velocity):
                return True
            # Voxel centres + their displacement margin prove a sweep FREE,
            # but cannot prove collision: the conservative shell can overlap
            # even when every original return is beyond the configured 6 cm.
            # Recheck those original nearby points with the SAME configured
            # padding. Never discard a real return or bypass a true overlap.
            self.observation['exact_recheck'] = True
            return self._sweep_is_free(exact_points, velocity, reaction, initial_velocity,
                                       padding=self.padding,record=True)

        start_overlap=bool(len(exact_points) and np.any(
            polygon_clearance(exact_points,self.footprint)<self.padding))
        if not margin_exit and not sweep_is_free(measured) and not start_overlap:
            return (0.0, 0.0, 0.0), 'collision_stopping_distance', 0.0
        def admissible(scale):
            candidate = tuple(v * scale for v in command)
            normal_free=(sweep_is_free(candidate) and sweep_is_free(candidate, initial_velocity=measured))
            receding=(not margin_exit and not normal_free and start_overlap and
                      self._receding_is_free(exact_points,candidate,measured,reaction))
            return normal_free or receding,receding

        scales=sorted({1.,.75,.5,.25,.125,min(1.,ESCAPE_MAX_SPEED/max(math.hypot(*command[:2]),1e-8))},reverse=True)
        upper=1.
        for scale in scales:
            free,receding=admissible(scale)
            if free:
                # Refine a tested safe command toward the rejected one. Every
                # proposal gets the SAME measured/raw stopping checks; no
                # monotonicity assumption can authorize an untested speed.
                if scale<upper:
                    for _ in range(4):
                        middle=(scale+upper)/2
                        valid,retreat=admissible(middle)
                        if valid:scale,receding=middle,retreat
                        else:upper=middle
                self.observation['receding_margin_exit']=receding
                return tuple(v*scale for v in command), None, scale
            upper=scale
        return (0.0, 0.0, 0.0), 'collision_stopping_distance', 0.0
