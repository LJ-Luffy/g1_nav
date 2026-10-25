"""最终速度保护几何：点云运动补偿、完整轮廓与刹停扫掠检查。"""
from bisect import bisect_left
from collections import deque
import math

import numpy as np
from scipy.spatial.transform import Rotation

from common import sensor_in_base, COLLISION_QUANTIZATION_MARGIN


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
        fraction = np.clip((points - a) @ edge / length_sq, 0, 1)
        delta = points - a - fraction[:, None] * edge
        close |= np.einsum('ij,ij->i', delta, delta) <= padding * padding
        if abs(edge[1]) > 1e-12:
            result ^= ((a[1] > points[:, 1]) != (b[1] > points[:, 1])) & (
                points[:, 0] < a[0] + edge[0] * (points[:, 1] - a[1]) / edge[1])
    return result | close


def ramp_rearmed_command(command, previous, dt, config):
    """Resume from the last approved output; protective reductions stay immediate.

    Apply this BEFORE collision checking. An upstream open-loop smoother may
    still hold full speed while a safety stop has actually been sending zero.
    """
    dt=max(0.,min(.1,dt));result=[]
    for target,last,acceleration in zip(command,previous,
            (config['linear_acceleration'],config['lateral_acceleration'],config['angular_acceleration'])):
        if target*last<0: result.append(0.)
        elif abs(target)>abs(last): result.append(math.copysign(min(abs(target),abs(last)+acceleration*dt),target))
        else: result.append(target)
    return tuple(result)


class MotionSafety:
    """Compensate scan motion, then check the requested stopping sweep in 2D."""
    def __init__(self, config):
        self.config = config
        self.sensor_rotation, self.sensor_position = sensor_in_base(config)
        self.footprint = np.asarray(config['footprint'], dtype=float)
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
        self.blocked_until = -math.inf
        self.observation = {}

    def add_odometry(self, stamp, position, rotation):
        if self.history and stamp <= self.history[-1][0]:
            return
        self.history.append((stamp, np.asarray(position, dtype=float), rotation,
                             Rotation.from_matrix(rotation).as_quat()))
        self._process_pending()

    def add_cloud(self, stamp, points):
        body = points @ self.sensor_rotation.T + self.sensor_position
        self.pending = (stamp, body)
        self._process_pending()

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
        # Two missing 10 Hz observations must not instantly release a person
        # from the braking sweep. The world-frame memory expires after 0.2 s;
        # it is not a persistent costmap and does not stop for distant people.
        if stamp < self.cloud_stamp:
            self.pending = None
            return
        self.recent_scans.append((stamp, world))
        while self.recent_scans and stamp-self.recent_scans[0][0] > .20+1e-6:
            self.recent_scans.popleft()
        self.points = np.concatenate([scan for _, scan in self.recent_scans], axis=0)
        self.cloud_stamp = stamp
        self.pending = None

    def _sweep_is_free(self, points, velocity, reaction, initial_velocity=None, padding=None):
        if not len(points):
            return True
        padding = self.padding + COLLISION_QUANTIZATION_MARGIN if padding is None else padding
        target = np.asarray(velocity, dtype=float)
        velocity = np.asarray(velocity if initial_velocity is None else initial_velocity, dtype=float).copy()
        if not np.any(np.abs(velocity) > 1e-8) and not np.any(np.abs(target) > 1e-8):
            return not inside_padded_polygon(points, self.footprint, padding).any()
        dt = 0.025
        horizon = reaction + max(np.maximum(np.abs(velocity), np.abs(target)) / self.acceleration) + dt
        x = y = yaw = 0.0
        for t in np.arange(0, horizon + dt, dt):
            cosine, sine = math.cos(yaw), math.sin(yaw)
            relative = points - [x, y]
            local = relative @ np.array([[cosine, -sine], [sine, cosine]])
            if inside_padded_polygon(local, self.footprint, padding).any():
                return False
            x += (velocity[0] * cosine - velocity[1] * sine) * dt
            y += (velocity[0] * sine + velocity[1] * cosine) * dt
            yaw += velocity[2] * dt
            if t >= reaction:
                velocity = np.sign(velocity) * np.maximum(0, np.abs(velocity) - self.acceleration * dt)
            elif initial_velocity is not None:
                velocity += np.clip(target - velocity, -self.acceleration * dt, self.acceleration * dt)
        return True

    def limit(self, command, measured, ros_now, monotonic_now):
        self.observation = {}
        if self.points is None or not self.history:
            return (0.0, 0.0, 0.0), 'obstacle_geometry', 0.0
        age = ros_now - self.cloud_stamp
        if not -0.2 <= age <= self.config['sensor_timeout']:
            return (0.0, 0.0, 0.0), 'obstacle_geometry_stale', 0.0
        _, position, rotation, _ = self.history[-1]
        points = ((self.points - position) @ rotation)[:, :2]
        # Include the unseen interval since this scan in the reaction budget.
        reaction = self.reaction_time + max(0.0, age)
        measured = tuple(measured or (0.0, 0.0, 0.0))
        bounds = np.array([self.config['max_forward_speed'], self.config['max_lateral_speed'],
                           self.config['max_yaw_speed']]) * 3 + 0.2
        if not np.isfinite(measured).all() or np.any(np.abs(measured) > bounds):
            return (0.0, 0.0, 0.0), 'measured_velocity_invalid', 0.0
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

        def sweep_is_free(velocity, initial_velocity=None):
            if self._sweep_is_free(points, velocity, reaction, initial_velocity):
                return True
            # Voxel centres + their displacement margin prove a sweep FREE,
            # but cannot prove collision: the conservative shell can overlap
            # even when every original return is beyond the configured 6 cm.
            # Recheck those original nearby points with the SAME configured
            # padding. Never discard a real return or bypass a true overlap.
            self.observation['exact_recheck'] = True
            return self._sweep_is_free(exact_points, velocity, reaction, initial_velocity,
                                       padding=self.padding)

        if not sweep_is_free(measured):
            self.blocked_until = monotonic_now + self.release_time
            return (0.0, 0.0, 0.0), 'collision_stopping_distance', 0.0
        for scale in (1.0, 0.75, 0.5, 0.25):
            candidate = tuple(v * scale for v in command)
            if (sweep_is_free(candidate) and
                    sweep_is_free(candidate, initial_velocity=measured)):
                if monotonic_now < self.blocked_until:
                    return (0.0, 0.0, 0.0), 'collision_release_wait', 0.0
                return candidate, None, scale
        self.blocked_until = monotonic_now + self.release_time
        return (0.0, 0.0, 0.0), 'collision_stopping_distance', 0.0
