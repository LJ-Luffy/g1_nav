"""Smooth joint-space motions shared by the simulator and Arm SDK."""
from dataclasses import dataclass, replace
import math
from typing import Callable

import numpy as np
from scipy.interpolate import BPoly, CubicSpline
from scipy.spatial.transform import Rotation, Slerp
import yaml

from g1_nav.arms.workstation import WORKSTATION_DEFAULTS, WORKSTATION_DEMOS
from g1_nav.paths import CONFIG


DEMOS = {'single_reach': '单臂前伸', 'dual_reach': '双臂前伸', 'wrist_sweep': '腕部横移',
         'tube_transfer': '试管取放演练', 'dual_grasp': '双臂夹抱取放',
         'hand_over': '双手交接', 'pipette': '移液点样'}
PHASES = {
    'planning': '正在准备动作轨迹',
    'takeover': '接管双臂和腰部', 'reach': '前伸', 'sweep': '腕部横移', 'hold': '保持',
    'approach': '移到取管位上方', 'align': '下探对准', 'grasp': '模拟取管',
    'transfer': '提起并移到放置位', 'place': '模拟放管', 'withdraw': '抬手离台',
    'open_arms': '张开双臂', 'box_ready': '双手预备', 'box_approach': '伸向箱体两侧',
    'box_lower': '降到取放高度', 'box_close': '双手合拢', 'box_grasp': '夹抱保持',
    'box_lift': '双手抬升', 'box_carry': '搬到放置位', 'box_place': '落位保持', 'box_open': '双手松开',
    'offer_prepare': '双手预备', 'offer': '右手送出', 'receive': '左手接近',
    'handoff': '双手交接', 'clear_right': '右手撤开', 'carry_left': '左手移出',
    'sample_ready': '托盘和点样预备', 'sample_align': '移到采样点上方', 'sample_down': '下探',
    'sample_pause': '点样停留', 'sample_up': '垂直抬起', 'backoff': '退出桌沿',
    'return': '收臂', 'return_hold': '收臂到位', 'release': '交还控制权', 'finished': '结束',
}
TUBE_WORK_PHASES = ('align', 'grasp', 'transfer', 'place', 'withdraw')
GRIP_OFFSET = np.array([.075, 0., 0.])
WAIST_DEFAULTS = dict(kp=[120, 120, 120], kd=[3., 3., 3.], gravity_scale=1.)
TUBE_DEFAULTS = dict(pick_xyz=[.390, -.285, .09], place_xyz=[.390, -.135, .09], lift_m=.09,
                     approach_m=.21, palm_roll_deg=-45., pause_seconds=.4, transfer_seconds=3.,
                     max_joint_speed=.98, max_joint_acceleration=1.9)


def load_config():
    config = yaml.safe_load((CONFIG / 'arms.yaml').read_text())
    config.setdefault('release_hold_seconds', .25)
    config.setdefault('release_seconds', 2.)
    for key in ('kp', 'kd', 'reach_right_deg'):
        values = np.asarray(config[key], dtype=float)
        if values.shape != (7,) or not np.all(np.isfinite(values)):
            raise ValueError(f'arms.yaml 的 {key} 需要 7 个关节参数')
    if min(*config['kp'], *config['kd']) <= 0:
        raise ValueError('工位动作增益必须为正')
    for key in ('blend_seconds', 'release_seconds', 'move_seconds', 'hold_seconds',
                'max_joint_speed', 'max_joint_acceleration', 'sweep_m'):
        if not math.isfinite(config[key]) or config[key] <= 0:
            raise ValueError(f'arms.yaml 的 {key} 必须为正数')
    if not math.isfinite(config['release_hold_seconds']) or config['release_hold_seconds'] < 0.:
        raise ValueError('release_hold_seconds 需要非负的秒数')
    if not 0 <= config['gravity_scale'] <= 1:
        raise ValueError('gravity_scale 应在 0 到 1 之间')
    waist = {**WAIST_DEFAULTS, **config.get('waist', {})}
    config['waist'] = waist
    for key in ('kp', 'kd'):
        values = np.asarray(waist[key], dtype=float)
        if values.shape != (3,) or not np.all(np.isfinite(values)) or np.any(values <= 0):
            raise ValueError(f'waist.{key} 需要 3 个正增益')
    if not 0 <= waist['gravity_scale'] <= 1:
        raise ValueError('waist.gravity_scale 应在 0 到 1 之间')
    tube = {**TUBE_DEFAULTS, **config.get('tube_transfer', {})}
    config['tube_transfer'] = tube
    for key in ('pick_xyz', 'place_xyz'):
        values = np.asarray(tube[key], dtype=float)
        if values.shape != (3,) or not np.all(np.isfinite(values)):
            raise ValueError(f'tube_transfer.{key} 需要 X、Y、Z 三个坐标')
    for key in ('lift_m', 'approach_m', 'pause_seconds', 'transfer_seconds', 'max_joint_speed', 'max_joint_acceleration'):
        if not math.isfinite(tube[key]) or tube[key] <= 0:
            raise ValueError(f'tube_transfer.{key} 必须为正数')
    if not math.isfinite(tube['palm_roll_deg']):
        raise ValueError('tube_transfer.palm_roll_deg 需要有效角度')
    for name, defaults in WORKSTATION_DEFAULTS.items():
        settings = {**defaults, **config.get(name, {})}
        for key, default in defaults.items():
            value = np.asarray(settings[key], dtype=float)
            shape_ok = (value.ndim == 2 and value.shape[1] == 3 and len(value) > 0
                        if key == 'points_xyz' else value.shape == np.shape(default))
            if not shape_ok or not np.all(np.isfinite(value)) or (value.ndim == 0 and value <= 0.):
                raise ValueError(f'arms.yaml 的 {name}.{key} 参数无效')
            settings[key] = value.tolist()
        config[name] = settings
    return config


@dataclass(frozen=True)
class ArmSample:
    q: np.ndarray
    dq: np.ndarray
    pelvis_rotation: np.ndarray
    xy: np.ndarray
    velocity: np.ndarray
    feet: np.ndarray | None = None
    contacts: np.ndarray | None = None


@dataclass(frozen=True)
class ArmCommand:
    """Waist and arm targets in G1 motor order 12–28."""
    q: np.ndarray
    dq: np.ndarray
    tau: np.ndarray
    kp: np.ndarray
    kd: np.ndarray
    weight: float


def smoothstep(r):
    r = min(1., max(0., r))
    return r**3 * (10. + r * (-15. + 6. * r)), 30. * r**2 * (1. - r)**2


def grip_point(model, angles, side=1):
    palm, rotation = model.wrist(side, angles)
    return palm + rotation @ GRIP_OFFSET


def level_frame(torso_rotation):
    up = torso_rotation[2]
    forward = np.array([1., 0., 0.]) - up[0] * up
    forward /= np.linalg.norm(forward)
    return np.column_stack([forward, np.cross(up, forward), up])


@dataclass(frozen=True)
class CurveSection:
    curve: Callable
    start: float
    end: float

    def __call__(self, progress, derivative=0):
        delta = self.end - self.start
        return self.curve(self.start + delta * np.asarray(progress), derivative) * delta**derivative


@dataclass(frozen=True)
class Segment:
    time: float
    duration: float
    phase: str
    start: np.ndarray
    end: np.ndarray
    w0: float
    w1: float
    curve: Callable | None = None
    timed: bool = False

    def progress(self, elapsed):
        if self.timed:
            return min(1., max(0., (elapsed - self.time) / self.duration)), 1.
        return smoothstep((elapsed - self.time) / self.duration)


@dataclass(frozen=True)
class TimedCurve:
    """An original segment expressed in normalized time, including derivatives."""
    segment: Segment

    def __call__(self, t, derivative=0):
        t = np.asarray(t)
        s = t**3 * (10. + t * (-15. + 6. * t))
        ds = 30. * t**2 * (1. - t)**2
        dds = 60. * t * (1. - t) * (1. - 2. * t)
        segment = self.segment
        if segment.curve is None:
            delta = segment.end - segment.start
            if derivative == 0:
                return segment.start + s[..., None] * delta
            return (ds if derivative == 1 else dds)[..., None] * delta
        if derivative == 0:
            return segment.curve(s)
        if derivative == 1:
            return segment.curve(s, 1) * ds[..., None]
        return segment.curve(s, 2) * ds[..., None]**2 + segment.curve(s, 1) * dds[..., None]


@dataclass(frozen=True)
class JoinedCurve:
    original: TimedCurve
    bridges: tuple

    def __call__(self, progress, derivative=0):
        segment = self.original.segment
        time = segment.time + np.asarray(progress) * segment.duration
        result = self.original(progress, derivative)
        for bridge in self.bridges:
            inside = (time >= bridge.x[0]) & (time <= bridge.x[-1])
            result = np.where(inside[..., None], bridge(time, derivative) * segment.duration**derivative, result)
        return result


class Trajectory:
    def __init__(self, model, config, name, home, torso_rotation=None):
        self.config = config
        self.name = name
        limits = config['tube_transfer'] if name == 'tube_transfer' else config
        self.speed = limits['max_joint_speed']
        self.acceleration = limits['max_joint_acceleration']
        self.home = np.asarray(home).copy()
        self.segments = []
        self.duration = 0.
        self.add('takeover', self.home, self.home, config['blend_seconds'], 0., 1.)
        torso_rotation = np.eye(3) if torso_rotation is None else torso_rotation
        if name == 'tube_transfer':
            self.tube_transfer(model, torso_rotation)
            self.join_moves(model)
            return
        if name in WORKSTATION_DEMOS:
            WORKSTATION_DEMOS[name](self, model, level_frame(torso_rotation))
            self.join_moves(model)
            return
        right = np.deg2rad(config['reach_right_deg'])
        left = right * [1, -1, -1, 1, -1, 1, -1]
        target = np.r_[left if name == 'dual_reach' else self.home[:7], right]
        if np.any(target < model.lower) or np.any(target > model.upper):
            raise ValueError('工位动作角度超出 G1 关节范围')
        self.move('reach', self.home, target)
        if name == 'wrist_sweep':
            p, rotation = model.wrist(1, right)
            offset = model.ik(1, p + [0., -config['sweep_m'], 0.], rotation, right)
            sweep = np.r_[target[:7], offset]
            self.move('sweep', target, sweep, .4)
            target = sweep
        self.add('hold', target, target, config['hold_seconds'])
        self.return_home(target, 1.)
        self.join_moves(model)

    def join_moves(self, model):
        """Blend moving joins in time; keep the grasp/place pauses and handoff."""
        originals = [TimedCurve(segment) for segment in self.segments]
        bridges = [[] for _ in self.segments]
        for i, (left, right) in enumerate(zip(self.segments, self.segments[1:])):
            if (np.array_equal(left.start, left.end) or np.array_equal(right.start, right.end)
                    or left.w0 != left.w1 or right.w0 != right.w1 or left.w1 != right.w0):
                continue
            # Windows cannot overlap. Match position, velocity and acceleration
            # at both ends. A joint already holding a pose stays still there.
            held = (left.start == left.end) | (right.start == right.end)
            bridge = self.blend_join(model, originals[i], originals[i + 1], held)
            if bridge is not None:
                bridges[i].append(bridge)
                bridges[i + 1].append(bridge)
        for i, segment in enumerate(self.segments):
            if bridges[i]:
                curve = JoinedCurve(originals[i], tuple(bridges[i]))
                self.segments[i] = replace(segment, start=curve(0.), end=curve(1.), curve=curve, timed=True)

    def blend_join(self, model, incoming, outgoing, held):
        left, right = incoming.segment, outgoing.segment
        window = min(.9, .4 * left.duration, .4 * right.duration)
        for _ in range(6):
            start, end = right.time - window, right.time + window
            u, v = 1. - window / left.duration, window / right.duration
            before = [incoming(u, d) / left.duration**d for d in range(3)]
            after = [outgoing(v, d) / right.duration**d for d in range(3)]
            speed = np.where(held, 0., .5 * (after[0] - before[0]) / window)
            acceleration = np.where(held, 0., (after[0] + before[0] - 2. * left.end) / window**2)
            times = np.linspace(start, end, 65)
            # Carry more speed through the join when the two paths allow it.
            # A tight corner can use the same window with a gentler turn.
            for rate, curvature in ((1.6, 1.), (1., 0.)):
                middle = [left.end, rate * speed, curvature * acceleration]
                bridge = BPoly.from_derivatives([start, right.time, end], [before, middle, after])
                positions = bridge(times)
                if (np.any(positions < model.lower) or np.any(positions > model.upper)
                        or np.max(np.abs(bridge(times, 1))) > self.speed
                        or np.max(np.abs(bridge(times, 2))) > self.acceleration):
                    continue
                error = 0.
                for time, q in zip(times[::4], positions[::4]):
                    original = incoming if time <= right.time else outgoing
                    segment = original.segment
                    reference = original((time - segment.time) / segment.duration)
                    for side in range(2):
                        group = slice(7 * side, 7 * (side + 1))
                        delta = grip_point(model, q[group], side) - grip_point(model, reference[group], side)
                        error = max(error, np.linalg.norm(delta))
                    if error > .008:
                        break
                if error <= .008:
                    return bridge
            window *= .7
        return None

    def add(self, phase, start, end, duration, w0=1., w1=1., curve=None):
        self.segments.append(Segment(self.duration, duration, phase, start, end, w0, w1, curve))
        self.duration += duration

    def move(self, phase, start, end, proportion=1., weight=1.):
        delta = float(np.max(np.abs(end - start)))
        duration = max(self.config['move_seconds'] * proportion,
                       1.875 * delta / self.speed,
                       math.sqrt(5.774 * delta / self.acceleration))
        self.add(phase, start, end, duration, weight, weight)

    def curved_move(self, phase, curve, minimum, weight=1.):
        t = np.linspace(0., 1., 257)
        progress, speed = np.asarray([smoothstep(s) for s in t]).T
        acceleration = 60. * t * (1. - t) * (1. - 2. * t)
        q_prime = curve(progress, 1)
        qd = q_prime * speed[:, None]
        qdd = curve(progress, 2) * speed[:, None]**2 + q_prime * acceleration[:, None]
        duration = max(minimum, 1.002 * np.max(np.abs(qd)) / self.speed,
                       math.sqrt(1.002 * np.max(np.abs(qdd)) / self.acceleration))
        self.add(phase, curve(0.), curve(1.), duration, weight, weight, curve)
        return self.segments[-1].end

    def joint_curve(self, model, knots, joints):
        curve = CubicSpline(knots, joints, axis=0)
        extrema = curve(np.linspace(0., 1., 101))
        if np.any(extrema < model.lower) or np.any(extrema > model.upper):
            raise ValueError('工位动作轨迹超出 G1 关节范围')
        return curve

    def connect_grip(self, model, start, end, sides=(1,), samples=21):
        knots = np.linspace(0., 1., samples)
        joints = start + knots[:, None] * (end - start)
        joints[-1] = end
        for side in sides:
            group = slice(7 * side, 7 * (side + 1))
            p0, p1 = (grip_point(model, q[group], side) for q in (start, end))
            rotations = Rotation.from_matrix([model.wrist(side, q[group])[1] for q in (start, end)])
            orient = Slerp([0., 1.], rotations)
            for i, s in enumerate(knots[1:-1], 1):
                rotation = orient(s).as_matrix()
                wrist = p0 + s * (p1 - p0) - rotation @ GRIP_OFFSET
                posture = (start + s * (end - start))[group]
                joints[i, group] = model.ik(side, wrist, rotation, joints[i - 1, group], posture=posture)
        return self.joint_curve(model, knots, joints)

    def grip_move(self, model, phase, level, poses, seconds, *, joint_space=False):
        start = self.segments[-1].end
        end = start.copy()
        sides = []
        for side, pose in enumerate(poses):
            if pose is None:
                continue
            point, orientation = pose
            rotation = level @ orientation
            wrist = level @ point - rotation @ GRIP_OFFSET
            group = slice(7 * side, 7 * (side + 1))
            end[group] = model.ik(side, wrist, rotation, start[group])
            sides.append(side)
        if joint_space:
            self.move(phase, start, end, seconds / self.config['move_seconds'])
        else:
            self.curved_move(phase, self.connect_grip(model, start, end, sides, samples=9), seconds)

    def tube_transfer(self, model, torso_rotation):
        config = self.config['tube_transfer']
        # Express a level workspace in torso coordinates at the start of the motion.
        level = level_frame(torso_rotation)
        roll = config['palm_roll_deg']
        rolled = Rotation.from_euler('x', roll, degrees=True).as_matrix()
        pick, place = np.array(config['pick_xyz']), np.array(config['place_xyz'])
        lift = np.array([0., 0., config['lift_m']])
        approach = np.array([config['approach_m'], 0., 0.])

        posture = np.deg2rad([-25., -12., 0., 45., roll, -25., 0.])
        ready_pitch = -45.

        def inverse(point, pitch, last):
            rotation = level @ Rotation.from_euler('y', pitch, degrees=True).as_matrix() @ rolled
            wrist = level @ point - rotation @ GRIP_OFFSET
            return np.r_[self.home[:7], model.ik(1, wrist, rotation, last[7:], posture=posture)]

        def curve_through(points, start, pitch0=0., pitch1=0.):
            joints = [start]
            knots = np.linspace(0., 1., len(points))
            for s, point in zip(knots[1:], points[1:]):
                pitch = pitch0 + smoothstep(s)[0] * (pitch1 - pitch0)
                joints.append(inverse(point, pitch, joints[-1]))
            return self.joint_curve(model, knots, joints)

        pick_high, place_high = pick + lift, place + lift
        ready_point = pick_high - approach
        before_table = inverse(ready_point, ready_pitch, np.r_[self.home[:7], posture])
        self.curved_move('reach', self.connect_grip(model, self.home, before_table), self.config['move_seconds'])
        ahead = curve_through(np.linspace(ready_point, pick_high, 9), before_table, pitch0=ready_pitch)
        hover = self.curved_move('approach', ahead, 1.)
        grasp = self.curved_move('align', curve_through(np.linspace(pick_high, pick, 9), hover), 1.)
        self.add('grasp', grasp, grasp, config['pause_seconds'])
        progress = np.linspace(0., 1., 17)
        arc = [pick + smoothstep(s)[0] * (place - pick) + math.sin(math.pi * s) * lift for s in progress]
        transfer = curve_through(arc, grasp)
        drop = self.curved_move('transfer', transfer, config['transfer_seconds'])
        self.add('place', drop, drop, config['pause_seconds'])
        high = self.curved_move('withdraw', curve_through(np.linspace(place, place_high, 9), drop), 1.)
        # Withdraw toward the outside of the right shoulder before the arm folds.
        back = curve_through(np.linspace(place_high, ready_point, 9), high, pitch1=ready_pitch)
        clear = self.curved_move('backoff', back, 1.)
        self.return_home(clear, 1., self.connect_grip(model, clear, self.home))

        middle = .5 * (pick + place) + lift
        self.middle_retreat = curve_through(np.linspace(middle, ready_point, 9), transfer(.5), pitch1=ready_pitch)
        self.middle_return = self.connect_grip(model, self.middle_retreat(1.), self.home)

    def return_home(self, q, weight, curve=None, *, proportion=.6):
        if curve is None:
            self.move('return', q, self.home, proportion, weight)
        else:
            self.curved_move('return', curve, self.config['move_seconds'] * proportion, weight)
        self.handoff_home(weight)

    def handoff_home(self, weight):
        hold = self.config['release_hold_seconds']
        if hold:
            self.add('return_hold', self.home, self.home, hold, weight, weight)
        self.add('release', self.home, self.home, self.config['release_seconds'], weight, 0.)

    def cancel(self, elapsed):
        q, _, weight, phase = self.sample(elapsed)
        if phase in ('place', 'withdraw', 'backoff', 'return', 'return_hold', 'release', 'finished'):
            return elapsed
        if self.name in WORKSTATION_DEMOS:
            self.reverse_to_home(elapsed, q, weight)
            return 0.
        segments = self.segments.copy()
        self.segments.clear()
        self.duration = 0.
        if phase == 'transfer':
            transfer = next(item for item in segments if item.phase == 'transfer')
            self.retreat('withdraw', transfer.curve, transfer.progress(elapsed)[0], .5, weight)
            q = self.curved_move('backoff', self.middle_retreat, 1., weight)
            self.return_home(q, weight, self.middle_return)
        elif self.name == 'tube_transfer' and phase in ('reach', 'approach', 'align', 'grasp'):
            if phase in ('align', 'grasp'):
                align = next(item for item in segments if item.phase == 'align')
                self.retreat('withdraw', align.curve, align.progress(elapsed)[0], 0., weight)
            if phase != 'reach':
                approach = next(item for item in segments if item.phase == 'approach')
                self.retreat('backoff', approach.curve, approach.progress(elapsed)[0], 0., weight)
            reach = next(item for item in segments if item.phase == 'reach')
            self.retreat('return', reach.curve, reach.progress(elapsed)[0], 0., weight)
            self.handoff_home(weight)
        else:
            self.return_home(q, weight)
        return 0.

    def reverse_to_home(self, elapsed, q, weight):
        history = [segment for segment in self.segments if segment.time <= elapsed]
        current = history.pop()
        self.segments.clear()
        self.duration = 0.
        pose = current.start
        if current.curve is not None:
            # An interrupted pipette lift continues upward before the arms retract.
            lift = current.phase == 'sample_up'
            self.retreat('return', current.curve, current.progress(elapsed)[0], 1. if lift else 0., weight)
            if lift:
                pose = current.end
        elif not np.array_equal(q, current.start):
            self.move('return', q, current.start, .2, weight)
        while history:
            # Rejoin the previous approach directly when a dip has already returned to its hover pose.
            i = next(i for i, segment in enumerate(history) if np.allclose(segment.end, pose, rtol=0., atol=1e-8))
            segment, history = history[i], history[:i]
            if segment.curve is not None:
                self.retreat('return', segment.curve, 1., 0., weight)
            elif not np.array_equal(segment.start, segment.end):
                self.move('return', segment.end, segment.start, .2, weight)
            pose = segment.start
        self.handoff_home(weight)

    def retreat(self, phase, curve, start, end, weight):
        span = end - start
        if abs(span) <= 1e-6:
            return curve(end)

        return self.curved_move(phase, CurveSection(curve, start, end), .65, weight)

    def release(self, elapsed):
        q, _, weight, _ = self.sample(elapsed)
        self.segments.clear()
        self.duration = 0.
        self.add('release', q, q, self.config['blend_seconds'], weight, 0.)

    def sample(self, elapsed):
        for segment in self.segments:
            if elapsed < segment.time + segment.duration:
                blend, derivative = segment.progress(elapsed)
                dq = derivative / segment.duration
                weight = segment.w0 + blend * (segment.w1 - segment.w0)
                if segment.curve is not None:
                    return segment.curve(blend), dq * segment.curve(blend, 1), weight, segment.phase
                travel = segment.end - segment.start
                return segment.start + blend * travel, dq * travel, weight, segment.phase
        return self.segments[-1].end, np.zeros(14), 0., 'finished'
