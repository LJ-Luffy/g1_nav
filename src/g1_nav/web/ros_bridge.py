"""Read G1 navigation data and submit goals through the existing Nav2 actions."""
import base64
from contextlib import contextmanager
from dataclasses import dataclass
import fcntl
import hashlib
import json
import math
from pathlib import Path
import threading
import time
import uuid

import numpy as np
import yaml
from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist, TwistStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry, Path as NavPath
from nav_msgs.srv import GetMap
from nav2_msgs.action import ComputePathToPose, NavigateThroughPoses, NavigateToPose
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException
from unique_identifier_msgs.msg import UUID
from visualization_msgs.msg import Marker, MarkerArray

from g1_nav.arms.motion import DEMOS
from g1_nav.arms.service import PREFIX as ARM_PREFIX, STATUS as ARM_STATUS
from g1_nav.configuration.common import rotation_from_quaternion
from g1_nav.evaluation.metrics import heading, stamp_seconds
from g1_nav.evaluation.schema import TERMINAL_REASONS
from g1_nav.paths import ROOT
from g1_nav.robot.motion_safety import pointcloud_xyz
from g1_nav.stations.stations import REQUEST, SESSION, StationStore, checked_pose


ACTIVE = {GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING}
STATES = dict(enumerate(('unknown', 'accepted', 'executing', 'canceling', 'succeeded', 'canceled', 'aborted')))
SESSION_TIMEOUT = 2.5


def json_object(message):
    try:
        data = json.loads(message.data, parse_constant=lambda _: None)
    except ValueError:
        return {}
    return data if isinstance(data, dict) else {}


def pose_values(position, orientation):
    return dict(zip(('x', 'y', 'yaw'), checked_pose([position.x, position.y, heading(orientation)])))


def velocity(twist):
    values = (twist.linear.x, twist.linear.y, twist.angular.z)
    return list(values) if all(map(math.isfinite, values)) else None


def bounded_path(message):
    if message.header.frame_id != 'map':
        return []
    points = [[item.pose.position.x, item.pose.position.y] for item in message.poses]
    if not all(math.isfinite(v) for point in points for v in point):
        return []
    return points[:-1:max(1, math.ceil(len(points) / 300))] + points[-1:]


def display_obstacles(positions):
    """Show the full observed area without spending the point budget on wall height."""
    points = positions[np.isfinite(positions).all(axis=1), :2]
    cells = np.floor(points / .08).astype(np.int64)
    _, indices = np.unique(cells, axis=0, return_index=True)
    points = points[indices]
    return points[::max(1, math.ceil(len(points) / 1200))].round(3).tolist()


def await_future(future, timeout, description):
    # The dashboard server owns the executor. HTTP workers only wait for its result.
    completed = threading.Event()
    future.add_done_callback(lambda _: completed.set())
    if not completed.wait(timeout):
        raise TimeoutError(description)
    return future.result()


@dataclass(frozen=True)
class MapGrid:
    info: dict
    cells: bytes

    @classmethod
    def read(cls, message):
        info = message.info
        if (message.header.frame_id != 'map' or not math.isfinite(info.resolution) or info.resolution <= 0
                or min(info.width, info.height) == 0 or info.width * info.height != len(message.data)):
            raise ValueError('地图网格无效')
        cells = bytes(message.data)
        values = dict(width=info.width, height=info.height, resolution=info.resolution,
                      origin=pose_values(info.origin.position, info.origin.orientation))
        revision = hashlib.sha256(json.dumps(values, sort_keys=True).encode() + cells).hexdigest()[:20]
        return cls(dict(values, revision=revision, data=base64.b64encode(cells).decode('ascii')), cells)

    def check_target(self, goal):
        origin = self.info['origin']
        x, y = goal['x'] - origin['x'], goal['y'] - origin['y']
        c, s = math.cos(origin['yaw']), math.sin(origin['yaw'])
        r = self.info['resolution']
        column, row = math.floor((c*x+s*y)/r), math.floor((-s*x+c*y)/r)
        width, height = self.info['width'], self.info['height']
        if not (0 <= column < width and 0 <= row < height):
            raise ValueError('目标在地图外')
        if self.cells[row * width + column] != 0:
            raise ValueError('请把目标选在地图中的空地')


@dataclass
class WebGoal:
    identifier: uuid.UUID
    target: dict
    session_key: tuple
    lease: object
    name: str
    stamp: float
    request_stamp_ns: int | None = None
    failure_reason: str = ''
    state: str = 'pending'
    handle: object = None
    cancel_requested: bool = False

    def close(self, state):
        self.state = state
        if self.lease is not None:
            self.lease.close()
            self.lease = None


class DashboardBridge(Node):
    """ROS callbacks run on one executor. Snapshot and commands may run on HTTP threads."""
    def __init__(self, simulation=False):
        super().__init__('g1_dashboard', parameter_overrides=[Parameter('use_sim_time', value=simulation)])
        self.simulation = simulation
        self.lock = threading.RLock()
        self.operations = threading.Lock()
        self.grid = None
        self.buffer = Buffer()
        self.static_transforms = {}
        self.samples = {}
        self.paths = []
        self.stations = []
        self.feedback = {}
        self.goal_target = None
        self.statuses = {}
        self.session_key = None
        self.parameters = None
        self.lease_path = None
        self.task = None
        self.preview_id = None
        self.ending_session = None
        self.lifecycle_future = None
        self.map_future = None
        history = QoSProfile(depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for name, callback, qos in [
            (SESSION, self.on_session, latched),
            ('/localization_status', lambda m: self.record('localization', json_object(m)), qos_profile_sensor_data),
            ('/g1_navigation/recovery_status', self.on_recovery, latched),
            ('/g1_cmd_status', lambda m: self.record('command', json_object(m)), qos_profile_sensor_data),
            (ARM_STATUS, lambda m: self.record('arms', json_object(m)), latched),
        ]:
            self.create_subscription(String, name, callback, qos)
        self.create_subscription(MarkerArray, '/g1_navigation/stations', self.on_stations, latched)
        self.create_subscription(PoseStamped, '/g1_navigation/target_pose', self.on_target, latched)
        self.create_subscription(TFMessage, '/tf', lambda msg: self.on_tf(msg, False), qos_profile_sensor_data)
        self.create_subscription(TFMessage, '/tf_static', lambda msg: self.on_tf(msg, True), history)
        self.create_subscription(NavPath, '/plan', self.on_path, 1)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Twist, '/cmd_vel_nav', lambda m: self.record('controller', velocity(m)), 1)
        self.create_subscription(Twist, '/cmd_vel', lambda m: self.record('request', velocity(m)), 1)
        self.create_subscription(TwistStamped, '/cmd_vel_safe', lambda m: self.record('approved', velocity(m.twist)), 1)
        self.create_subscription(PointCloud2, '/livox/obstacle_marking_points', self.on_cloud,
                                 qos_profile_sensor_data)
        for name, action in [('navigate_to_pose', NavigateToPose), ('navigate_through_poses', NavigateThroughPoses)]:
            self.create_subscription(GoalStatusArray, f'/{name}/_action/status',
                                     lambda msg, name=name: self.on_status(msg, name), history)
            self.create_subscription(action.Impl.FeedbackMessage, f'/{name}/_action/feedback',
                                     self.on_feedback, qos_profile_sensor_data)
        self.requests = self.create_publisher(String, REQUEST, history)
        self.initial_pose = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        self.planner = ActionClient(self, ComputePathToPose, '/compute_path_to_pose')
        self.navigator = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.preview_cancel = self.create_client(CancelGoal, '/compute_path_to_pose/_action/cancel_goal')
        self.nav_cancel = self.create_client(CancelGoal, '/navigate_to_pose/_action/cancel_goal')
        self.through_cancel = self.create_client(CancelGoal, '/navigate_through_poses/_action/cancel_goal')
        self.lifecycle = self.create_client(GetState, '/bt_navigator/get_state')
        self.map_client = self.create_client(GetMap, '/map_server/map')
        self.arm_clients = {name: self.create_client(Trigger, ARM_PREFIX + '/run/' + name) for name in DEMOS}
        self.arm_clients['stop'] = self.create_client(Trigger, ARM_PREFIX + '/stop')
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(.5, self.poll_navigation, clock=self.wall_clock)

    def record(self, name, value):
        with self.lock:
            self.samples[name] = (value, time.monotonic())

    def fresh(self, name, timeout):
        entry = self.samples.get(name)
        return entry[0] if entry and time.monotonic() - entry[1] <= timeout else None

    def on_session(self, message):
        session = json_object(message)
        mode, map_name = session.get('mode'), session.get('map_name')
        allowed = ('simulation',) if self.simulation else ('dry_run', 'hardware')
        if mode not in allowed or not isinstance(map_name, str) or Path(map_name).name != map_name or map_name in ('', '..', '.'):
            return
        key = (session.get('id') or session.get('pid'), mode, session.get('map_sha256'))
        if not isinstance(key[2], str) or not key[2]:
            return
        with self.lock:
            if self.session_key is not None and key != self.session_key:
                if self.task and self.task.lease is not None:
                    self.task.close('interrupted')
                self.task = None
                self.ending_session = None
                self.parameters = self.lease_path = None
                self.grid = self.lifecycle_future = self.map_future = None
                self.paths = []
                self.stations = []
                self.statuses = {}
                self.feedback = {}
                self.goal_target = None
                self.samples.clear()
                self.buffer.clear()
                for transform in self.static_transforms.values():
                    self.buffer.set_transform_static(transform, self.get_name())
            self.session_key = key
            self.record('session', session)
            load = self.parameters is None and session.get('valid') is True
        if not load:
            return
        parameters = session.get('parameters')
        if not isinstance(parameters, dict):
            return
        lease_path = ROOT / 'maps' / map_name / '.station_run.lock'
        if self.simulation:
            from g1_nav.simulation.tasks import active_simulation
            try:
                state, cache = active_simulation(require_scene_map=False)
            except (OSError, ValueError, KeyError):
                return
            if state['map_name'] != map_name:
                return
            lease_path = cache / 'control.lock'
        with self.lock:
            self.parameters = dict(parameters, mode=mode, map_name=map_name)
            self.lease_path = lease_path

    def on_stations(self, message):
        stations = []
        for item in message.markers:
            if item.ns == 'station_names' and item.action == Marker.ADD and item.header.frame_id == 'map':
                try:
                    stations.append(dict(name=item.text, **pose_values(item.pose.position, item.pose.orientation)))
                except ValueError:
                    continue
        with self.lock:
            self.stations = stations

    def on_target(self, message):
        if message.header.frame_id == 'map':
            try:
                target = pose_values(message.pose.position, message.pose.orientation)
            except ValueError:
                return
            with self.lock:
                self.goal_target = target, stamp_seconds(message.header.stamp)

    def on_tf(self, message, static):
        for item in message.transforms:
            pair = (item.header.frame_id, item.child_frame_id)
            if pair in (
                    ('map', 'odom'), ('odom', 'base_footprint'), ('base_footprint', 'base_link')):
                if static:
                    self.static_transforms[pair] = item
                    self.buffer.set_transform_static(item, self.get_name())
                else:
                    self.buffer.set_transform(item, self.get_name())

    def on_odom(self, message):
        if message.header.frame_id != 'odom' or message.child_frame_id not in ('base_link', 'base_footprint'):
            return
        values = velocity(message.twist.twist)
        if values is not None:
            self.record('odom', dict(zip(('vx', 'vy', 'wz'), values)))

    def on_cloud(self, message):
        with self.lock:
            if self.fresh('obstacles', .19) is not None:
                return
        try:
            transform = self.buffer.lookup_transform('map', message.header.frame_id, Time.from_msg(message.header.stamp))
            xyz = pointcloud_xyz(message)
            translation = transform.transform.translation
            positions = xyz @ rotation_from_quaternion(transform.transform.rotation).T
            positions += [translation.x, translation.y, translation.z]
            result = display_obstacles(positions)
        except (TransformException, ValueError):
            return
        self.record('obstacles', result)

    def on_path(self, message):
        points = bounded_path(message)
        with self.lock:
            if self.preview_id is None and self.navigation_busy():
                self.paths = points

    def on_recovery(self, message):
        status = json_object(message)
        with self.lock:
            self.record('recovery', status)
            task = self.task
            reason = TERMINAL_REASONS.get(status.get('state'))
            stamp = status.get('goal_stamp_ns')
            if task and stamp is not None and stamp == task.request_stamp_ns and reason:
                task.failure_reason = status.get('reason') or reason

    def on_status(self, message, name):
        statuses = {bytes(item.goal_info.goal_id.uuid).hex(): (item.status, stamp_seconds(item.goal_info.stamp))
                    for item in message.status_list}
        with self.lock:
            self.statuses[name] = statuses
            live = {key for statuses in self.statuses.values() for key in statuses}
            self.feedback = {key: value for key, value in self.feedback.items() if key in live}
            task = self.task
            if task and task.lease is not None and name == 'navigate_to_pose':
                observed = statuses.get(task.identifier.hex)
                if observed and observed[0] in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED):
                    task.close(STATES[observed[0]])

    def on_feedback(self, message):
        data = message.feedback
        key = bytes(message.goal_id.uuid).hex()
        feedback = dict(distance_remaining=data.distance_remaining if math.isfinite(data.distance_remaining) else None,
                        eta_s=stamp_seconds(data.estimated_time_remaining), recoveries=data.number_of_recoveries)
        with self.lock:
            self.feedback[key] = feedback

    def robot_pose(self, localization):
        timeout = self.parameters['sensor_timeout'] if self.parameters else .4
        if not (localization.get('healthy') is True or localization.get('state') == 'matched'):
            return None
        if self.fresh('odom', timeout) is None:
            return None
        try:
            transform = self.buffer.lookup_transform('map', 'base_footprint', Time())
            age = self.get_clock().now().nanoseconds*1e-9 - stamp_seconds(transform.header.stamp)
            if -.2 <= age <= timeout:
                return pose_values(transform.transform.translation, transform.transform.rotation)
        except (TransformException, ValueError):
            pass
        return None

    def navigation_busy(self):
        return bool((self.task and self.task.lease is not None) or
                    any(status in ACTIVE for records in self.statuses.values() for status, _ in records.values()))

    def goal_snapshot(self):
        owned = self.task
        choices = [(status in ACTIVE, stamp, key, status) for records in self.statuses.values()
                   for key, (status, stamp) in records.items() if owned is None or key != owned.identifier.hex]
        external = max(choices, default=None)
        observed = self.statuses.get('navigate_to_pose', {}).get(owned.identifier.hex) if owned else None
        owned_stamp = (observed[1] if observed else owned.stamp) if owned else None
        if owned and (owned.lease is not None or external is None or (not external[0] and external[1] <= owned_stamp)):
            key = owned.identifier.hex
            state = STATES.get(observed[0], owned.state) if observed and owned.lease is not None else owned.state
            info = dict(id=key, source='web', state=state, target=owned.target, name=owned.name,
                        can_cancel=owned.lease is not None)
            if state == 'aborted' and owned.failure_reason:
                info['failure_reason'] = owned.failure_reason
        elif external:
            _, stamp, key, state = external
            target = (self.goal_target[0] if self.goal_target and -.3 <= stamp - self.goal_target[1] <= 3.
                      else None)
            info = dict(id=key, source='external', state=STATES.get(state, 'unknown'), target=target, can_cancel=False)
        else:
            return None
        data = dict(info, **self.feedback.get(key, {}))
        if info['state'] == 'succeeded':
            data.update(distance_remaining=0., eta_s=0.)
        elif info['state'] not in ('pending', 'accepted', 'executing', 'canceling'):
            data.update(distance_remaining=None, eta_s=None)
        return data

    def snapshot(self):
        with self.lock:
            session = self.fresh('session', SESSION_TIMEOUT)
            timeout = self.parameters['sensor_timeout'] if self.parameters else .4
            loc_timeout = self.parameters['localization_timeout'] if self.parameters else 2.5
            localization = self.fresh('localization', loc_timeout) or {}
            command = self.fresh('command', 1.) or {}
            pose = self.robot_pose(localization) if session else None
            # Idle naturally reports missing motion commands. The hardware FSM is active independently of a goal.
            unavailable = {'fsm_changed', 'fsm_unavailable', 'sdk_error'}.intersection(command.get('blocked', ()))
            ready = bool(session and session.get('valid') is True and self.grid and self.parameters and pose
                         and command and not unavailable and self.fresh('active', 1.5)
                         and self.planner.server_is_ready() and self.navigator.server_is_ready()
                         and (self.ending_session is None or session.get('id') != self.ending_session))
            arms = self.fresh('arms', 2.) or {}
            if not session or arms.get('session_id') != session.get('id'):
                arms = {}
            if not arms and session and session.get('mode') in ('hardware', 'dry_run'):
                from g1_nav.arms.runtime import snapshot as arm_snapshot
                arms = arm_snapshot(session['id'])
            idle = not self.navigation_busy() and self.preview_id is None
            revision = self.grid.info['revision'] if self.grid else None
            return dict(session=session, map_revision=revision, ready=ready, can_start=ready and idle,
                        can_preview=ready and idle,
                        can_localize=bool(session and session.get('valid') and self.grid and idle
                                          and self.ending_session != session.get('id')),
                        pose=pose, stations=self.stations if session else [],
                        path=self.paths if session else [], obstacles=self.fresh('obstacles', timeout) or [],
                        goal=self.goal_snapshot(), localization=localization,
                        recovery=self.fresh('recovery', 3.) or {}, command=command, arms=arms,
                        odom=self.fresh('odom', timeout), parameters=self.parameters if session else None,
                        velocities={name: self.fresh(name, timeout) for name in ('controller', 'request', 'approved')})

    def map_data(self):
        with self.lock:
            return self.grid.info if self.grid else None

    def localize(self, data):
        with self.operation(), self.lock:
            state = self.snapshot()
            if not state['can_localize']:
                raise RuntimeError('等待当前地图就绪和导航任务结束，再设置位置')
            if (data.get('session_id') != state['session'].get('id') or
                    data.get('map_revision') != state['map_revision']):
                raise ValueError('导航地图已变化，请重新选择当前位置')
            pose = checked_pose([data.get(key) for key in ('x', 'y', 'yaw')])
            self.grid.check_target(dict(zip(('x', 'y', 'yaw'), pose)))
            message = PoseWithCovarianceStamped()
            message.header.frame_id = 'map'
            message.header.stamp = self.get_clock().now().to_msg()
            message.pose.pose.position.x, message.pose.pose.position.y = pose[:2]
            message.pose.pose.orientation.z = math.sin(pose[2] / 2)
            message.pose.pose.orientation.w = math.cos(pose[2] / 2)
            message.pose.covariance[0] = message.pose.covariance[7] = .25
            message.pose.covariance[35] = math.radians(15) ** 2
            self.initial_pose.publish(message)
            self.samples.pop('localization', None)
            return {'accepted': True}

    def edit_station(self, action, data):
        name = data.get('name')
        with self.lock:
            session = self.fresh('session', SESSION_TIMEOUT)
            if not session or session.get('valid') is not True or self.grid is None:
                raise RuntimeError('等待当前导航地图')
            if (data.get('session_id') != session.get('id') or data.get('map_sha256') != session['map_sha256'] or
                    data.get('map_revision') != self.grid.info['revision']):
                raise RuntimeError('地图或导航会话已变化，请重新选点')
            session_key = self.session_key
            if action == 'save':
                source = data.get('source')
                replace = data.get('replace', False)
                if type(replace) is not bool or source not in ('target', 'current'):
                    raise ValueError('请选择保存选点或当前位置')
                pose = data
                if source == 'current':
                    timeout = self.parameters['localization_timeout'] if self.parameters else 2.5
                    pose = self.robot_pose(self.fresh('localization', timeout) or {})
                    if pose is None:
                        raise RuntimeError('等待定位后再保存当前位置')
                keys = ('x', 'y', 'yaw')
                values = [pose.get(key) for key in keys]
                if not all(type(value) in (int, float) for value in values):
                    raise ValueError('标注点须填写位置和朝向')
                pose = checked_pose(values)

        map_name = session['map_name']
        try:
            map_yaml = None
            if self.simulation:
                from g1_nav.simulation.tasks import active_simulation
                state, cache = active_simulation(require_scene_map=False)
                if state['map_name'] != map_name:
                    raise RuntimeError('仿真地图已变化，请重新选点')
                map_yaml = cache / 'maps' / map_name / 'map.yaml'
            store = StationStore.for_map(map_name, map_yaml)
            if store.identity != session['map_sha256']:
                raise RuntimeError('地图文件已变化，请重新选点')
            if action == 'save':
                points = store.save(name, pose, replace=replace, source='web_' + source)
            else:
                points = store.remove(name)
        except (OSError, yaml.YAMLError) as error:
            raise RuntimeError(f'标注点文件读写失败（{error}）') from error
        stations = [dict(name=label, **dict(zip(('x', 'y', 'yaw'), checked_pose(value['pose']))))
                    for label, value in points.items()]
        with self.lock:
            if self.session_key == session_key:
                self.stations = stations
        return {'stations': stations}

    def poll_navigation(self):
        with self.lock:
            session = self.fresh('session', SESSION_TIMEOUT)
            task = self.task
            if task and task.lease is not None and (not session or session.get('valid') is not True or task.session_key != self.session_key):
                self.cancel_later(task)
                task.close('interrupted')
            if not session:
                return
            key = self.session_key
            # Pull once from the active MapServer after observing this session ID.
            # A latched map from the previous launch cannot make a new session ready.
            if (session.get('valid') is True and self.grid is None and self.map_client.service_is_ready()
                    and (self.map_future is None or self.map_future.done())):
                self.map_future = self.map_client.call_async(GetMap.Request())
                self.map_future.add_done_callback(lambda done: self.load_map(done, key))
            if not self.lifecycle.service_is_ready():
                return
            if self.lifecycle_future and not self.lifecycle_future.done():
                return
        future = self.lifecycle.call_async(GetState.Request())
        self.lifecycle_future = future

        def on_state(done):
            with self.lock:
                if key == self.session_key and not done.exception():
                    self.record('active', done.result().current_state.id == State.PRIMARY_STATE_ACTIVE)

        future.add_done_callback(on_state)

    def load_map(self, done, key):
        try:
            grid = MapGrid.read(done.result().map)
        except (ValueError, RuntimeError):
            return
        with self.lock:
            if key == self.session_key:
                self.grid = grid

    def acquire_goal(self, goal):
        # The task runner and web share the same lease. RViz and other ROS clients have visible Action status.
        values = [goal.get(key) for key in ('x', 'y', 'yaw')] if isinstance(goal, dict) else []
        if len(values) != 3 or not all(type(value) in (int, float) for value in values):
            raise ValueError('目标须填写 x、y、朝向')
        target = dict(zip(('x', 'y', 'yaw'), checked_pose(values)))
        with self.lock:
            state = self.snapshot()
            if not state['ready']:
                raise RuntimeError('等待导航激活、地图、定位及速度出口就绪')
            if not state['can_start']:
                raise RuntimeError('已有导航目标或路线预览正在执行')
            session = state['session']
            if (goal.get('map_revision', state['map_revision']) != state['map_revision'] or
                    goal.get('map_sha256', session['map_sha256']) != session['map_sha256']):
                raise ValueError('地图已变化，请重新选定目标')
            self.grid.check_target(target)
            lease = self.lease_path.open('a')
            try:
                fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                lease.close()
                raise RuntimeError('已有标定点任务正在执行') from None
            message = PoseStamped()
            message.header.frame_id = 'map'
            message.header.stamp = self.get_clock().now().to_msg()
            message.pose.position.x, message.pose.position.y = target['x'], target['y']
            message.pose.orientation.z = math.sin(target['yaw'] / 2.)
            message.pose.orientation.w = math.cos(target['yaw'] / 2.)
            return target, message, session, self.session_key, lease

    @staticmethod
    def cancel_request(client, identifier):
        message = CancelGoal.Request()
        message.goal_info.goal_id.uuid = list(identifier.bytes)
        return client.call_async(message)

    def cancel_later(self, task):
        task.cancel_requested = True
        if self.nav_cancel.service_is_ready():
            self.cancel_request(self.nav_cancel, task.identifier)

    @contextmanager
    def operation(self):
        if not self.operations.acquire(blocking=False):
            raise RuntimeError('导航操作正在处理，请稍候')
        try:
            yield
        finally:
            self.operations.release()

    def preview(self, goal):
        with self.operation():
            if not self.planner.server_is_ready():
                raise RuntimeError('Nav2 规划器尚未就绪')
            _, pose, _, _, lease = self.acquire_goal(goal)
            identifier = uuid.uuid4()
            with self.lock:
                self.preview_id = identifier.hex
            try:
                self.requests.publish(String(data=json.dumps(dict(kind='preview', goal_id=identifier.hex))))
                request = ComputePathToPose.Goal(goal=pose, planner_id='GridBased')
                accepted = self.planner.send_goal_async(request, goal_uuid=UUID(uuid=list(identifier.bytes)))
                handle = await_future(accepted, 4., '规划器未确认预览请求')
                if not handle.accepted:
                    raise RuntimeError('规划器未接受预览请求')
                result = await_future(handle.get_result_async(), 8., '路线预览超时')
                path = bounded_path(result.result.path) if result.status == GoalStatus.STATUS_SUCCEEDED else []
                if not path:
                    raise RuntimeError('本次预览未找到路线；可调整目标位置或朝向后重新预览')
                original = result.result.path.poses
                distance = sum(math.hypot(b.pose.position.x-a.pose.position.x, b.pose.position.y-a.pose.position.y)
                               for a, b in zip(original, original[1:]))
                return dict(path=path, distance=distance)
            except TimeoutError as error:
                if self.preview_cancel.service_is_ready():
                    self.cancel_request(self.preview_cancel, identifier)
                raise RuntimeError(str(error)) from error
            finally:
                with self.lock:
                    self.preview_id = None
                    lease.close()

    def start(self, goal):
        with self.operation():
            if not self.navigator.server_is_ready():
                raise RuntimeError('Nav2 任务入口尚未就绪')
            target, pose, session, key, lease = self.acquire_goal(goal)
            identifier = uuid.uuid4()
            name = str(goal.get('name') or '地图目标')[:40]
            stamp = stamp_seconds(pose.header.stamp)
            record = dict(goal_id=identifier.hex, name=name, pose=list(target.values()), source='web',
                          map_sha256=session['map_sha256'], frame_id='map', stamp=stamp)
            stamp_ns = pose.header.stamp.sec * 1_000_000_000 + pose.header.stamp.nanosec
            task = WebGoal(identifier, target, key, lease, name, stamp, request_stamp_ns=stamp_ns)
            with self.lock:
                self.task = task
                self.paths = []
            try:
                self.requests.publish(String(data=json.dumps(record, ensure_ascii=False)))
                request = NavigateToPose.Goal(pose=pose)
                future = self.navigator.send_goal_async(request, goal_uuid=UUID(uuid=list(identifier.bytes)))
            except Exception:
                with self.lock:
                    task.close('rejected')
                raise

            def on_result(done):
                with self.lock:
                    if task.lease is not None:
                        task.close('interrupted' if done.exception() else STATES.get(done.result().status, 'unknown'))

            def on_accepted(done):
                with self.lock:
                    if done.exception() or not done.result().accepted:
                        if task.lease is not None:
                            task.close('rejected')
                        return
                    task.handle = done.result()
                    if task.cancel_requested:
                        task.handle.cancel_goal_async()
                    elif task.lease is not None:
                        task.state = 'accepted'
                        self.requests.publish(String(data=json.dumps(record, ensure_ascii=False)))
                    task.handle.get_result_async().add_done_callback(on_result)

            future.add_done_callback(on_accepted)
            try:
                handle = await_future(future, 5., '未收到 Nav2 目标确认，已请求取消该目标')
            except TimeoutError as error:
                with self.lock:
                    self.cancel_later(task)
                    task.state = 'canceling'
                raise RuntimeError(str(error)) from error
            if not handle.accepted:
                raise RuntimeError('Nav2 拒绝了本次目标')
            with self.lock:
                return self.goal_snapshot()

    def cancel(self, goal_id=None):
        with self.operation():
            with self.lock:
                task = self.task
                if not task or task.lease is None:
                    raise RuntimeError('当前没有网页提交的活动目标')
                if goal_id is not None and goal_id != task.identifier.hex:
                    raise ValueError('任务已变化，请刷新任务状态')
                if not self.nav_cancel.service_is_ready():
                    raise RuntimeError('Nav2 取消服务未就绪')
                task.cancel_requested = True
                future = self.cancel_request(self.nav_cancel, task.identifier)
            try:
                response = await_future(future, 4., 'Nav2 未确认取消')
            except TimeoutError as error:
                raise RuntimeError(str(error)) from error
            with self.lock:
                if task.lease is not None and response.return_code == CancelGoal.Response.ERROR_NONE:
                    task.state = 'canceling'
                elif task.lease is not None and response.return_code not in (
                        CancelGoal.Response.ERROR_GOAL_TERMINATED, CancelGoal.Response.ERROR_UNKNOWN_GOAL_ID):
                    raise RuntimeError('Nav2 没有接受本次取消请求')
                elif task.lease is not None and task.handle is None:
                    task.state = 'canceling'
                return self.goal_snapshot()

    def finish_goals(self, identifier):
        """End the session's goals, including goals submitted through RViz."""
        with self.lock:
            self.ending_session = identifier
            session = self.fresh('session', SESSION_TIMEOUT)
            if not session or session.get('id') != identifier:
                return False
            arms = self.fresh('arms', 2.) or {}
            if not arms and session.get('mode') in ('hardware', 'dry_run'):
                from g1_nav.arms.runtime import snapshot as arm_snapshot
                arms = arm_snapshot(identifier)
            should_stop = arms.get('session_id') == identifier and arms.get('active')
            clients = [self.nav_cancel, self.through_cancel, self.preview_cancel]
            futures = [client.call_async(CancelGoal.Request()) for client in clients if client.service_is_ready()]
        for future in futures:
            try:
                await_future(future, 2., '等待任务取消')
            except TimeoutError:
                pass  # Launch shutdown also stops the command bridge.
        if should_stop:
            self.arm_action('stop', {'session_id': identifier})
            deadline = time.monotonic() + 16.
            previous_remaining = math.inf
            while time.monotonic() < deadline:
                with self.lock:
                    status = self.fresh('arms', 2.) or {}
                if status.get('session_id') != identifier:
                    return False
                if not status.get('active'):
                    break
                remaining = status.get('stop_remaining_s')
                if type(remaining) in (int, float) and 0. <= remaining < previous_remaining:
                    deadline = max(deadline, time.monotonic() + remaining + 2.)
                    previous_remaining = remaining
                time.sleep(.1)
            else:
                return False
        deadline = time.monotonic()+4.
        zero_since = None
        while time.monotonic() < deadline:
            with self.lock:
                command = self.fresh('command', .5) or {}
                stopped = command.get('output') == [0., 0., 0.] and not self.navigation_busy()
                if session['mode'] == 'hardware':
                    sdk = command.get('control_diagnostics', {})
                    stopped = stopped and sdk.get('last_velocity') == [0., 0., 0.] and sdk.get('last_code') == 0
            zero_since = (zero_since or time.monotonic()) if stopped else None
            if zero_since and time.monotonic()-zero_since >= 1.:
                return True
            time.sleep(.05)
        return False

    def arm_action(self, action, data):
        name = 'stop'
        if action == 'run':
            name = data.get('demo')
            if not isinstance(name, str) or name not in DEMOS:
                raise ValueError('请选择工位动作')
        client = self.arm_clients[name]
        with self.lock:
            session = self.fresh('session', SESSION_TIMEOUT) or {}
            if not session or session.get('id') != data.get('session_id'):
                raise ValueError('导航会话已变化，请刷新页面')
            if action == 'run' and session.get('id') == self.ending_session:
                raise RuntimeError('本轮导航正在结束')
        if session.get('mode') in ('hardware', 'dry_run'):
            from g1_nav.arms.runtime import launch, stop
            from g1_nav.bringup.session import active_session
            return (dict(accepted=True, **launch(name, active_session(False))) if action == 'run'
                    else stop(session['id']))
        if not client.service_is_ready():
            raise RuntimeError('等待工位动作接口')
        result = await_future(client.call_async(Trigger.Request()), 4., '等待工位动作响应')
        if not result.success:
            raise RuntimeError(result.message)
        return {'accepted': True, 'message': result.message} if action == 'stop' else dict(accepted=True, **json.loads(result.message))
