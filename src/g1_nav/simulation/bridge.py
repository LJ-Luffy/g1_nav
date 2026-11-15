#!/usr/bin/env python3
"""Gazebo/MuJoCo 关节和安全速度适配；默认不向导航注入真值。"""
from g1_nav.paths import ROOT, APP
import argparse
import copy
import json
import math
import os
import signal
from pathlib import Path
import subprocess
import sys
import threading
import time
from dataclasses import dataclass

PARTITION = f'g1_nav_sim_{os.getuid()}'
# Cyclone's default localhost participant limit is too small for separate Nav2
# servers plus Gazebo/RViz/recorder. Keep all discovery on loopback.
# Loopback MTU is 65536: large RTPS fragments avoid hundreds of small UDP
# packets per dense cloud, without changing system buffers or hardware DDS.
DDS_URI = ('<CycloneDDS><Domain id="any"><General>'
           '<AllowMulticast>false</AllowMulticast>'
           '<MaxMessageSize>65500B</MaxMessageSize><FragmentSize>32000B</FragmentSize>'
           '</General><Discovery>'
           '<ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>80</MaxAutoParticipantIndex>'
           '<Peers><Peer address="127.0.0.1"/></Peers></Discovery></Domain></CycloneDDS>')


@dataclass
class SimulationDriveWatchdog:
    """ROS-time data age, plus an independent wall-time paused-clock stop."""
    last_clock: float = -math.inf
    advanced_at: float = -math.inf

    def valid(self, ros_now, wall_now, command_stamp, odom_stamp):
        if not all(math.isfinite(v) for v in (ros_now,wall_now,command_stamp,odom_stamp)):
            return False
        if ros_now < self.last_clock:
            self.last_clock=ros_now;self.advanced_at=-math.inf
            return False
        if ros_now > self.last_clock:
            self.last_clock=ros_now;self.advanced_at=wall_now
        return (0 <= wall_now-self.advanced_at <= .25 and
                -.05 <= ros_now-command_stamp <= .25 and
                -.05 <= ros_now-odom_stamp <= .25)


@dataclass
class InitialPoseSeed:
    """Startup handshake, never periodic localization correction.

    Retry an unacknowledged request with the SAME timestamp/payload. The
    receiver deduplicates it. A TF rejection permits a new measurement stamp;
    a matching rejection does not require another seed (GICP keeps trying).
    """
    request_stamp_ns: int | None = None
    confirmed: bool = False
    matched: bool = False
    last_sent: float = -math.inf

    def ready(self, now):
        return not (self.confirmed or self.matched) and now-self.last_sent >= 2.

    def sent(self, stamp_ns, now):
        self.request_stamp_ns, self.last_sent = stamp_ns, now

    def observe(self, status):
        if status.get('state') == 'matched':
            self.matched = True
        accepted = status.get('seed_stamp_ns')
        if type(accepted) is int and accepted > 0:
            # This may also acknowledge an operator's initial pose. Startup
            # must not overwrite it while waiting for the first scan match.
            self.confirmed = True
        if self.request_stamp_ns is None:
            return
        if status.get('request_stamp_ns') == self.request_stamp_ns:
            if status.get('state') == 'seed_rejected':
                self.request_stamp_ns = None
            elif status.get('state') == 'seed_superseded':
                # A newer manual pose must never be overwritten by startup.
                self.confirmed = True


class WalkingDisplay:
    """Bounded kinematic joint animation, never a balance/effort controller.

    Uses measured motion rather than requested motion: blocked robots do not
    march in place. Joint limits come from the verified G1 URDF. No root bobbing
    or artificial IMU motion is injected into the localization experiment.
    """
    def __init__(self, names, urdf, profile):
        import xml.etree.ElementTree as ET
        import numpy as np
        from scipy.spatial.transform import Rotation
        tree = ET.fromstring(urdf)
        self.names = names
        self.limits = {}
        for joint in tree.findall('joint'):
            limit = joint.find('limit')
            if joint.get('name') in names and limit is not None:
                self.limits[joint.get('name')] = (float(limit.get('lower', '-3.14')),
                    float(limit.get('upper', '3.14')), min(1.5, float(limit.get('velocity', '1.5'))))
        self.positions = {name: 0. for name in names}
        self.phase, self.amplitude = 0., 0.
        self.last_stamp = None
        def origin(element):
            t = np.eye(4)
            if element is not None:
                t[:3, 3] = np.fromstring(element.get('xyz', '0 0 0'), sep=' ')
                t[:3, :3] = Rotation.from_euler('xyz', np.fromstring(element.get('rpy', '0 0 0'), sep=' ')).as_matrix()
            return t
        self.root = np.eye(4)
        self.root[:3, 3] = profile['base_to_root_xyz']
        self.root[:3, :3] = Rotation.from_euler('xyz', profile['base_to_root_rpy_deg'], degrees=True).as_matrix()
        self.root_name = profile['root_frame']
        self.tree = []
        for joint in tree.findall('joint'):
            axis = joint.find('axis')
            self.tree.append((joint.get('name'), joint.find('parent').get('link'),
                joint.find('child').get('link'), origin(joint.find('origin')),
                np.fromstring(axis.get('xyz', '1 0 0'), sep=' ') if axis is not None else np.zeros(3)))
        self.visuals = [(link.get('name'), origin(visual.find('origin')))
            for link in tree.findall('link') for visual in link.findall('visual')
            if visual.find('geometry/mesh') is not None]

    def visual_transforms(self):
        import numpy as np
        from scipy.spatial.transform import Rotation
        frames = {self.root_name: self.root}
        remaining = list(self.tree)
        while remaining:
            advanced = False
            for item in remaining[:]:
                name, parent, child, transform, axis = item
                if parent not in frames:
                    continue
                motion = np.eye(4)
                motion[:3, :3] = Rotation.from_rotvec(axis*self.positions.get(name, 0.)).as_matrix()
                frames[child] = frames[parent] @ transform @ motion
                remaining.remove(item);advanced = True
            if not advanced:
                raise ValueError('显示模型关节树不连通')
        return [frames[name] @ local for name, local in self.visuals]

    def update(self, stamp, vx, vy, wz):
        dt = 0. if self.last_stamp is None else max(0., min(.1, stamp-self.last_stamp))
        self.last_stamp = stamp
        speed = math.hypot(vx, vy)
        activity = min(1., max(speed/.5, abs(wz)/.5*.45)) if speed > .015 or abs(wz) > .03 else 0.
        self.amplitude += (activity-self.amplitude)*(1-math.exp(-dt/.25))
        # <=1 cycle/s keeps shoulder peak speed .23*2*pi below 1.5 rad/s.
        # A smooth lift avoids the derivative jumps of max(0, cos(phase)).
        self.phase = (self.phase + dt*2*math.pi*(.65+.35*min(1., speed/.5))) % (2*math.pi)
        a = self.amplitude
        forward = vx/max(.1, speed)
        sideways = vy/max(.1, speed)
        # Opposite arm/leg swing. Retain a smaller swing for sidestepping and
        # turning; display only, never sent to SDK or joint-effort interfaces.
        arm_direction = forward if abs(forward) > .15 else .45
        targets = {}
        for side, shift in [('left', 0.), ('right', math.pi)]:
            phase = self.phase+shift
            swing, lift = math.sin(phase), .5*(1+math.cos(phase))
            hip = .22*a*forward*swing
            knee = a*(.08+.30*lift)
            targets.update({side+'_hip_pitch_joint': hip-.5*knee,
                side+'_knee_joint': knee,
                side+'_ankle_pitch_joint': -hip-.5*knee,
                side+'_hip_roll_joint': .10*a*sideways*swing,
                side+'_ankle_roll_joint': -.10*a*sideways*swing,
                side+'_shoulder_pitch_joint': -.23*a*arm_direction*swing,
                side+'_elbow_joint': a*(.12+.04*lift),
                side+'_wrist_pitch_joint': .035*a*arm_direction*swing})
        for name in self.names:
            low, high, rate = self.limits.get(name, (-math.pi, math.pi, 1.5))
            target = min(high, max(low, targets.get(name, 0.)))
            delta = min(rate*dt, max(-rate*dt, target-self.positions[name]))
            self.positions[name] += delta
        return [self.positions[name] for name in self.names]


class TrialFailure(RuntimeError):
    """An explicitly observed physical trial failure, not a programming error."""


def active_mapping():
    marker = Path.home()/'.cache/g1_nav/simulation/active.json'
    if not marker.is_file():
        raise SystemExit('没有正在运行的仿真建图，请先启动 simulation task:=mapping')
    state = json.loads(marker.read_text())
    if state.get('task') not in ('mapping','walking'):
        raise SystemExit('手动控制仅用于 mapping 建图或 MuJoCo walking 步态测试')
    try:
        os.kill(int(state['pid']), 0)
        if (state.get('boot_id') != Path('/proc/sys/kernel/random/boot_id').read_text().strip() or
                b'bringup/simulation.launch.py' not in Path(f'/proc/{int(state["pid"])}/cmdline').read_bytes()):
            raise ProcessLookupError()
    except (OSError, ProcessLookupError):
        raise SystemExit('上次仿真已退出。请重新启动 simulation task:=mapping')
    cache = Path(state['cache']).resolve()
    if cache.parent != (Path.home()/'.cache/g1_nav/simulation').resolve():
        raise SystemExit('无效的仿真缓存路径')
    return state, cache


def mapping_command(command, arguments):
    state, cache = active_mapping()
    import fcntl
    # A second manual command or save must not race the first one.
    control_lock = (cache/'control.lock').open('a')
    try:
        fcntl.flock(control_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        raise SystemExit('另一条仿真建图控制或保存命令仍在执行，请等待其结束')
    # Always override inherited physical-robot discovery settings.
    os.environ.update(ROS_DOMAIN_ID='84', ROS_LOCALHOST_ONLY='1',
                      RMW_IMPLEMENTATION='rmw_cyclonedds_cpp', CYCLONEDDS_URI=DDS_URI)
    if command == 'save':
        if state['task'] != 'mapping':
            raise SystemExit('save 只用于 task:=mapping，不保存步态测试的地图')
        if arguments:
            raise SystemExit('用法：bash scripts/start.sh simulation save')
        folder = ROOT/'maps'/state.get('map_name','simulation_'+state['scene'])
        import rclpy
        from std_srvs.srv import Empty
        rclpy.init()
        node = rclpy.create_node('simulation_save_map')
        def service(name, timeout=30.):
            # Humble exposes private services under /rtabmap/rtabmap/, while
            # other releases use /rtabmap/. Resolve the advertised endpoint.
            deadline = time.monotonic()+min(8., timeout)
            matches = []
            while time.monotonic()<deadline:
                matches = [path for path, types in node.get_service_names_and_types()
                    if path.startswith('/rtabmap/') and path.endswith('/'+name)
                    and 'std_srvs/srv/Empty' in types]
                if matches: break
                rclpy.spin_once(node, timeout_sec=.05)
            if len(matches) != 1:
                raise RuntimeError('RTAB-Map 服务不存在或不唯一：'+name)
            client = node.create_client(Empty, matches[0])
            if not client.wait_for_service(timeout_sec=min(8., timeout)):
                raise RuntimeError('RTAB-Map 服务未就绪：'+name)
            future = client.call_async(Empty.Request())
            rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
            if not future.done() or future.exception():
                raise RuntimeError('RTAB-Map 服务失败：'+name)
        paused = False
        try:
            service('pause');paused = True
            # Freeze the map while exporting its graph and observations. A raw
            # SQLite copy of a live RTAB-Map DB loses nodes still held in RAM.
            import tempfile, shutil, hashlib
            with tempfile.TemporaryDirectory(prefix='.g1-simulation-export-', dir=ROOT/'maps') as temporary:
                staged = Path(temporary)
                result = subprocess.run(['/usr/bin/python3', str(APP / 'mapping/export_map.py'),
                    '--config', str(cache/'config/hardware.yaml'), '--output-dir', str(staged),
                    '--database', str(cache/'maps'/state.get('map_name','simulation_'+state['scene'])/'map.db')])
                if result.returncode:
                    raise RuntimeError('地图导出失败，原有仿真地图未覆盖')
                service('backup')
                shutil.copy2(cache/'maps'/state.get('map_name','simulation_'+state['scene'])/'map.db.back', staged/'map.db')
                # Publish the DB, clouds, image and provenance together. An
                # interrupted save must not pair an old DB with a new PCD.
                metadata = dict(state, static_map=json.loads((cache/'configuration_check.json').read_text())['static_map'])
                metadata['sensor_model']=json.loads((cache/'configuration_check.json').read_text())['sensors']
                from g1_nav.simulation.truth_reference import registration_from_database
                import sqlite3
                try:
                    metadata['truth_alignment']=registration_from_database(staged/'map.db',cache/'truth_anchors.json',state['scene_signature'])
                except (OSError,ValueError,TypeError,KeyError,sqlite3.Error) as error:
                    metadata['truth_alignment']=None
                    node.get_logger().warning('真值参考不可用，地图仍正常保存：'+str(error))
                metadata['files_sha256'] = {}
                for name in ['map.pcd', 'map.pgm', 'map.yaml', 'map.db']:
                    digest = hashlib.sha256()
                    with (staged/name).open('rb') as stream:
                        for chunk in iter(lambda: stream.read(1024*1024), b''): digest.update(chunk)
                    metadata['files_sha256'][name] = digest.hexdigest()
                (staged/'simulation.json').write_text(json.dumps(metadata, ensure_ascii=False, indent=2))
                backend = state.get('backend','gazebo')
                metadata['shared_backends']=['gazebo','mujoco']
                (staged/'simulation.json').write_text(json.dumps(metadata,ensure_ascii=False,indent=2))
                (staged/'README.md').write_text('# '+state['scene']+' 场景共享SLAM地图\n\n由'+backend+'的传感器经 FAST-LIO、RTAB-Map 和项目地图导出器生成；不是实机地图。\n\n'
                    'Gazebo与MuJoCo共用此地图，重新导航：\n\n```bash\n'
                    'bash scripts/start.sh simulation backend:=gazebo scene:='+state['scene']+' gui:=true\n'
                    'bash scripts/start.sh simulation backend:=mujoco scene:='+state['scene']+' gui:=true\n```\n\n'
                    'map.pcd供定位，map.pgm/map.yaml供规划，simulation.json保存校验及真值坐标对应；map.db是本地保留的建图数据库，仅重导出时需要，导航不依赖它。重新建图后请重新标定点位。\n')
                from g1_nav.mapping.export_map import install_exports
                install_exports([(staged/name, folder/name) for name in
                    ['map.pcd','map.pgm','map.yaml','map.db','simulation.json','README.md']])
        finally:
            try:
                if paused:
                    try: service('resume', timeout=2.)
                    except RuntimeError:
                        node.get_logger().warning('建图进程已结束或未响应恢复请求；如需继续建图，请重新启动。')
            finally:
                node.destroy_node();rclpy.shutdown()
        print('仿真 SLAM 地图已保存到 '+str(folder))
        return
    parser = argparse.ArgumentParser(description='仅在仿真建图中短时手动移动；不连接实机')
    for name in ['vx', 'vy', 'wz', 'seconds']:
        parser.add_argument(name, type=float)
    args = parser.parse_args(arguments)
    if (not all(math.isfinite(v) for v in vars(args).values()) or
            abs(args.vx) > .25 or abs(args.vy) > .2 or abs(args.wz) > .3 or not 0 < args.seconds <= 30):
        parser.error('限制：|vx|≤0.25、|vy|≤0.2 m/s、|wz|≤0.3 rad/s、时长0～30秒')
    import rclpy
    from rclpy.parameter import Parameter
    from geometry_msgs.msg import TwistStamped
    rclpy.init()
    node = rclpy.create_node('simulation_mapping_drive', parameter_overrides=[Parameter('use_sim_time', value=True)])
    pub = node.create_publisher(TwistStamped, '/simulation/manual_cmd_vel', 1)
    try:
        until = time.monotonic()+3
        while time.monotonic()<until and (not pub.get_subscription_count() or node.get_clock().now().nanoseconds==0):
            rclpy.spin_once(node, timeout_sec=.05)
        if not pub.get_subscription_count() or node.get_clock().now().nanoseconds==0:
            raise RuntimeError('建图手动控制接收端或仿真时钟未就绪')
        until = node.get_clock().now().nanoseconds*1e-9+args.seconds
        deadline = time.monotonic()+max(10., args.seconds*3)
        while node.get_clock().now().nanoseconds*1e-9 < until and time.monotonic()<deadline:
            msg = TwistStamped();msg.header.frame_id = 'base_footprint'
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z = args.vx, args.vy, args.wz
            pub.publish(msg);rclpy.spin_once(node, timeout_sec=.04)
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(4):
            msg = TwistStamped();msg.header.frame_id='base_footprint';msg.header.stamp=node.get_clock().now().to_msg()
            pub.publish(msg);rclpy.spin_once(node,timeout_sec=.03)
        node.destroy_node();rclpy.shutdown()


def move_obstacle(arguments):
    parser = argparse.ArgumentParser(description='移动当前仿真中的动态障碍；坐标单位 m')
    parser.add_argument('name', choices=['chair','cart', 'person_1', 'person_2', 'person_3','mobile_robot'])
    parser.add_argument('x', type=float)
    parser.add_argument('y', type=float)
    args = parser.parse_args(arguments)
    if not all(math.isfinite(value) and -30 <= value <= 30 for value in [args.x, args.y]):
        parser.error('x/y 必须是 -30～30 m 内的有限数值')
    marker = Path.home()/'.cache/g1_nav/simulation/active.json'
    state = json.loads(marker.read_text()) if marker.is_file() else {}
    if state.get('backend') == 'mujoco':
        environment = {**os.environ, 'ROS_DOMAIN_ID':'84', 'ROS_LOCALHOST_ONLY':'1',
                       'RMW_IMPLEMENTATION':'rmw_cyclonedds_cpp', 'CYCLONEDDS_URI':DDS_URI}
        result = subprocess.run(['/usr/bin/python3','/opt/ros/humble/bin/ros2','param','set',
            '/g1_mujoco_simulation','obstacle_pose',json.dumps(json.dumps(vars(args)))],
            capture_output=True,text=True,timeout=10,env=environment)
        if result.returncode or 'successful' not in result.stdout.lower():
            raise SystemExit('移动 MuJoCo 障碍失败：'+result.stdout+result.stderr)
        print(f'MuJoCo {args.name} 已移动到 ({args.x:g}, {args.y:g})')
        return
    # The chair's model origin is its box centre; people use a ground origin.
    # Moving a chair to z=0 buries half of it and changes what the lidar sees.
    z = .45 if args.name == 'chair' else 0.
    request = f'name: "{args.name}", position: {{x: {args.x}, y: {args.y}, z: {z}}}, orientation: {{w: 1}}'
    result = subprocess.run(['ign', 'service', '-s', '/world/g1_lab/set_pose',
        '--reqtype', 'ignition.msgs.Pose', '--reptype', 'ignition.msgs.Boolean',
        '--timeout', '3000', '--req', request], capture_output=True, text=True,
        env={**os.environ, 'IGN_PARTITION': PARTITION}, timeout=6)
    if result.returncode or 'data: true' not in result.stdout:
        raise SystemExit('移动失败，请确认仿真正在运行：'+result.stdout+result.stderr)
    print(f'仿真 {args.name} 已移动到 ({args.x:g}, {args.y:g})')


def run():
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from rclpy.node import Node
    from rclpy.clock import Clock,ClockType
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped, Twist, TwistStamped, PoseArray, Pose
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import JointState, Imu
    from std_msgs.msg import String
    from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
    import yaml
    from g1_nav.configuration.common import sensor_in_base, validate_config
    from g1_nav.robot.unitree_joint_state_bridge import load_profile
    from scipy.spatial.transform import Rotation

    class Adapter(Node):
        def __init__(self):
            super().__init__('gazebo_g1_adapter')
            if not self.get_parameter('use_sim_time').value or os.getenv('ROS_DOMAIN_ID') != '84':
                raise RuntimeError('仿真适配器仅允许 use_sim_time=true、ROS_DOMAIN_ID=84')
            config_path = self.declare_parameter('hardware_config', str(ROOT/'config/hardware.yaml')).value
            self.localization = self.declare_parameter('localization', 'lio').value
            self.task = self.declare_parameter('task', 'navigation').value
            self.backend = self.declare_parameter('backend', 'gazebo').value
            if self.localization not in ('lio', 'ground_truth'):
                raise ValueError('localization 只能是 lio 或 ground_truth')
            self.spawn_pose = self.declare_parameter('spawn_pose', [2., 2., 0.]).value
            hardware = yaml.safe_load(Path(config_path).read_text())
            validate_config(hardware)
            self.truth_capture=None
            if self.task=='mapping':
                from g1_nav.simulation.truth_reference import AnchorCapture
                from rtabmap_msgs.msg import Info
                cache=Path(config_path).parents[1]
                self.truth_capture=AnchorCapture(cache,json.loads((cache/'simulation.json').read_text())['scene_signature'])
                self.create_subscription(Info,'/rtabmap/info',lambda msg:self.truth_capture.add_keyframe(
                    msg.ref_id,msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9),1)
            profile = load_profile(ROOT/'config/robot_models.yaml', 'g1_29dof_rev_1_0')
            self.joint_names = [item['name'] for item in profile['joints']]
            from ament_index_python.packages import get_package_share_directory
            urdf = (Path(get_package_share_directory(profile['description_package']))/
                    profile['urdf_relative_path']).read_text()
            self.walking = WalkingDisplay(self.joint_names, urdf, profile) if self.backend == 'gazebo' else None
            self.last_joint_stamp = -math.inf
            self.last_source_stamp = -math.inf
            best = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            if self.localization == 'ground_truth':
                self.odom_pub = self.create_publisher(Odometry, '/odom', 5)
                self.loc_pub = self.create_publisher(PoseWithCovarianceStamped, '/localization_pose', 5)
                self.status_pub = self.create_publisher(String, '/localization_status', latched)
            else:
                self.imu_pub = self.create_publisher(Imu, '/livox/imu', 20)
                self.seed_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
                self.seed_handshake, self.pending_seed, self.estimated_odom = InitialPoseSeed(), None, None
                self.create_subscription(Imu, '/simulation/imu', self.on_imu, best)
                self.create_subscription(Odometry, '/odom', self.on_estimated_odom, best)
                self.create_subscription(String, '/localization_status', self.on_localization, best)
                if self.task == 'navigation':
                    self.create_timer(.5, self.seed_localization)
            self.source_pub = self.create_publisher(String, '/robot_state_source', latched)
            self.joint_pub = self.create_publisher(JointState, '/joint_states', 5)
            if self.backend == 'gazebo':
                self.visual_pub = self.create_publisher(PoseArray, '/simulation/body_visual_poses', 1)
                from ros_gz_interfaces.msg import Contacts
                self.contact_failure=None
                self.simulation_failure_pub=self.create_publisher(String,'/simulation/locomotion_status',latched)
                self.create_subscription(Contacts,'/simulation/contacts',self.on_contacts,best)
                self.create_timer(.05,self.check_contact_failure,clock=Clock(clock_type=ClockType.STEADY_TIME))
            else:
                self.create_subscription(JointState, '/simulation/joint_states', self.on_joints, best)
            self.drive_pub = self.create_publisher(Twist, '/simulation/drive', 1)
            self.transforms = TransformBroadcaster(self)
            self.static = StaticTransformBroadcaster(self)
            static_transforms = []
            frames = [('base_link',profile['root_frame'],profile['base_to_root_xyz'],
                       Rotation.from_euler('xyz', profile['base_to_root_rpy_deg'], degrees=True).as_quat())]
            if self.localization == 'ground_truth':
                frames += [('map','odom',[0.,0.,0.],[0.,0.,0.,1.])]
            for parent, frame, xyz, quat in frames:
                static_transforms.append(self.transform(parent,frame,xyz,quat))
            if self.localization == 'ground_truth':
                import numpy as np
                import xml.etree.ElementTree as ET
                from g1_nav.localization.mount_geometry import neutral_sensor_transform
                rotation, translation = sensor_in_base(hardware)
                calibrated=np.eye(4);calibrated[:3,:3]=rotation;calibrated[:3,3]=translation
                correction=np.linalg.inv(neutral_sensor_transform(ET.fromstring(urdf),profile))@calibrated
                static_transforms.append(self.transform('mid360_link','livox_frame',correction[:3,3],
                                                         Rotation.from_matrix(correction[:3,:3]).as_quat()))
            self.static.sendTransform(static_transforms)
            self.last_odom_wall = self.last_command_wall = -math.inf
            self.odom_stamp = -math.inf
            self.drive_watchdog = SimulationDriveWatchdog()
            self.command = Twist()
            self.command_stamp = -math.inf
            self.create_subscription(Odometry, '/simulation/odometry', self.on_odom, best)
            self.create_subscription(TwistStamped,
                '/cmd_vel_safe' if self.task == 'navigation' else '/simulation/manual_cmd_vel', self.on_command, best)
            self.shutdown_event = threading.Event()
            # A steady wall-clock watchdog still clears the latched Gazebo drive
            # command when /clock is paused or the final safety process stops.
            self.worker = threading.Thread(target=self.drive_loop, daemon=True)
            self.worker.start()
            self.get_logger().info(self.backend+' 导航仿真：'+
                ('FAST-LIO + GICP，不向导航注入真值' if self.localization == 'lio' else '显式调试模式：真值定位')+
                ('；MuJoCo关节反馈来自29关节策略和接触动力学' if self.backend == 'mujoco' else
                 '；Gazebo关节为显示动画，非双足动力学')+'；实机 SDK 未连接')

        def on_joints(self, msg):
            # Relay only measured actuator states; never synthesize angles.
            if set(msg.name) != set(self.joint_names) or len(msg.position) != len(msg.name): return
            if not all(math.isfinite(x) for x in msg.position): return
            self.joint_pub.publish(msg)

        def on_contacts(self,msg):
            if self.contact_failure is not None:return
            links=[]
            for contact in msg.contacts:
                if contact.depths and max(contact.depths)<=1e-6:continue
                other=[c.name for c in (contact.collision1,contact.collision2) if c.name and 'walking_body' not in c.name]
                if other and all('floor' in name.split('::') for name in other):continue
                links.append(dict(robot_link='base_footprint',obstacle=' / '.join(other) or 'unknown_contact'))
            if not links:return
            reason='pedestrian_contact' if any('person_' in x['obstacle'] for x in links) else 'obstacle_contact'
            self.contact_failure=time.monotonic()
            self.drive_pub.publish(Twist())
            value=String(data=json.dumps(dict(ready=False,failed=True,reason=reason,contact_links=links)))
            self.simulation_failure_pub.publish(value)
            self.get_logger().error('Gazebo 碰撞检测：'+value.data)

        def check_contact_failure(self):
            if self.contact_failure is not None and time.monotonic()-self.contact_failure>.2:
                raise TrialFailure('Gazebo 检测到机器人与外部物体接触，终止本轮测试')

        def on_imu(self, msg):
            values = [msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z,
                      msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z]
            if not all(math.isfinite(v) for v in values): return
            # Gazebo supplies SI units in the mounted IMU frame, as FAST-LIO expects.
            msg.header.frame_id = 'body'
            self.imu_pub.publish(msg)

        def on_estimated_odom(self, msg):
            if msg.header.frame_id == 'odom' and msg.child_frame_id == 'base_link':
                self.estimated_odom = msg

        def on_localization(self, msg):
            try:
                self.seed_handshake.observe(json.loads(msg.data))
            except (ValueError, TypeError): pass

        def seed_localization(self):
            handshake = self.seed_handshake
            now = time.monotonic()
            if not handshake.ready(now) or self.estimated_odom is None or self.seed_pub.get_subscription_count() == 0:
                return
            if handshake.request_stamp_ns is None:
                stamp = self.estimated_odom.header.stamp
                age = self.get_clock().now().nanoseconds*1e-9-stamp.sec-stamp.nanosec*1e-9
                if not 0 <= age <= .4 or stamp.sec*10**9+stamp.nanosec <= 0: return
                # One known spawn pose, equivalent to the initial RViz estimate.
                # No live truth pose is read; preserve this request on retry.
                seed = PoseWithCovarianceStamped()
                seed.header.frame_id, seed.header.stamp = 'map', stamp
                seed.pose.pose.position.x, seed.pose.pose.position.y = map(float, self.spawn_pose[:2])
                seed.pose.pose.orientation.z = math.sin(float(self.spawn_pose[2])/2)
                seed.pose.pose.orientation.w = math.cos(float(self.spawn_pose[2])/2)
                seed.pose.covariance[0] = seed.pose.covariance[7] = .05
                seed.pose.covariance[35] = .05
                self.pending_seed = seed
            seed = self.pending_seed
            handshake.sent(seed.header.stamp.sec*10**9+seed.header.stamp.nanosec, now)
            self.seed_pub.publish(seed)

        def transform(self, parent, child, xyz, quat):
            msg = TransformStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id, msg.child_frame_id = parent, child
            t, q = msg.transform.translation, msg.transform.rotation
            t.x,t.y,t.z = map(float,xyz)
            q.x,q.y,q.z,q.w = map(float,quat)
            return msg

        def on_odom(self, msg):
            if getattr(self,'contact_failure',None) is not None:return
            stamp = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
            p,q = msg.pose.pose.position,msg.pose.pose.orientation
            if stamp <= 0 or not all(math.isfinite(v) for v in [p.x,p.y,p.z,q.x,q.y,q.z,q.w]):
                return
            if self.truth_capture is not None:
                self.truth_capture.add_truth(stamp,[p.x,p.y,p.z],[q.x,q.y,q.z,q.w])
            # This is a planar navigation base, not a biped balance simulator.
            # Contact that launches/tilts it invalidates the experiment: stop
            # the whole isolated world rather than publishing fake recovery.
            norm = math.sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w)
            tilt = 2*math.asin(min(1., math.hypot(q.x,q.y)/max(norm,1e-9)))
            if abs(p.z) > (.25 if self.backend == 'mujoco' else .10) or tilt > (.65 if self.backend == 'mujoco' else .20):
                raise RuntimeError('仿真底座离开地面或倾斜异常，停止本轮；这属于物理碰撞/模型失败，不能视为避障成功')
            if self.localization == 'ground_truth':
                msg.header.frame_id, msg.child_frame_id = 'odom','base_link'
                self.odom_pub.publish(msg)
                rotation=Rotation.from_quat([q.x,q.y,q.z,q.w])
                yaw=rotation.as_euler('xyz')[2]
                planar=Rotation.from_euler('z',yaw)
                offset=planar.inv().apply([0.,0.,p.z])
                flat=self.transform('odom','base_footprint',[p.x,p.y,0.],planar.as_quat())
                body=self.transform('base_footprint','base_link',offset,(planar.inv()*rotation).as_quat())
                flat.header.stamp=body.header.stamp=msg.header.stamp
                self.transforms.sendTransform([flat,body])
                loc = PoseWithCovarianceStamped()
                loc.header = copy.deepcopy(msg.header)
                loc.header.frame_id = 'map'
                loc.pose = copy.deepcopy(msg.pose)
                loc.pose.pose.position.z=0.
                loc.pose.pose.orientation.x,loc.pose.pose.orientation.y,loc.pose.pose.orientation.z,loc.pose.pose.orientation.w=map(float,planar.as_quat())
                self.loc_pub.publish(loc)
            if self.backend == 'gazebo' and stamp-self.last_joint_stamp >= .039:
                joints = JointState()
                joints.header.stamp = msg.header.stamp
                velocity = msg.twist.twist
                joints.name = self.joint_names
                joints.position = self.walking.update(stamp, velocity.linear.x,
                    velocity.linear.y, velocity.angular.z)
                self.joint_pub.publish(joints)
                visuals = PoseArray();visuals.header = joints.header
                visuals.header.frame_id = 'base_link'
                for matrix in self.walking.visual_transforms():
                    pose = Pose()
                    pose.position.x, pose.position.y, pose.position.z = map(float, matrix[:3, 3])
                    q = Rotation.from_matrix(matrix[:3, :3]).as_quat()
                    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = map(float, q)
                    visuals.poses.append(pose)
                self.visual_pub.publish(visuals)
                self.last_joint_stamp = stamp
            # The self-filter explicitly requires a live source heartbeat.
            # One per simulated second preserves that contract without 50 Hz
            # repeated source messages.
            if stamp-self.last_source_stamp >= .9:
                self.source_pub.publish(String(data=('SIMULATED: MuJoCo measured joint policy states' if self.backend == 'mujoco'
                    else 'SIMULATED: kinematic walking display; no balance model')))
                self.last_source_stamp = stamp
            if self.localization == 'ground_truth':
                self.status_pub.publish(String(data=json.dumps(dict(healthy=True,
                    reason='Gazebo ground truth; not GICP', source='simulation'))))
            self.last_odom_wall = time.monotonic()
            self.odom_stamp = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9

        def on_command(self, msg):
            values = [msg.twist.linear.x,msg.twist.linear.y,msg.twist.angular.z]
            if msg.header.frame_id != 'base_footprint' or not all(math.isfinite(v) for v in values):
                self.command = Twist()
                return
            planar = Twist()
            planar.linear.x, planar.linear.y, planar.angular.z = values
            self.command = planar
            self.command_stamp = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
            self.last_command_wall = time.monotonic()

        def drive_loop(self):
            while not self.shutdown_event.wait(.02):
                now = time.monotonic()
                ros_now = self.get_clock().now().nanoseconds*1e-9
                valid = (self.drive_watchdog.valid(ros_now,now,self.command_stamp,self.odom_stamp)
                         and getattr(self,'contact_failure',None) is None)
                self.drive_pub.publish(self.command if valid else Twist())

        def stop(self):
            self.shutdown_event.set()
            self.worker.join(timeout=1)
            if rclpy.ok():
                self.drive_pub.publish(Twist())

    # Stop the executor before shutting down DDS handles. Humble can otherwise
    # destroy a subscription while spin() is taking its final Gazebo message.
    stopping=False
    def request_stop(*_):
        nonlocal stopping
        stopping=True
    signal.signal(signal.SIGINT,request_stop)
    signal.signal(signal.SIGTERM,request_stop)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Adapter()
    failed=False
    try:
        while not stopping and rclpy.ok():
            rclpy.spin_once(node,timeout_sec=.05)
    except TrialFailure:
        failed=True
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
    if failed:raise SystemExit(2)


if __name__ == '__main__':
    if len(sys.argv)>1 and sys.argv[1]=='obstacle':
        move_obstacle(sys.argv[2:])
    elif len(sys.argv)>1 and sys.argv[1] in ('drive', 'save'):
        mapping_command(sys.argv[1], sys.argv[2:])
    else:
        run()
