#!/usr/bin/env python3
"""Map-bound named poses and RViz displays; movement uses Nav2 NavigateToPose.

The RViz Mark Station tool publishes a separate teaching topic. Saving never
starts motion. Each dispatched goal has a UUID, allowing exact evaluation
association without publishing a duplicate /goal_pose navigation request.
"""
from g1_nav.paths import ROOT
import argparse
from contextlib import contextmanager
from datetime import datetime
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import sys
import tempfile
import time
import uuid

import yaml
from g1_nav.configuration.common import validate_config

SESSION='/g1_navigation/session'
REQUEST='/g1_navigation/goal_request'


def navigation_display(status, recovery_state=''):
    """An actual Action success is distinct from a stationary robot."""
    if status==4:return 'ARRIVED', (0.1, .9, .3)
    if status==5:return 'CANCELLED', (.65, .65, .65)
    if status==6:return 'NOT REACHED', (1., .2, .2)
    if status in (1,2,3):
        if status==3:return 'CANCELLING', (1., .65, .1)
        if recovery_state=='escaping':return 'RECOVERING (not arrived)', (1., .65, .1)
        if recovery_state.startswith('waiting'):return 'WAITING (not arrived)', (1., .65, .1)
        return 'NAVIGATING (not arrived)', (1., .65, .1)
    return '', (0.,0.,0.)


def checked_pose(pose):
    if not isinstance(pose,(list,tuple)) or len(pose)!=3:
        raise ValueError('标定点需要有限的 x、y、朝向')
    try:x,y,yaw=map(float,pose)
    except (TypeError,ValueError):raise ValueError('标定点需要数字形式的 x、y、朝向') from None
    if not all(math.isfinite(v) for v in (x,y,yaw)):raise ValueError('标定点不能包含无穷或NaN')
    return [x,y,math.atan2(math.sin(yaw),math.cos(yaw))]


class StationStore:
    def __init__(self, map_yaml, path):
        self.map_yaml,self.path=Path(map_yaml),Path(path)
        self.map=yaml.safe_load(self.map_yaml.read_text())
        self.image_path=self.map_yaml.parent/self.map['image']
        self.identity=self.fingerprint()

    @classmethod
    def for_map(cls, map_name, map_yaml=None):
        folder = ROOT / 'maps' / map_name
        return cls(map_yaml or folder / 'map.yaml', folder / 'stations.yaml')

    def fingerprint(self):
        spec=yaml.safe_load(self.map_yaml.read_text())
        geometry={k:spec.get(k) for k in ('resolution','origin','negate','occupied_thresh','free_thresh','mode')}
        digest=hashlib.sha256(json.dumps(geometry,sort_keys=True).encode())
        digest.update((self.map_yaml.parent/spec['image']).read_bytes())
        cloud=self.map_yaml.parent/'map.pcd'
        if cloud.is_file():
            with cloud.open('rb') as stream:
                for chunk in iter(lambda:stream.read(1024*1024),b''):digest.update(chunk)
        return digest.hexdigest()

    def validate_location(self,pose):
        import cv2
        x,y,_=checked_pose(pose);origin=self.map['origin'];r=float(self.map['resolution'])
        if r<=0:raise ValueError('地图分辨率无效')
        dx,dy=x-origin[0],y-origin[1];c,s=math.cos(origin[2]),math.sin(origin[2])
        col,row=math.floor((c*dx+s*dy)/r),math.floor((-s*dx+c*dy)/r)
        image=cv2.imread(str(self.image_path),cv2.IMREAD_GRAYSCALE)
        if image is None:raise ValueError('地图图像不可读')
        if not (0<=row<image.shape[0] and 0<=col<image.shape[1]):raise ValueError('标定点在地图外')
        value=float(image[image.shape[0]-1-row,col])/255
        occupancy=value if self.map.get('negate',0) else 1-value
        if occupancy>=float(self.map.get('free_thresh',.196)):
            raise ValueError('标定点位于障碍或未知区域，请选择已建图的空地')

    def load(self):
        if not self.path.exists():
            return dict(version=1,frame_id='map',map_sha256=self.identity,points={})
        data=yaml.safe_load(self.path.read_text())
        if not isinstance(data,dict) or data.get('version')!=1 or data.get('frame_id')!='map':
            raise ValueError('标定点文件格式无效')
        if data.get('map_sha256')!=self.identity:
            raise ValueError('地图已改变，旧标定点不可直接复用；保留 stations.yaml 备份后重新标定')
        points=data.get('points')
        if not isinstance(points,dict) or len(points)>200:raise ValueError('标定点文件应包含至多200个点')
        for value in points.values():
            if not isinstance(value,dict) or 'pose' not in value:raise ValueError('标定点缺少位置和朝向')
            checked_pose(value['pose'])
        return data

    @contextmanager
    def _edit_points(self):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        with (self.path.parent / '.stations.lock').open('a') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            if self.fingerprint() != self.identity:
                raise ValueError('地图已改变，请重新选点')
            data = self.load()
            yield data['points']
            temporary = None
            try:
                with tempfile.NamedTemporaryFile('w', dir=self.path.parent, prefix='.stations-', delete=False) as stream:
                    temporary = Path(stream.name)
                    yaml.safe_dump(data, stream, allow_unicode=True, sort_keys=False)
                    stream.flush()
                    os.fsync(stream.fileno())
                temporary.replace(self.path)
            finally:
                if temporary is not None:
                    temporary.unlink(missing_ok=True)

    def save(self, name, pose, replace=False, source='manual'):
        if not isinstance(name, str) or not name or len(name) > 40 or any(c in name for c in '/\\\n\r\t'):
            raise ValueError('点名应为1～40个字符，避免路径分隔符和换行')
        pose = checked_pose(pose)
        self.validate_location(pose)
        with self._edit_points() as points:
            if name in points and not replace:
                raise ValueError('已有同名标注点')
            if name not in points and len(points) >= 200:
                raise ValueError('标定点数量已达200个')
            points[name] = dict(pose=pose, source=source, saved_at=datetime.now().astimezone().isoformat(timespec='seconds'))
        return points

    def remove(self, name):
        with self._edit_points() as points:
            if not isinstance(name, str) or name not in points:
                raise ValueError('该标注点已不存在，请重新选择')
            del points[name]
        return points


def resolve(args):
    config_path=args.config or ROOT/'config/hardware.yaml'
    map_yaml=args.map_yaml
    if args.simulation:
        from g1_nav.simulation.tasks import active_simulation
        from g1_nav.simulation.bridge import DDS_URI
        state,cache=active_simulation(require_scene_map=False)
        config_path=cache/'config/hardware.yaml';map_yaml=cache/'maps'/state['map_name']/'map.yaml'
        args.control_lock=cache/'control.lock'
        os.environ.update(ROS_DOMAIN_ID='84',ROS_LOCALHOST_ONLY='1',RMW_IMPLEMENTATION='rmw_cyclonedds_cpp',CYCLONEDDS_URI=DDS_URI)
    config=yaml.safe_load(Path(config_path).read_text());validate_config(config)
    folder=ROOT/'maps'/config['map_name']
    return config,StationStore(map_yaml or folder/'map.yaml',folder/'stations.yaml')


def run_ros(args,config,store):
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.signals import SignalHandlerOptions
    from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
    from rclpy.action import ActionClient
    from rclpy.time import Time
    from tf2_ros import Buffer,TransformException
    from tf2_msgs.msg import TFMessage
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from visualization_msgs.msg import Marker,MarkerArray
    from std_msgs.msg import String
    from action_msgs.msg import GoalStatusArray
    from nav2_msgs.action import NavigateToPose
    from unique_identifier_msgs.msg import UUID
    from lifecycle_msgs.srv import GetState

    stopped=[False]
    def stop(*_):stopped[0]=True
    signal.signal(signal.SIGINT,stop);signal.signal(signal.SIGTERM,stop)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    latched=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    history=QoSProfile(depth=20,durability=DurabilityPolicy.TRANSIENT_LOCAL)

    def yaw(q):return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
    def message(pose,node):
        x,y,a=pose;msg=PoseStamped();msg.header.frame_id='map';msg.header.stamp=node.get_clock().now().to_msg()
        msg.pose.position.x=x;msg.pose.position.y=y;msg.pose.orientation.z=math.sin(a/2);msg.pose.orientation.w=math.cos(a/2)
        return msg

    class Client(Node):
        def __init__(self):
            super().__init__('g1_station_display' if args.command=='serve' else 'g1_station_client',
                parameter_overrides=[Parameter('use_sim_time',value=args.simulation or args.use_sim_time)])
            self.session=None;self.session_at=-math.inf;self.selected=None
            self.quality=None;self.quality_at=-math.inf;self.velocity=None;self.odom_at=-math.inf
            self.statuses={};self.buffer=Buffer()
            self.navigation_key=(-1,-1,'');self.navigation_status=None;self.recovery_state=''
            self.create_subscription(String,SESSION,self.on_session,latched)
            self.create_subscription(String,'/localization_status',self.on_quality,qos_profile_sensor_data)
            self.create_subscription(Odometry,'/odom',self.on_odom,qos_profile_sensor_data)
            self.create_subscription(TFMessage,'/tf',lambda m:self.on_tf(m,False),qos_profile_sensor_data)
            self.create_subscription(TFMessage,'/tf_static',lambda m:self.on_tf(m,True),latched)
            self.create_subscription(PoseStamped,'/g1_navigation/station_pose',self.on_selected,1)
            if args.command=='serve':
                self.create_subscription(String,'/g1_navigation/recovery_status',self.on_recovery,latched)
            for action in ('navigate_to_pose','navigate_through_poses'):
                self.create_subscription(GoalStatusArray,f'/{action}/_action/status',self.on_status,history)

        def on_session(self,msg):
            try:self.session=json.loads(msg.data);self.session_at=time.monotonic()
            except ValueError:self.session=None

        def on_quality(self,msg):
            try:self.quality=json.loads(msg.data);self.quality_at=time.monotonic()
            except ValueError:self.quality=None

        def on_odom(self,msg):
            v=msg.twist.twist;self.velocity=(v.linear.x,v.linear.y,v.angular.z);self.odom_at=time.monotonic()

        def on_tf(self,msg,static):
            for t in msg.transforms:
                if (t.header.frame_id,t.child_frame_id) in (('map','odom'),('odom','base_footprint')):
                    if static:self.buffer.set_transform_static(t,'stations')
                    else:self.buffer.set_transform(t,'stations')

        def on_status(self,msg):
            for value in msg.status_list:
                goal_id=bytes(value.goal_info.goal_id.uuid).hex()
                self.statuses[goal_id]=value.status
                stamp=value.goal_info.stamp
                key=(stamp.sec,stamp.nanosec,goal_id)
                if key>=self.navigation_key:
                    self.navigation_key=key;self.navigation_status=value.status
            if len(self.statuses)>1000:
                self.statuses={k:v for k,v in self.statuses.items() if v in (1,2,3)}

        def on_recovery(self,msg):
            try:self.recovery_state=json.loads(msg.data).get('state','')
            except (ValueError,AttributeError):self.recovery_state=''

        def on_selected(self,msg):
            q=msg.pose.orientation
            if msg.header.frame_id!='map' or not .99<=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w<=1.01:return
            try:self.selected=checked_pose([msg.pose.position.x,msg.pose.position.y,yaw(q)])
            except ValueError:pass

        def pose(self):
            if time.monotonic()-self.quality_at>config['localization_timeout']:return None
            if not self.quality or not (self.quality.get('state')=='matched' or self.quality.get('healthy') is True):return None
            if time.monotonic()-self.odom_at>config['sensor_timeout']:return None
            try:
                t=self.buffer.lookup_transform('map','base_footprint',Time())
                age=(self.get_clock().now().nanoseconds-(t.header.stamp.sec*10**9+t.header.stamp.nanosec))*1e-9
                if not -.1<=age<=config['sensor_timeout']:return None
                return checked_pose([t.transform.translation.x,t.transform.translation.y,yaw(t.transform.rotation)])
            except (TransformException,ValueError):return None

        def session_ready(self):
            return (self.session and time.monotonic()-self.session_at<2.5 and self.session.get('valid') is True
                    and self.session.get('map_sha256')==store.identity and self.session.get('map_name')==config['map_name'])

    node=Client();handle=None;lock=None;pending_goal=None;pending_id=None
    def wait(predicate,seconds,monitor_session=False):
        until=time.monotonic()+seconds
        while not stopped[0] and rclpy.ok() and time.monotonic()<until:
            if predicate():return True
            if monitor_session and not node.session_ready():
                raise RuntimeError('导航会话中断或地图已改变，取消本次标定点任务')
            rclpy.spin_once(node,timeout_sec=.05)
        if stopped[0]:raise InterruptedError('操作已中断')
        return bool(predicate())

    try:
        if args.command=='serve':
            from g1_nav.web.settings import navigation_parameters
            parameters=navigation_parameters(config)
            sessions=node.create_publisher(String,SESSION,latched)
            marker_pub=node.create_publisher(MarkerArray,'/g1_navigation/stations',latched)
            target_pub=node.create_publisher(PoseStamped,'/g1_navigation/target_pose',latched)
            points={};file_stamp=None;valid=True;last_error=None
            def target(msg):
                if msg.header.frame_id=='map':target_pub.publish(msg)
            node.create_subscription(PoseStamped,'/goal_pose',target,1)
            def request(msg):
                try:
                    value=json.loads(msg.data)
                    if value.get('map_sha256')==store.identity:target_pub.publish(message(checked_pose(value['pose']),node))
                except (ValueError,KeyError,TypeError):pass
            node.create_subscription(String,REQUEST,request,history)
            def tick():
                nonlocal points,file_stamp,valid,last_error
                try:
                    stamp=tuple((p.stat().st_mtime_ns,p.stat().st_size) if p.exists() else None
                        for p in (store.path,store.map_yaml,store.image_path,store.map_yaml.parent/'map.pcd'))
                    if stamp!=file_stamp:
                        file_stamp=stamp
                        valid=store.fingerprint()==store.identity
                        if not valid:raise ValueError('地图文件已改变，请重启导航并核对标定点')
                        points=store.load()['points'];last_error=None
                except (OSError,ValueError,KeyError,TypeError,yaml.YAMLError) as error:
                    points={};valid=False
                    if str(error)!=last_error:node.get_logger().warning(str(error));last_error=str(error)
                sessions.publish(String(data=json.dumps(dict(id=os.environ.get('G1_NAV_SESSION_ID'),map_name=config['map_name'],map_sha256=store.identity,
                    valid=valid,mode=args.motion_mode,frame_id='map',pid=os.getpid(),parameters=parameters))))
                markers=MarkerArray();clear=Marker();clear.action=Marker.DELETEALL;markers.markers.append(clear)
                for i,(name,value) in enumerate(points.items()):
                    for is_text in (False,True):
                        m=Marker();m.header.frame_id='map';m.header.stamp=node.get_clock().now().to_msg()
                        m.ns='station_names' if is_text else 'station_directions';m.id=i
                        m.type=Marker.TEXT_VIEW_FACING if is_text else Marker.ARROW;m.action=Marker.ADD
                        m.pose=message(value['pose'],node).pose;m.pose.position.z=.55 if is_text else .08
                        m.scale.x=.45;m.scale.y=.07;m.scale.z=.20 if is_text else .07
                        m.color.r=1.;m.color.g=.65;m.color.b=.08;m.color.a=1.;m.text=name
                        markers.markers.append(m)
                label,color=navigation_display(node.navigation_status,node.recovery_state)
                pose=node.pose()
                if label and pose is not None:
                    m=Marker();m.header.frame_id='map';m.header.stamp=node.get_clock().now().to_msg()
                    m.ns='navigation_status';m.id=0;m.type=Marker.TEXT_VIEW_FACING;m.action=Marker.ADD
                    m.pose=message(pose,node).pose;m.pose.position.z=1.6;m.scale.z=.18
                    m.color.r,m.color.g,m.color.b=color;m.color.a=1.;m.text=label
                    markers.markers.append(m)
                marker_pub.publish(markers)
            node.create_timer(1.,tick)
            node.get_logger().info('标定点显示已启动：'+str(store.path))
            while not stopped[0] and rclpy.ok():rclpy.spin_once(node,timeout_sec=.1)
            return
        if not wait(node.session_ready,8):raise ValueError('未找到与当前地图匹配的导航会话；先启动导航，仿真操作需加 --simulation')
        if args.command=='teach':
            print('在RViz点击 Mark Station，拖出位置和朝向；此操作不会启动导航。',flush=True)
            if not wait(lambda:node.selected is not None,120):raise ValueError('120秒内没有收到标定点')
            store.save(args.name,node.selected,args.replace,'rviz_mark_station')
            print('已保存：'+args.name+' → '+str(store.path));return
        if args.command=='capture':
            stable=[None]
            def standing():
                ready=node.pose() is not None and node.velocity and math.hypot(*node.velocity[:2])<.02 and abs(node.velocity[2])<.03
                if not ready:stable[0]=None
                elif stable[0] is None:stable[0]=time.monotonic()
                return ready and time.monotonic()-stable[0]>=.8
            if not wait(standing,15):raise ValueError('未获得新鲜定位和持续停稳状态，未保存')
            store.save(args.name,node.pose(),args.replace,'localized_base_footprint')
            print('已保存当前脚下导航中心：'+args.name);return
        # One dispatcher per map; ordinary Nav2 recovery owns all motion.
        if node.session.get('mode')=='dry_run':
            print('当前导航为 dry_run，只计算指令；实机行走需要启动 navigation enable_motion:=true。',flush=True)
        lock=getattr(args,'control_lock',store.path.parent/'.station_run.lock').open('a')
        try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:raise ValueError('已有标定点任务正在执行')
        points=store.load()['points']
        for name in args.names:
            if name not in points:raise ValueError('未保存的点名：'+name)
            store.validate_location(points[name]['pose'])
        client=ActionClient(node,NavigateToPose,'/navigate_to_pose')
        requests=node.create_publisher(String,REQUEST,history)
        lifecycle=node.create_client(GetState,'/bt_navigator/get_state')
        if not wait(lambda:client.server_is_ready() and lifecycle.service_is_ready() and node.pose() is not None,30):
            raise ValueError('导航或定位尚未就绪')
        # Action services exist during configuration; only ACTIVE accepts goals.
        active=False;deadline=time.monotonic()+30
        while not active and time.monotonic()<deadline:
            state=lifecycle.call_async(GetState.Request())
            active=wait(state.done,2) and state.result() is not None and state.result().current_state.id==3
            if not active:wait(lambda:False,.3)
        if not active:raise ValueError('Nav2尚未激活，未发送目标')
        wait(lambda:False,.4)
        if any(s in (1,2,3) for s in node.statuses.values()):raise ValueError('已有目标在执行，先取消或等待完成')
        for repetition in range(args.repeat):
            for name in args.names:
                if not node.session_ready() or store.fingerprint()!=store.identity:raise ValueError('会话或地图已改变，停止后续目标')
                if not wait(lambda:node.pose() is not None,20,monitor_session=True):raise ValueError('定位尚未恢复，停止后续目标')
                if any(s in (1,2,3) for s in node.statuses.values()):raise ValueError('出现其他活动目标，停止后续目标')
                pose=checked_pose(points[name]['pose']);identifier=uuid.uuid4()
                goal=NavigateToPose.Goal();goal.pose=message(pose,node)
                record=dict(goal_id=identifier.hex,name=name,pose=pose,map_sha256=store.identity,
                            frame_id='map',stamp=node.get_clock().now().nanoseconds*1e-9,cycle=repetition+1)
                requests.publish(String(data=json.dumps(record,ensure_ascii=False)))
                pending_id=identifier
                future=client.send_goal_async(goal,goal_uuid=UUID(uuid=list(identifier.bytes)));pending_goal=future
                if not wait(future.done,8):raise RuntimeError('Nav2未确认目标是否接受，请在RViz核对任务状态')
                handle=future.result();pending_goal=None;pending_id=None
                if not handle.accepted:handle=None;raise RuntimeError('Nav2拒绝了标定点目标')
                requests.publish(String(data=json.dumps(record,ensure_ascii=False)))
                result=handle.get_result_async()
                print(f'第{repetition+1}/{args.repeat}轮 → {name}，等待位置、朝向和停稳确认',flush=True)
                if not wait(result.done,args.timeout or 86400*7,monitor_session=True):raise RuntimeError('达到本次任务时限，取消当前目标')
                status=result.result().status;handle=None
                if status!=4:raise RuntimeError(f'{name} 未完成（Action状态{status}），未继续下一目标')
                print('已到达：'+name,flush=True)
                wait(lambda:False,args.pause)
        print('标定点序列完成；误差见本轮导航评价报告。')
    finally:
        if pending_goal is not None:
            until=time.monotonic()+2
            while not pending_goal.done() and time.monotonic()<until and rclpy.ok():rclpy.spin_once(node,timeout_sec=.05)
            if pending_goal.done() and not pending_goal.exception():handle=pending_goal.result()
            elif pending_id is not None:
                from action_msgs.srv import CancelGoal
                cancel_client=node.create_client(CancelGoal,'/navigate_to_pose/_action/cancel_goal')
                if cancel_client.wait_for_service(timeout_sec=1.):
                    request=CancelGoal.Request();request.goal_info.goal_id.uuid=list(pending_id.bytes)
                    future=cancel_client.call_async(request);until=time.monotonic()+2
                    while not future.done() and time.monotonic()<until and rclpy.ok():rclpy.spin_once(node,timeout_sec=.05)
                print('目标接受应答缺失，已尝试按UUID取消；请在RViz核对任务状态。',file=sys.stderr)
        if handle is not None and handle.accepted:
            cancel=handle.cancel_goal_async();until=time.monotonic()+3
            while not cancel.done() and time.monotonic()<until and rclpy.ok():rclpy.spin_once(node,timeout_sec=.05)
            if not cancel.done():print('取消请求未获确认，请在RViz核对当前任务。',file=sys.stderr)
        if lock:lock.close()
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


def main():
    parser=argparse.ArgumentParser(description='保存并重复访问地图标定点；使用Nav2完整导航与停车保护')
    parser.add_argument('--simulation',action='store_true',help='连接当前域84仿真；实机不加此选项')
    parser.add_argument('--config',type=Path)
    parser.add_argument('--map-yaml',type=Path)
    parser.add_argument('--use-sim-time',action='store_true',help=argparse.SUPPRESS)
    parser.add_argument('--motion-mode',default='dry_run',choices=('dry_run','hardware','simulation'),help=argparse.SUPPRESS)
    sub=parser.add_subparsers(dest='command',required=True)
    sub.add_parser('list',help='列出当前地图的点名、位置与朝向')
    for command in ('teach','capture','set'):
        p=sub.add_parser(command,help={'teach':'在RViz标定位置和朝向','capture':'保存机器人当前定位位置和朝向','set':'直接输入地图坐标'}[command])
        p.add_argument('name');p.add_argument('--replace',action='store_true')
        if command=='set':p.add_argument('pose',nargs=3,type=float,metavar='VALUE',help='依次为 X米、Y米、朝向度数')
    p=sub.add_parser('go',help='依次到达标定点，等待成功后再去下一个')
    p.add_argument('names',nargs='+');p.add_argument('--repeat',type=int,default=1)
    p.add_argument('--pause',type=float,default=2,help='每次到达后等待秒数，默认2')
    p.add_argument('--timeout',type=float,default=0,help='单点墙钟时限，0沿用导航等待策略')
    sub.add_parser('serve',help='由launch自动启动的标定点与轨迹显示节点')
    args=parser.parse_args()
    if args.command=='go' and (not 1<=args.repeat<=100 or args.repeat*len(args.names)>500 or
            not math.isfinite(args.pause) or not 1<=args.pause<=3600 or not math.isfinite(args.timeout) or args.timeout<0):
        parser.error('重复次数1～100，总目标最多500；停留1～3600秒；时限为非负有限数')
    config,store=resolve(args)
    if args.command=='list':
        for name,value in store.load()['points'].items():
            x,y,yaw=value['pose'];print(f'{name}: x={x:.3f} m, y={y:.3f} m, 朝向={math.degrees(yaw):.1f}°')
        print('保存位置：'+str(store.path));return
    if args.command=='set':
        x,y,yaw=args.pose;store.save(args.name,[x,y,math.radians(yaw)],args.replace)
        print('已保存：'+args.name);return
    run_ros(args,config,store)


if __name__=='__main__':
    try:main()
    except (KeyboardInterrupt,InterruptedError):sys.exit(130)
    except (OSError,ValueError,RuntimeError,KeyError,yaml.YAMLError) as error:sys.exit(str(error))
