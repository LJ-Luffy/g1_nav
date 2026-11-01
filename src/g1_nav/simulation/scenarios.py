#!/usr/bin/env python3
"""Repeatable navigation goals in an already isolated simulation, never SDK.

Goals use Nav2's /goal_pose entrance, just like RViz. The ordinary evaluator
records all positions, timing, truth and speeds; this runner only records the
case and Action outcomes. No parallel velocity controller is introduced.
"""
import argparse
import fcntl
import json
import math
import os
from pathlib import Path
import signal
import sys
import time

from g1_nav.simulation.scenes.lab_scene import get_scene

CASES={'basic':'基础定点到达','workstations':'工作台靠近','patrol':'跨区域巡检'}


def targets(scene, case):
    if case not in CASES:raise ValueError('未知测试：'+case)
    if scene['name']=='305':
        from g1_nav.simulation.scenes.scanned_lab import load_manifest
        if case=='workstations':raise ValueError('305工位尚未人工标定，请使用 points --simulation teach')
        return load_manifest()['test_targets']+[dict(name='返回起点',pose=scene['start'])]
    if case=='workstations':return scene['stations']+[dict(name='返回起点',pose=scene['start'])]
    if scene['name']=='normal':
        points=([(9.4,3.3,math.pi/2),(2.7,6.7,-.37),(8.7,7.2,-math.pi)] if case=='basic' else
                [(9.4,3.3,math.pi/2),(9.5,7.3,math.pi),(2.65,8.8,math.pi),(2.,2.,0.)])
    else:
        points=([(6.6,4.,0.),(12.,6.4,math.pi/2),(20.,10.5,math.pi)] if case=='basic' else
                [(6.6,5.5,0.),(13.5,10.5,0.),(21.,10.5,math.pi),(18.,5.,math.pi),(2.,2.,0.)])
    return [dict(name=f'{CASES[case]} {i}',pose=p) for i,p in enumerate(points,1)]


def active_simulation(marker=None,require_scene_map=True):
    marker=Path(marker) if marker is not None else Path.home()/'.cache/g1_nav/simulation/active.json'
    if not marker.is_file():raise ValueError('先启动 simulation 导航，再运行 simulation route')
    state=json.loads(marker.read_text());pid=int(state['pid'])
    if state.get('task')!='navigation' or state.get('backend') not in ('gazebo','mujoco'):
        raise ValueError('请先启动 Gazebo/MuJoCo 导航')
    if require_scene_map and state.get('map_source')!='scene':
        raise ValueError('几何坐标模板只用于显式 map_source:=scene 对照；SLAM地图请用 points --simulation go 执行已标定点')
    try:
        live=(state.get('boot_id')==Path('/proc/sys/kernel/random/boot_id').read_text().strip() and
              b'bringup/simulation.launch.py' in Path(f'/proc/{pid}/cmdline').read_bytes())
    except OSError:live=False
    if not live:
        raise ValueError('仿真已退出，请重新启动')
    cache=Path(state['cache']).resolve()
    if cache.parent!=(Path.home()/'.cache/g1_nav/simulation').resolve():raise ValueError('仿真缓存路径不正确')
    return state,cache


def run(case, goal_timeout=180.):
    state,cache=active_simulation()
    lock=(cache/'control.lock').open('a')
    try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:raise ValueError('已有一轮仿真目标测试在运行')
    from g1_nav.simulation.bridge import DDS_URI
    for key in ('FASTRTPS_DEFAULT_PROFILES_FILE','FASTDDS_DEFAULT_PROFILES_FILE','RMW_FASTRTPS_USE_QOS_FROM_XML'):
        os.environ.pop(key,None)
    os.environ.update(ROS_DOMAIN_ID='84',ROS_LOCALHOST_ONLY='1',RMW_IMPLEMENTATION='rmw_cyclonedds_cpp',CYCLONEDDS_URI=DDS_URI)
    import rclpy
    from rclpy.parameter import Parameter
    from rclpy.signals import SignalHandlerOptions
    from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy
    from action_msgs.msg import GoalStatusArray
    from action_msgs.srv import CancelGoal
    from geometry_msgs.msg import PoseStamped
    from lifecycle_msgs.srv import GetState
    from std_msgs.msg import String
    stopping=[False]
    def stop(*_):stopping[0]=True
    signal.signal(signal.SIGINT,stop);signal.signal(signal.SIGTERM,stop)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node=rclpy.create_node('simulation_test_case',parameter_overrides=[Parameter('use_sim_time',value=True)])
    statuses={};localized=dict(healthy=False,received=-math.inf);active=None;results=[];error=None
    def on_status(msg):
        for item in msg.status_list:statuses[bytes(item.goal_info.goal_id.uuid).hex()]=item.status
    def on_localization(msg):
        try:
            value=json.loads(msg.data)
            localized['healthy']=value.get('state')=='matched' or (value.get('source')=='simulation' and value.get('healthy') is True)
            localized['received']=time.monotonic()
        except (ValueError,TypeError):localized['healthy']=False
    def localization_fresh():return localized['healthy'] and time.monotonic()-localized['received']<=2.5
    node.create_subscription(GoalStatusArray,'/navigate_to_pose/_action/status',on_status,
                             QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(String,'/localization_status',on_localization,qos_profile_sensor_data)
    pub=node.create_publisher(PoseStamped,'/goal_pose',1)
    lifecycle=node.create_client(GetState,'/bt_navigator/get_state')
    cancel=node.create_client(CancelGoal,'/navigate_to_pose/_action/cancel_goal')
    def wait(predicate,seconds):
        end=time.monotonic()+seconds
        while rclpy.ok() and not stopping[0] and time.monotonic()<end:
            if predicate():return True
            os.kill(int(state['pid']),0)
            rclpy.spin_once(node,timeout_sec=.05)
        return predicate()
    try:
        node.get_logger().info('等待定位与导航激活；本轮测试：'+CASES[case])
        if not wait(lambda:localization_fresh() and lifecycle.service_is_ready() and pub.get_subscription_count()>0,90):
            raise RuntimeError('定位、Nav2 或目标接收端没有就绪')
        activated=False;deadline=time.monotonic()+45
        while not stopping[0] and time.monotonic()<deadline:
            request=lifecycle.call_async(GetState.Request())
            if wait(request.done,2) and request.result().current_state.id==3:
                activated=True;break
            wait(lambda:False,.25)
        if not activated:raise RuntimeError('Nav2 在启动等待时限内未激活')
        if not wait(localization_fresh,10):raise RuntimeError('定位状态已过时，未发送测试目标')
        if any(value in (1,2,3) for value in statuses.values()):raise RuntimeError('已有导航目标在执行；测试不会抢占它')
        for item in targets(get_scene(state['scene']),case):
            if stopping[0]:raise InterruptedError('测试被中断')
            x,y,yaw=item['pose'];message=PoseStamped()
            message.header.frame_id='map';message.header.stamp=node.get_clock().now().to_msg()
            message.pose.position.x=float(x);message.pose.position.y=float(y)
            message.pose.orientation.z=math.sin(yaw/2);message.pose.orientation.w=math.cos(yaw/2)
            before=set(statuses);start=time.monotonic();pub.publish(message)
            node.get_logger().info(f"目标 {len(results)+1} {item['name']}：({x:.2f}, {y:.2f}), {math.degrees(yaw):.1f}°")
            if not wait(lambda:bool(set(statuses)-before),8):raise RuntimeError('目标没有被导航系统接受')
            new=set(statuses)-before
            if len(new)!=1:raise RuntimeError('出现了其他客户端的新目标，停止自动测试')
            active=new.pop()
            ended=wait(lambda:statuses.get(active) in (4,5,6),goal_timeout)
            interrupted=stopping[0] or not rclpy.ok()
            results.append(dict(name=item['name'],pose=item['pose'],goal_id=active,action_status=statuses.get(active),
                                wall_seconds=round(time.monotonic()-start,3),timed_out=not ended and not interrupted,
                                interrupted=interrupted))
            if interrupted:raise InterruptedError('测试被中断（退出仿真或停止序列）')
            if not ended:raise RuntimeError('测试目标超过单点墙钟时限；取消本测试目标，不修改导航的等待策略')
            if statuses[active]!=4:raise RuntimeError('目标未成功，保留现场并结束本轮测试')
            active=None
            wait(lambda:False,2.)  # Let the normal stationary/truth evaluation finish.
        node.get_logger().info(f'{CASES[case]}：{len(results)} 个目标执行完成。真实精度和碰撞情况以评价报告为准。')
    except (RuntimeError,InterruptedError,OSError) as exc:
        error=str(exc)
        if isinstance(exc,InterruptedError):node.get_logger().warning(error)
        else:node.get_logger().error(error)
    finally:
        if active and statuses.get(active) in (1,2,3) and cancel.service_is_ready():
            request=CancelGoal.Request();request.goal_info.goal_id.uuid=list(bytes.fromhex(active))
            future=cancel.call_async(request);deadline=time.monotonic()+2.
            while not future.done() and time.monotonic()<deadline and rclpy.ok():rclpy.spin_once(node,timeout_sec=.05)
        summary=dict(case=case,label=CASES[case],scene=state['scene'],backend=state['backend'],
                     action_sequence_completed=error is None,results=results,error=error)
        (cache/'scenario_results.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2))
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
        lock.close()
    return 0 if error is None else 2


if __name__=='__main__':
    parser=argparse.ArgumentParser(description='当前仿真中执行固定目标序列；不连接实体机器人')
    parser.add_argument('case',choices=CASES,default='basic',nargs='?')
    parser.add_argument('--goal-timeout',type=float,default=180.,help='每个测试目标的墙钟上限，秒；不是导航参数')
    args=parser.parse_args()
    if not math.isfinite(args.goal_timeout) or not 10<=args.goal_timeout<=600:parser.error('单点时限应为10～600秒')
    try:sys.exit(run(args.case,args.goal_timeout))
    except (OSError,ValueError,KeyError) as error:parser.exit(2,str(error)+'\n')
