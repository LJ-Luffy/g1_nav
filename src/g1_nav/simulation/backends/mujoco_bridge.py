#!/usr/bin/env python3
"""Actual floating-base G1 physics and joint policy, isolated to ROS domain 84.

JointState/IMU/lidar are measured from this model. No analytic joint animation,
base velocity setter, balance tether, pose correction or Unitree SDK is used.
"""
from g1_nav.paths import ROOT
import argparse
from array import array
import json
import math
import multiprocessing
import os
import signal
import sys
import time
from pathlib import Path
import mujoco
import numpy as np
import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult
from rosgraph_msgs.msg import Clock
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState, PointCloud2, PointField
from std_msgs.msg import String
from scipy.spatial.transform import Rotation
import yaml

from g1_nav.simulation.backends.locomotion import JointPolicy
from g1_nav.simulation.robot import SENSOR_MODEL
from g1_nav.simulation.scenes.scene import get_scene
from g1_nav.robot.unitree_joint_state_bridge import load_profile


class TrialFailure(RuntimeError):
    """An observed physical failure that ends the simulation."""


def stamp(seconds):
    from builtin_interfaces.msg import Time
    ns=round(seconds*1e9)
    return Time(sec=ns//1000000000,nanosec=ns%1000000000)


def render_scene(cache, state, state_lock, stopped):
    """Render measured snapshots in a separate process, never block physics.

    MuJoCo's passive viewer can wait for OpenGL/vsync. Independent model/data
    keep those waits outside control/IMU/lidar updates and prevent the viewer
    from applying forces to the robot.
    """
    from mujoco import viewer
    os.nice(10)  # Sensor/control processes get CPU before the observation window.
    binary=cache/'mujoco_visual.mjb'
    model=mujoco.MjModel.from_binary_path(str(binary))
    binary.unlink()  # Loaded eagerly; do not retain a 273 MiB copy per run.
    data=mujoco.MjData(model)
    flags=mujoco.mjtState.mjSTATE_INTEGRATION
    with state_lock: initial=np.array(state[:])
    mujoco.mj_setState(model,data,initial,flags);mujoco.mj_forward(model,data)
    scene=get_scene(json.loads((cache/'simulation.json').read_text())['scene'])
    from g1_nav.simulation.rendering.display import apply_mujoco_cutaway
    apply_mujoco_cutaway(model, scene['name'])
    mode={'value':'follow'}
    def keypress(key):
        if key in (ord('F'),ord('f')):mode['value']='follow'
        elif key in (ord('O'),ord('o')):mode['value']='overview'
    selected=None
    try:
        with viewer.launch_passive(model,data,key_callback=keypress) as window:
            # Hide proxies only in this viewer. Physics and mj_multiRay keep
            # their original masks; an invisible ray blind spot is not added.
            window.opt.geomgroup[0]=0;window.opt.geomgroup[1]=0;window.opt.geomgroup[2]=1
            free=np.flatnonzero(model.jnt_type==mujoco.mjtJoint.mjJNT_FREE)
            track_body=int(model.jnt_bodyid[free[0]])
            while not stopped.is_set() and window.is_running():
                started=time.monotonic()
                with state_lock: snapshot=np.array(state[:])
                with window.lock():
                    mujoco.mj_setState(model,data,snapshot,flags)
                    # This private data is displayed, never used by physics,
                    # sensors or contact diagnostics. Update only transforms
                    # and subtree COM needed by the tracking camera.
                    mujoco.mj_kinematics(model,data)
                    mujoco.mj_comPos(model,data)
                    mujoco.mj_camlight(model,data)
                    if selected!=mode['value']:
                        selected=mode['value']
                        if selected=='follow':
                            window.cam.type=mujoco.mjtCamera.mjCAMERA_TRACKING;window.cam.trackbodyid=track_body
                            window.cam.lookat[:]=data.subtree_com[track_body]
                            window.cam.distance=6.;window.cam.elevation=-32.;window.cam.azimuth=-110.
                        else:
                            window.cam.type=mujoco.mjtCamera.mjCAMERA_FREE
                            window.cam.lookat[:]=[*scene.get('view_center',[scene['width']/2,scene['height']/2]),.4]
                            window.cam.distance=max(scene['width'],scene['height'])*1.25
                            window.cam.elevation=-65.;window.cam.azimuth=-90.
                window.sync()
                # Display target is 30 fps for every scene. Physics and policy
                # retain their independent simulation-time frequencies.
                stopped.wait(max(0.,1/30-(time.monotonic()-started)))
    except KeyboardInterrupt:
        pass
    finally:
        stopped.set()


class Simulation(Node):
    def __init__(self, cache, shutdown_requested=None, arm_output_dir=None):
        super().__init__('g1_mujoco_simulation')
        self.shutdown_requested=shutdown_requested if shutdown_requested is not None else [False]
        if os.getenv('ROS_DOMAIN_ID')!='84' or not self.get_parameter('use_sim_time').value:
            raise RuntimeError('MuJoCo只允许通信域84和仿真时钟，不连接实机')
        self.hardware=yaml.safe_load((cache/'config/hardware.yaml').read_text())
        self.metadata=json.loads((cache/'simulation.json').read_text())
        self.scene=get_scene(self.metadata['scene'])
        self.profile=load_profile(ROOT/'config/robot_models.yaml','g1_29dof_rev_1_0')
        self.names=[joint['name'] for joint in self.profile['joints']]
        self.model=mujoco.MjModel.from_binary_path(str(cache/'mujoco_physics.mjb'))
        self.data=mujoco.MjData(self.model)
        # The published joystick policy switches its phase off below norm .1.
        # Nav2 legitimately requests smaller final corrections. Interpolate
        # this observation continuously instead of increasing approved speeds
        # or alternating between full walking and standing at that threshold.
        self.arms = None
        self.arm_command = None
        spawn_height = self.profile['base_to_root_xyz'][2] + .01
        if self.metadata.get('locomotion') == 'gr00t_decoupled':
            from g1_nav.arms.motion import load_config
            from g1_nav.simulation.backends.decoupled import DecoupledPolicy, HEIGHT
            arm_config = load_config()
            self.policy = DecoupledPolicy(self.model, self.data, self.names,
                                          np.tile(arm_config['kp'], 2), np.tile(arm_config['kd'], 2))
            self.policy_name = 'GR00T Decoupled WBC'
            spawn_height = HEIGHT
            if arm_output_dir is not None:
                from g1_nav.arms.service import ArmExperiment
                self.arms = ArmExperiment(self, cache / 'arm_demo.lock', arm_output_dir, 'simulation', arm_config)
        else:
            self.policy = JointPolicy(self.model, self.data, self.names, smooth_gait=True)
            self.policy_name = 'Unitree G1-29DOF velocity policy'
        self.data.qpos[:3]=[*self.scene['start'][:2],spawn_height]
        yaw=self.scene['start'][2];self.data.qpos[3:7]=[math.cos(yaw/2),0,0,math.sin(yaw/2)]
        mujoco.mj_forward(self.model,self.data)
        self.sdk_order=np.argsort(self.policy.ids)
        self.command=np.zeros(3);self.command_at=-math.inf
        self.create_subscription(Twist,'/simulation/drive',self.on_command,1)
        self.clock_pub=self.create_publisher(Clock,'/clock',1)
        self.odom_pub=self.create_publisher(Odometry,'/simulation/odometry',1)
        self.joint_pub=self.create_publisher(JointState,'/simulation/joint_states',1)
        self.imu_pub=self.create_publisher(Imu,'/simulation/imu',5)
        self.cloud_pub=self.create_publisher(PointCloud2,'/simulation/lidar/points',1)
        from rclpy.qos import QoSProfile, DurabilityPolicy
        self.status_pub=self.create_publisher(String,'/simulation/locomotion_status',
            QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.rng=np.random.default_rng(42)
        self.feet=[mujoco.mj_name2id(self.model,mujoco.mjtObj.mjOBJ_BODY,side+'_ankle_roll_link') for side in ('left','right')]
        self.floor_geoms = {i for i in range(self.model.ngeom) if (mujoco.mj_id2name(
            self.model, mujoco.mjtObj.mjOBJ_GEOM, i) or '').startswith('floor_')}
        self.lidar_site=mujoco.mj_name2id(self.model,mujoco.mjtObj.mjOBJ_SITE,'simulation_lidar')
        if self.lidar_site<0:
            raise ValueError('仿真模型缺少躯干雷达安装点，请重新启动以生成模型')
        h=np.linspace(-math.pi,math.pi,SENSOR_MODEL['horizontal_samples'])
        v=np.linspace(math.radians(SENSOR_MODEL['vertical_min_deg']),math.radians(SENSOR_MODEL['vertical_max_deg']),SENSOR_MODEL['vertical_samples'])
        hh,vv=np.meshgrid(h,v)
        self.rays=np.ascontiguousarray(np.stack([np.cos(vv)*np.cos(hh),np.cos(vv)*np.sin(hh),np.sin(vv)],axis=-1).reshape(-1,3))
        self.distances=np.empty(len(self.rays));self.geom_ids=np.empty(len(self.rays),dtype=np.int32)
        # The optical origin lies inside the URDF head's closed convex collision
        # proxy. Physics ray casting would otherwise hit that proxy in EVERY
        # direction at 2.5--7.8 cm and return no environmental scan. Mask only
        # that housing from lidar rays; retain its physical collision and all
        # other robot/body returns. Visual head geometry remains unchanged.
        for gid in range(self.model.ngeom):
            name=mujoco.mj_id2name(self.model,mujoco.mjtObj.mjOBJ_GEOM,gid) or ''
            if name=='head_collision' or name.startswith('head_link_collision_'): self.model.geom_group[gid]=3
        self.ray_groups=np.array([1,1,0,0,0,0],dtype=np.uint8)
        raw=yaml.safe_load((cache/'config/generated/fastlio.yaml').read_text())
        self.raw_range=float(raw['/**']['ros__parameters']['mapping']['det_range'])
        self.gyro=self.model.sensor_adr[mujoco.mj_name2id(self.model,mujoco.mjtObj.mjOBJ_SENSOR,'simulation_gyro')]
        self.accel=self.model.sensor_adr[mujoco.mj_name2id(self.model,mujoco.mjtObj.mjOBJ_SENSOR,'simulation_accel')]
        self.people={}
        for person in self.scene['people']:
            body=mujoco.mj_name2id(self.model,mujoco.mjtObj.mjOBJ_BODY,person['name'])
            if body<0: continue  # Quiet mapping omits people entirely.
            item=dict(mocap=int(self.model.body_mocapid[body]),command=np.zeros(3),received=-math.inf)
            item['publisher']=self.create_publisher(Odometry,'/simulation/'+person['name']+'/odometry',1)
            self.create_subscription(Twist,'/simulation/'+person['name']+'/cmd_vel',
                lambda msg,p=item:self.on_person(p,msg),1)
            self.people[person['name']]=item
        self.declare_parameter('obstacle_pose','')
        self.add_on_set_parameters_callback(self.on_parameters)
        self.wall_start=time.monotonic();self.last_rate_wall=self.wall_start;self.last_rate_sim=0.
        self.last_status_sim=-math.inf
        self.get_logger().info(f'MuJoCo：{self.policy_name}，物理 1000 Hz，策略 50 Hz')

    def on_command(self,msg):
        command=np.array([msg.linear.x,msg.linear.y,msg.angular.z])
        if np.all(np.isfinite(command)):
            self.command=command;self.command_at=self.data.time

    def on_person(self,person,msg):
        values=np.array([msg.linear.x,msg.linear.y,msg.angular.z])
        if np.all(np.isfinite(values)) and np.linalg.norm(values[:2])<1.5 and abs(values[2])<=1.5:
            person['command']=values;person['received']=self.data.time

    def on_parameters(self,params):
        for parameter in params:
            if parameter.name!='obstacle_pose': continue
            try:
                info=json.loads(parameter.value)
                if info['name'] not in ('chair','cart','person_1','person_2','person_3','mobile_robot'): raise ValueError('只允许移动测试障碍')
                body=mujoco.mj_name2id(self.model,mujoco.mjtObj.mjOBJ_BODY,info['name'])
                if body<0: raise ValueError('当前场景没有此障碍')
                mid=int(self.model.body_mocapid[body])
                if mid<0: raise ValueError('此物体不能移动')
                xy=np.array([info['x'],info['y']],dtype=float)
                if not np.all(np.isfinite(xy)) or not np.all(np.abs(xy)<=30): raise ValueError('坐标无效')
                self.data.mocap_pos[mid,:2]=xy;mujoco.mj_forward(self.model,self.data)
            except (KeyError,TypeError,ValueError) as error:
                return SetParametersResult(successful=False,reason=str(error))
        return SetParametersResult(successful=True)

    def publish_imu(self):
        msg=Imu();msg.header.stamp=stamp(self.data.time);msg.header.frame_id='body'
        gyro=self.data.sensordata[self.gyro:self.gyro+3]+self.rng.normal(0,SENSOR_MODEL['gyro_sigma_rps'],3)
        accel=self.data.sensordata[self.accel:self.accel+3]+self.rng.normal(0,SENSOR_MODEL['accel_sigma_mps2'],3)
        msg.angular_velocity.x,msg.angular_velocity.y,msg.angular_velocity.z=map(float,gyro)
        msg.linear_acceleration.x,msg.linear_acceleration.y,msg.linear_acceleration.z=map(float,accel)
        msg.orientation_covariance[0]=-1.
        for i in (0,4,8):
            msg.angular_velocity_covariance[i]=SENSOR_MODEL['gyro_sigma_rps']**2
            msg.linear_acceleration_covariance[i]=SENSOR_MODEL['accel_sigma_mps2']**2
        self.imu_pub.publish(msg)

    def publish_cloud(self):
        lidar_rotation=self.data.site_xmat[self.lidar_site].reshape(3,3)
        origin=np.ascontiguousarray(self.data.site_xpos[self.lidar_site])
        vectors=np.ascontiguousarray(self.rays@lidar_rotation.T).ravel()
        mujoco.mj_multiRay(self.model,self.data,origin,vectors,self.ray_groups,1,-1,
                          self.geom_ids,self.distances,len(self.rays),self.raw_range)
        distances=self.distances+self.rng.normal(0,SENSOR_MODEL['range_sigma_m'],len(self.rays))
        valid=(self.distances>=.1)&(self.distances<=self.raw_range)
        points=(self.rays*distances[:,None]).astype('<f4');points[~valid]=np.nan
        cloud=PointCloud2();cloud.header.frame_id='livox_frame';cloud.header.stamp=stamp(self.data.time)
        cloud.height=SENSOR_MODEL['vertical_samples'];cloud.width=SENSOR_MODEL['horizontal_samples']
        cloud.fields=[PointField(name=name,offset=i*4,datatype=PointField.FLOAT32,count=1) for i,name in enumerate(('x','y','z'))]
        # ROS's typed-array path copies the same bytes in C. Passing bytes
        # instead checks every byte twice in Python for every 50 Hz packet.
        cloud.point_step=12;cloud.row_step=12*cloud.width;cloud.is_dense=False;cloud.data=array('B',points.tobytes())
        self.cloud_pub.publish(cloud)

    def publish_state(self):
        d=self.data;q=d.qpos[3:7];rotation=Rotation.from_quat([q[1],q[2],q[3],q[0]])
        offset=-np.array(self.profile['base_to_root_xyz']);world_offset=rotation.apply(offset)
        position=d.qpos[:3]+world_offset
        # MuJoCo free-joint linear velocity is world expressed; angular velocity
        # is body expressed. Include the nominal base-origin lever arm.
        linear=rotation.inv().apply(d.qvel[:3])+np.cross(d.qvel[3:6],offset)
        odom=Odometry();odom.header.stamp=stamp(d.time);odom.header.frame_id='world';odom.child_frame_id='base_link'
        odom.pose.pose.position.x,odom.pose.pose.position.y,odom.pose.pose.position.z=map(float,position)
        odom.pose.pose.orientation.w,odom.pose.pose.orientation.x,odom.pose.pose.orientation.y,odom.pose.pose.orientation.z=map(float,q)
        odom.twist.twist.linear.x,odom.twist.twist.linear.y,odom.twist.twist.linear.z=map(float,linear)
        odom.twist.twist.angular.x,odom.twist.twist.angular.y,odom.twist.twist.angular.z=map(float,d.qvel[3:6])
        self.odom_pub.publish(odom)
        joints=JointState();joints.header=odom.header;joints.name=self.names
        joints.position=d.qpos[self.policy.qidx][self.sdk_order].tolist()
        joints.velocity=d.qvel[self.policy.vidx][self.sdk_order].tolist()
        joints.effort=d.qfrc_actuator[self.policy.vidx][self.sdk_order].tolist()
        self.joint_pub.publish(joints)
        obstacle_contacts={}
        contact_links=[]
        for contact in d.contact[:d.ncon]:
            for gid in (contact.geom1,contact.geom2):
                if self.model.geom_group[gid]!=0: continue
                name=mujoco.mj_id2name(self.model,mujoco.mjtObj.mjOBJ_GEOM,int(gid)) or ''
                if not name.startswith('floor_') and contact.dist<0:
                    obstacle_contacts[name]=obstacle_contacts.get(name,0)+1
                    other=contact.geom2 if gid==contact.geom1 else contact.geom1
                    link=mujoco.mj_id2name(self.model,mujoco.mjtObj.mjOBJ_BODY,
                        int(self.model.geom_bodyid[other])) or 'unknown'
                    contact_links.append(dict(obstacle=name,robot_link=link))
        # Diagnostics need 10 Hz, while actual joint/pose feedback remains
        # 50 Hz and contact failure is checked on EVERY state update.
        collision=d.time>=2. and bool(obstacle_contacts)
        if obstacle_contacts or d.time-self.last_status_sim>=.099:
            self.status_pub.publish(String(data=json.dumps(dict(ready=d.time>=2.,failed=collision,
                reason=('pedestrian_contact' if any(name.startswith('person_') for name in obstacle_contacts)
                        else 'obstacle_contact') if collision else '',source=self.policy_name,
                policy_steps=self.policy.steps,pelvis_z=float(d.qpos[2]),motor_torque_max_nm=float(np.max(np.abs(d.ctrl))),
                contacts=int(d.ncon),foot_body_height_m=[float(d.xpos[foot,2]) for foot in self.feet],
                obstacle_contacts=obstacle_contacts,
                contact_links=contact_links,
                real_time_factor=d.time/max(.001,time.monotonic()-self.wall_start)))))
            self.last_status_sim=d.time
        # Contact remains a failed trial in the recorder, but physics and Nav2
        # continue so the same recovery can leave it. A fall still terminates
        # the simulation. No person/robot is frozen or teleported to recover.
        for person in self.people.values():
            msg=Odometry();msg.header=odom.header;msg.child_frame_id='person'
            msg.pose.pose.position.x,msg.pose.pose.position.y,msg.pose.pose.position.z=map(float,d.mocap_pos[person['mocap']])
            q=d.mocap_quat[person['mocap']]
            msg.pose.pose.orientation.w,msg.pose.pose.orientation.x,msg.pose.pose.orientation.y,msg.pose.pose.orientation.z=map(float,q)
            person['publisher'].publish(msg)

    def arm_sample(self):
        from g1_nav.arms.motion import ArmSample
        data = self.data
        orientation = Rotation.from_quat(data.qpos[[4, 5, 6, 3]])
        grounded = set()
        for item in data.contact[:data.ncon]:
            if item.geom1 in self.floor_geoms:
                grounded.add(self.model.geom_bodyid[item.geom2])
            if item.geom2 in self.floor_geoms:
                grounded.add(self.model.geom_bodyid[item.geom1])
        return ArmSample(data.qpos[self.policy.qidx], data.qvel[self.policy.vidx], orientation.as_matrix(),
                         data.qpos[:2].copy(), data.qvel[[0, 1, 5]], data.xpos[self.feet].copy(),
                         np.array([foot in grounded for foot in self.feet]))

    def simulate(self,gui):
        renderer=None
        if gui:
            context=multiprocessing.get_context('spawn')
            flags=mujoco.mjtState.mjSTATE_INTEGRATION
            snapshot=np.empty(mujoco.mj_stateSize(self.model,flags))
            state=context.RawArray('d',len(snapshot));state_lock=context.Lock();stopped=context.Event()
            mujoco.mj_getState(self.model,self.data,snapshot,flags);state[:]=snapshot
            renderer=context.Process(target=render_scene,
                args=(Path(self.metadata['cache']),state,state_lock,stopped),daemon=True)
            renderer.start()
        step=0;next_wall=time.monotonic();last_snapshot=-math.inf
        try:
            while not self.shutdown_requested[0] and rclpy.ok() and (renderer is None or (renderer.is_alive() and not stopped.is_set())):
                if step%5==0:
                    # /clock (100 Hz), the drive relay (50 wall Hz) and the
                    # people fit within 400 callbacks/s at normal run speed.
                    for _ in range(2): rclpy.spin_once(self,timeout_sec=0.)
                command=self.command if self.data.time-self.command_at<=.25 and self.data.time>=2. else np.zeros(3)
                if step%20==0:
                    if self.arms is not None:
                        self.arm_command = self.arms.update(self.data.time, self.arm_sample(), not np.any(command))
                    self.policy.step(self.data, command)
                if self.arms is None:
                    self.policy.torque(self.data)
                else:
                    self.policy.torque(self.data, self.arm_command)
                for person in self.people.values():
                    if self.data.time-person['received']<=.3:
                        mid=person['mocap'];q=self.data.mocap_quat[mid]
                        yaw=2*math.atan2(q[3],q[0]);vx,vy,wz=person['command']
                        self.data.mocap_pos[mid,:2]+=np.array([vx*math.cos(yaw)-vy*math.sin(yaw),vx*math.sin(yaw)+vy*math.cos(yaw)])*.001
                        yaw+=wz*.001;self.data.mocap_quat[mid]=[math.cos(yaw/2),0,0,math.sin(yaw/2)]
                mujoco.mj_step(self.model,self.data)
                # 100 Hz /clock is enough for the 10/20/50 Hz consumers;
                # acquisition stamps and the 200 Hz IMU remain unchanged.
                if step%10==0:
                    self.clock_pub.publish(Clock(clock=stamp(self.data.time)))
                if step%5==0:
                    if self.data.time>=2. and self.metadata['task']!='walking': self.publish_imu()
                if step%20==0:
                    self.publish_state()
                    if self.data.time>=2. and self.metadata['task']!='walking': self.publish_cloud()
                wall=time.monotonic()
                if wall-self.last_rate_wall>=10.:
                    factor=(self.data.time-self.last_rate_sim)/(wall-self.last_rate_wall)
                    self.get_logger().info(f'MuJoCo 实时倍率 {factor:.2f}×；累计仿真 {self.data.time:.1f} s / 现实 {wall-self.wall_start:.1f} s')
                    self.last_rate_wall=wall;self.last_rate_sim=self.data.time
                if renderer and wall-last_snapshot>=1/30 and state_lock.acquire(False):
                    try:
                        mujoco.mj_getState(self.model,self.data,snapshot,flags);state[:]=snapshot
                        last_snapshot=wall
                    finally: state_lock.release()
                q=self.data.qpos[3:7]
                gravity_z=2*(q[1]*q[1]+q[2]*q[2])-1.
                if self.data.time>.1 and (self.data.qpos[2]<.45 or gravity_z>-math.cos(.8) or not np.all(np.isfinite(self.data.qvel))):
                    self.fail_trial('fallen_or_invalid_state',[])
                step+=1;next_wall+=.001
                delay=next_wall-time.monotonic()
                if delay>0: time.sleep(delay)
                elif delay<-.25:
                    next_wall=time.monotonic()  # Never burn unlimited CPU trying to catch up.
        finally:
            if self.arms is not None and self.arms.active:
                self.arms.terminal, self.arms.message = 'interrupted', '仿真会话结束'
                self.arms.finish(publish=False)
            if self.arms is not None:
                self.arms.close_planner()
            if renderer:
                stopped.set();renderer.join(timeout=3)
                if renderer.is_alive(): renderer.terminate();renderer.join(timeout=2)
            # Native state snapshot for inspecting the actual final posture or
            # contact. One write at exit, no recording work in the step loop.
            flags=mujoco.mjtState.mjSTATE_INTEGRATION
            state=np.empty(mujoco.mj_stateSize(self.model,flags))
            mujoco.mj_getState(self.model,self.data,state,flags)
            np.savez_compressed(Path(self.metadata['cache'])/'final_state.npz',state=state,spec=int(flags))

    def fail_trial(self,reason,contacts):
        # Freeze physics at the actual failure; allow reliable DDS diagnostics
        # to leave the process before launch shuts the navigation down.
        value=String(data=json.dumps(dict(ready=False,failed=True,reason=reason,contact_links=contacts)))
        self.status_pub.publish(value)
        self.get_logger().error('仿真失败：'+value.data)
        until=time.monotonic()+.20
        while not self.shutdown_requested[0] and rclpy.ok() and time.monotonic()<until:
            rclpy.spin_once(self,timeout_sec=.02)
        raise TrialFailure('MuJoCo试验失败：'+value.data)


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--cache',type=Path,required=True);parser.add_argument('--gui',action='store_true')
    parser.add_argument('--arm-output-dir', type=Path)
    args,ros_args=parser.parse_known_args()
    from rclpy.signals import SignalHandlerOptions
    stopping=[False]
    def request_stop(*_):stopping[0]=True
    signal.signal(signal.SIGINT,request_stop);signal.signal(signal.SIGTERM,request_stop)
    rclpy.init(args=ros_args,signal_handler_options=SignalHandlerOptions.NO)
    node=Simulation(args.cache,stopping,args.arm_output_dir)
    try: node.simulate(args.gui)
    except TrialFailure:raise SystemExit(2)
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__=='__main__': main()
