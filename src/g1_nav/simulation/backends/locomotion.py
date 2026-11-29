#!/usr/bin/env python3
"""Pinned G1 joint policy and MuJoCo model; no SDK or robot network code.

Observation/action contract: unitree_rl_mjlab 1425b15f, observation_manager,
joint_actions and unitree_articulation. Policy outputs actuated joint targets.
"""
from g1_nav.paths import ROOT, APP
import argparse
import hashlib
import json
import subprocess
import sys
import urllib.request
import venv
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
import yaml

ASSETS = Path.home()/'.cache/g1_nav/locomotion'
UNITREE_COMMIT = '1425b15f73bd4095f0df53709d7c389c3eb9e790'
REQUIREMENTS = ('numpy==1.24.4', 'onnxruntime==1.20.1', 'mujoco==3.2.7')
CONTROLLERS = ('unitree_29', 'gr00t_decoupled')


def policy_assets():
    manifest = json.loads((APP / 'simulation/assets/policy_assets.json').read_text())
    for name, info in manifest.items():
        path = ASSETS/name
        if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != info['sha256']:
            raise ValueError('缺少或校验失败的步态策略：'+name+'；先运行 bash scripts/start.sh simulation setup')
    if not (ASSETS/'venv/bin/python3').is_file():
        raise ValueError('缺少 MuJoCo 独立环境，先运行 bash scripts/start.sh simulation setup')
    return ASSETS, yaml.safe_load((ASSETS/'deploy.yaml').read_text())


def download_assets(folder, manifest):
    folder.mkdir(parents=True, exist_ok=True)
    for name, info in manifest.items():
        path = folder / name
        if path.is_file() and hashlib.sha256(path.read_bytes()).hexdigest() == info['sha256']:
            continue
        print('下载步态策略：' + name, flush=True)
        with urllib.request.urlopen(info['url'], timeout=45) as response:
            data = response.read()
        if hashlib.sha256(data).hexdigest() != info['sha256']:
            raise ValueError('下载校验失败：' + name)
        temporary = path.with_suffix(path.suffix + '.part')
        temporary.write_bytes(data)
        temporary.replace(path)


def gr00t_assets(install=False):
    manifest = json.loads((APP / 'simulation/assets/gr00t_assets.json').read_text())
    folder = ASSETS / 'gr00t_decoupled'
    if install:
        download_assets(folder, manifest)
    for name, info in manifest.items():
        path = folder / name
        if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != info['sha256']:
            raise ValueError('先运行 bash scripts/start.sh simulation setup --controller gr00t_decoupled')
    return {name: info['sha256'] for name, info in manifest.items() if name.endswith('.onnx')}


def install_assets(controller='unitree_29'):
    """Explicit setup only; startup never downloads executable dependencies."""
    download_assets(ASSETS, json.loads((APP / 'simulation/assets/policy_assets.json').read_text()))
    if controller == 'gr00t_decoupled':
        gr00t_assets(install=True)
    # ROS stays in the system environment; only simulator wheels go in this venv.
    # System pip is already available, so Ubuntu's ensurepip is not required.
    venv.create(ASSETS/'venv', system_site_packages=True, with_pip=False, symlinks=True)
    subprocess.run([str(ASSETS/'venv/bin/python3'), '-m', 'pip', 'install', '--require-virtualenv',
        '--only-binary=:all:', '--disable-pip-version-check', *REQUIREMENTS], check=True, timeout=240)
    print('MuJoCo 关节策略依赖已就绪：'+str(ASSETS), flush=True)


def prepare_model(cache, with_viewer=False):
    import mujoco
    from scipy.spatial.transform import Rotation
    from ament_index_python.packages import get_package_share_directory
    from g1_nav.robot.unitree_joint_state_bridge import load_profile
    from g1_nav.simulation.maps import pose_matrix
    assets, _ = policy_assets()
    hardware = yaml.safe_load((cache/'config/hardware.yaml').read_text())
    profile = load_profile(ROOT/'config/robot_models.yaml', 'g1_29dof_rev_1_0')
    share = Path(get_package_share_directory(profile['description_package']))
    urdf = ET.parse(share/profile['urdf_relative_path']).getroot()
    # The policy's own G1 rev_1_0 collision proxies and rotor inertias are
    # part of its dynamics contract, not interchangeable with arbitrary mesh
    # hulls. Reuse the project's verified matching visual mesh assets.
    document = ET.parse(assets/'robot.xml')
    model = document.getroot()
    model.find('compiler').set('meshdir', str(share/'meshes'))
    names = [item['name'] for item in profile['joints']]
    for joint in model.findall('.//joint'):
        name = joint.get('name','')
        if name not in names: continue
        if 'hip_roll' in name or 'knee' in name: armature=.025101925
        elif 'hip_pitch' in name or 'hip_yaw' in name or name=='waist_yaw_joint': armature=.010177520
        elif 'ankle' in name or name in ('waist_roll_joint','waist_pitch_joint'): armature=2*.003609725
        elif 'wrist_pitch' in name or 'wrist_yaw' in name: armature=.00425
        else: armature=.003609725
        joint.set('armature', str(armature))
    actuator = model.find('actuator')
    if actuator is None: actuator = ET.SubElement(model, 'actuator')
    for joint in urdf.findall('joint'):
        if joint.get('type') == 'revolute':
            effort = joint.find('limit').get('effort')
            ET.SubElement(actuator, 'motor', name=joint.get('name')+'_motor', joint=joint.get('name'),
                          ctrllimited='true', ctrlrange=f'-{effort} {effort}')
    for geom in model.findall('worldbody//geom'):
        visual = geom.get('class') == 'visual'
        geom.set('group', '2' if visual else '1')
        if not visual:
            geom.set('contype', '1');geom.set('conaffinity', '3')
            foot = '_foot' in geom.get('name','')
            geom.set('condim', '3' if foot else '1')
            if foot: geom.set('friction', '.6 .005 .0001')
    option = model.find('option')
    if option is None: option = ET.SubElement(model, 'option')
    option.set('timestep', '.001');option.set('integrator', 'implicitfast')
    visual=model.find('visual')
    if visual is None:visual=ET.SubElement(model,'visual')
    headlight=visual.find('headlight')
    if headlight is None:headlight=ET.SubElement(visual,'headlight')
    headlight.set('ambient','.4 .4 .4');headlight.set('diffuse','.5 .5 .5');headlight.set('specular','.1 .1 .1')
    # Reuse the exact scene collision geometry, not a separately drawn lab.
    worldbody = model.find('worldbody')
    scene = ET.parse(cache/'lab.sdf').getroot().find('world')
    from urllib.parse import urlparse,unquote
    asset=model.find('asset')
    if asset is None:asset=ET.SubElement(model,'asset')
    meshes={}
    ET.SubElement(asset,'texture',name='lab_floor_texture',type='2d',builtin='checker',
                  rgb1='.82 .85 .85',rgb2='.75 .79 .79',width='256',height='256')
    ET.SubElement(asset,'material',name='lab_floor_material',texture='lab_floor_texture',
                  texrepeat='1 1',texuniform='true',reflectance='0')
    for item in scene.findall('model'):
        name = item.get('name');transform = pose_matrix(item.findtext('pose'))
        quat = Rotation.from_matrix(transform[:3, :3]).as_quat()
        attrs = dict(name=name, pos=' '.join(map(str, transform[:3, 3])), quat=' '.join(map(str, [quat[3], *quat[:3]])))
        if item.findtext('static', 'false') != 'true': attrs['mocap'] = 'true'
        body = ET.SubElement(worldbody, 'body', **attrs)
        for link in item.findall('link'):
            local = pose_matrix(link.findtext('pose'))
            for index, element in enumerate(link.findall('collision')):
                pose = local @ pose_matrix(element.findtext('pose'))
                quat = Rotation.from_matrix(pose[:3, :3]).as_quat();geometry = element.find('geometry')
                geom = dict(name=f'{name}_{link.get("name")}_{index}', pos=' '.join(map(str, pose[:3, 3])),
                    quat=' '.join(map(str, [quat[3], *quat[:3]])), contype='2', conaffinity='1', group='0',
                    friction='.8 .005 .0001', rgba='.6 .65 .7 1')
                if geometry.find('box') is not None:
                    geom.update(type='box', size=' '.join(str(float(v)/2) for v in geometry.findtext('box/size').split()))
                elif geometry.find('cylinder') is not None:
                    geom.update(type='cylinder', size=f'{geometry.findtext("cylinder/radius")} {float(geometry.findtext("cylinder/length"))/2}')
                elif geometry.find('sphere') is not None: geom.update(type='sphere', size=geometry.findtext('sphere/radius'))
                else: raise ValueError('MuJoCo 不支持此场景碰撞形状：'+name)
                ET.SubElement(body, 'geom', **geom)
            # Previously only collision proxies were drawn, losing the entire
            # lab's colours and instrument meshes. Visuals are separate group 2;
            # contact and lidar retain group 0 primitives, never mesh hulls.
            for index,element in enumerate(link.findall('visual')):
                pose=local@pose_matrix(element.findtext('pose'))
                q=Rotation.from_matrix(pose[:3,:3]).as_quat();geometry=element.find('geometry')
                rgba=element.findtext('material/diffuse','.6 .65 .7 1')
                geom=dict(name=f'{name}_{link.get("name")}_visual_{index}',pos=' '.join(map(str,pose[:3,3])),
                    quat=' '.join(map(str,[q[3],*q[:3]])),contype='0',conaffinity='0',group='2',rgba=rgba)
                if geometry.find('box') is not None:
                    geom.update(type='box',size=' '.join(str(float(v)/2) for v in geometry.findtext('box/size').split()))
                elif geometry.find('cylinder') is not None:
                    geom.update(type='cylinder',size=f'{geometry.findtext("cylinder/radius")} {float(geometry.findtext("cylinder/length"))/2}')
                elif geometry.find('sphere') is not None:geom.update(type='sphere',size=geometry.findtext('sphere/radius'))
                elif geometry.find('mesh') is not None:
                    uri=geometry.findtext('mesh/uri');scale=geometry.findtext('mesh/scale','1 1 1')
                    path=Path(unquote(urlparse(uri).path)) if uri.startswith('file:') else Path(uri)
                    if not path.is_absolute() or not path.is_file():raise ValueError('场景网格不存在：'+uri)
                    key=(str(path),scale)
                    if key not in meshes:
                        mesh_name='lab_mesh_'+str(len(meshes));meshes[key]=mesh_name
                        ET.SubElement(asset,'mesh',name=mesh_name,file=str(path),scale=scale)
                    geom.update(type='mesh',mesh=meshes[key])
                else:raise ValueError('不支持场景外观形状：'+name)
                if name=='floor':geom['material']='lab_floor_material'
                ET.SubElement(body,'geom',**geom)
    add_sensor_sites(worldbody, urdf, hardware, profile)
    sensors = model.find('sensor')
    if sensors is None: sensors = ET.SubElement(model, 'sensor')
    ET.SubElement(sensors, 'gyro', name='simulation_gyro', site='simulation_imu')
    ET.SubElement(sensors, 'accelerometer', name='simulation_accel', site='simulation_imu')
    ET.SubElement(worldbody, 'light', pos='4 4 8', dir='0 0 -1', directional='true',castshadow='false')
    document.write(cache/'mujoco.xml', encoding='unicode')
    if with_viewer:
        visual_model=mujoco.MjModel.from_xml_path(str(cache/'mujoco.xml'))
        mujoco.mj_saveModel(visual_model,str(cache/'mujoco_visual.mjb'),None)
        del visual_model
    # The viewer retains the complete scene. The control process never draws
    # it, and raycasting already selects collision group 0 exclusively.
    # MuJoCo's compiler removes visual-only geoms/meshes without changing
    # inertia, contacts or joints; avoid keeping a second full visual scene.
    model.find('compiler').set('discardvisual', 'true')
    document.write(cache/'mujoco_physics.xml', encoding='unicode')
    compiled=mujoco.MjModel.from_xml_path(str(cache/'mujoco_physics.xml'))
    # Reuse this validated compilation. Loading XML again would transiently
    # load all source meshes before discarding them in MuJoCo 3.2.7.
    mujoco.mj_saveModel(compiled,str(cache/'mujoco_physics.mjb'),None)


def add_sensor_sites(worldbody, urdf, hardware, profile):
    """Calibrated neutral mounts, carried by the same waist chain as real G1."""
    from scipy.spatial.transform import Rotation
    from g1_nav.configuration.common import rotation_from_rpy, sensor_in_base
    from g1_nav.localization.mount_geometry import neutral_sensor_transform
    torso = worldbody.find('.//body[@name="torso_link"]')
    torso_in_base = neutral_sensor_transform(urdf, profile, 'torso_link')
    imu = np.eye(4)
    imu[:3,:3] = rotation_from_rpy(hardware['mount_rpy_deg'])
    imu[:3,3] = hardware['imu_position_in_base']
    lidar = np.eye(4)
    lidar[:3,:3], lidar[:3,3] = sensor_in_base(hardware)
    for name, base_mount in (('simulation_imu', imu), ('simulation_lidar', lidar)):
        mount = np.linalg.solve(torso_in_base, base_mount)
        q = Rotation.from_matrix(mount[:3,:3]).as_quat()
        ET.SubElement(torso, 'site', name=name, pos=' '.join(map(str,mount[:3,3])),
                      quat=' '.join(map(str,[q[3],*q[:3]])), size='.005')


class JointPolicy:
    """Published term-major observation history and SDK/action permutation."""
    def __init__(self, model, data, names, smooth_gait=False):
        import mujoco
        import onnxruntime as ort
        assets, self.cfg = policy_assets()
        options=ort.SessionOptions();options.intra_op_num_threads=1;options.inter_op_num_threads=1
        self.session=ort.InferenceSession(str(assets/'policy.onnx'), sess_options=options, providers=['CPUExecutionProvider'])
        if self.session.get_inputs()[0].shape != [1,98] or self.session.get_outputs()[0].shape != [1,29]:
            raise ValueError('策略必须为98维观测、29维关节动作')
        ids=self.cfg['joint_ids_map']
        if sorted(ids)!=list(range(29)) or len(names)!=29: raise ValueError('策略关节映射无效')
        self.ids=np.array(ids)
        self.joints=[mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_JOINT,names[i]) for i in ids]
        if min(self.joints)<0: raise ValueError('策略模型缺少关节')
        self.qidx=model.jnt_qposadr[self.joints];self.vidx=model.jnt_dofadr[self.joints]
        self.actids=[next(i for i in range(model.nu) if model.actuator_trnid[i,0]==j) for j in self.joints]
        self.defaults=np.array(self.cfg['default_joint_pos'])
        self.kp=np.array(self.cfg['stiffness'])[ids];self.kd=np.array(self.cfg['damping'])[ids]
        self.effort=model.actuator_ctrlrange[self.actids,1];self.limits=model.jnt_range[self.joints]
        self.targets=self.defaults.copy();self.last=np.zeros(29);self.history={};self.steps=0;self.phase=0.
        self.gait_threshold=.1
        self.smooth_gait=smooth_gait
        data.qpos[self.qidx]=self.defaults
        if abs(self.cfg['step_dt']-.02)>1e-8: raise ValueError('策略频率必须为50 Hz')

    def step(self, data, command):
        from scipy.spatial.transform import Rotation
        q=data.qpos[3:7];gravity=Rotation.from_quat([q[1],q[2],q[3],q[0]]).inv().apply([0.,0.,-1.])
        ranges=self.cfg['commands']['base_velocity']['ranges']
        command=np.array([np.clip(command[i],*ranges[key]) for i,key in enumerate(('lin_vel_x','lin_vel_y','ang_vel_z'))])
        values=dict(base_ang_vel=data.qvel[3:6].copy(),projected_gravity=gravity,velocity_commands=command,
            joint_pos_rel=data.qpos[self.qidx]-self.defaults,joint_vel_rel=data.qvel[self.vidx].copy(),last_action=self.last)
        # This is an observation consumed by the trained network, not joint
        # animation: all targets still come from the policy's output tensor.
        period=self.cfg['observations']['gait_phase']['params']['period']
        self.phase=(self.phase+self.cfg['step_dt']/period)%1.
        magnitude=float(np.linalg.norm(command))
        phase_scale=(min(1.,magnitude/self.gait_threshold) if self.smooth_gait
                     else float(magnitude>=self.gait_threshold))
        values['gait_phase']=np.array([np.sin(self.phase*2*np.pi),np.cos(self.phase*2*np.pi)])*phase_scale
        inputs=[]
        for key,term in self.cfg['observations'].items():
            if term['history_length']!=1 or term['clip'] is not None: raise ValueError('未知观测历史配置')
            value=np.array(values[key],dtype=np.float32)*term['scale']
            self.history[key]=[value]
            inputs+=self.history[key]
        obs=np.concatenate(inputs).astype(np.float32)[None,:]
        self.last=self.session.run(None,{self.session.get_inputs()[0].name:obs})[0][0]
        if not np.all(np.isfinite(self.last)): raise RuntimeError('策略输出出现非有限值')
        action=self.cfg['actions']['JointPositionAction']
        self.targets=np.clip(self.last*np.array(action['scale'])+action['offset'],self.limits[:,0],self.limits[:,1])
        self.steps+=1

    def torque(self, data):
        data.ctrl[self.actids]=np.clip(self.kp*(self.targets-data.qpos[self.qidx])-self.kd*data.qvel[self.vidx],-self.effort,self.effort)


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--prepare',type=Path)
    parser.add_argument('--controller', choices=CONTROLLERS, default='unitree_29')
    parser.add_argument('--with-viewer',action='store_true');args=parser.parse_args()
    if args.prepare: prepare_model(args.prepare,args.with_viewer)
    else: install_assets(args.controller)
