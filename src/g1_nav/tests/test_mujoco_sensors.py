"""Compile the real waist chain and check measured sensor poses against URDF FK."""
import importlib.util
import unittest
import xml.etree.ElementTree as ET
import numpy as np
import yaml
from scipy.spatial.transform import Rotation
from g1_nav.paths import ROOT
from g1_nav.configuration.common import expand_config, sensor_in_base, rotation_from_rpy
from g1_nav.localization.mount_geometry import neutral_sensor_transform
from g1_nav.simulation.backends.locomotion import add_sensor_sites


@unittest.skipUnless(importlib.util.find_spec('mujoco'), 'MuJoCo独立环境运行此检查')
class MujocoSensorTests(unittest.TestCase):
    def fixture(self, hardware):
        import mujoco
        profile=yaml.safe_load((ROOT/'config/robot_models.yaml').read_text())['profiles']['g1_29dof_rev_1_0']
        urdf=ET.parse(ROOT/'src/g1_description/urdf/g1_29dof_rev_1_0.urdf').getroot()
        doc=ET.fromstring('<mujoco><worldbody><body name="pelvis" pos="0 0 .793"/></worldbody></mujoco>')
        world=doc.find('worldbody');body=world.find('body');self.chain=[]
        for name in ('waist_yaw_joint','waist_roll_joint','waist_pitch_joint'):
            joint=urdf.find(f'joint[@name="{name}"]');origin=joint.find('origin')
            xyz=origin.get('xyz','0 0 0');rpy=np.fromstring(origin.get('rpy','0 0 0'),sep=' ')
            q=Rotation.from_euler('xyz',rpy).as_quat()
            body=ET.SubElement(body,'body',name=joint.find('child').get('link'),pos=xyz,
                               quat=' '.join(map(str,[q[3],*q[:3]])))
            ET.SubElement(body,'joint',name=name,axis=joint.find('axis').get('xyz'))
            ET.SubElement(body,'geom',type='sphere',size='.01',mass='.1')
            self.chain.append(joint)
        add_sensor_sites(world,urdf,hardware,profile)
        model=mujoco.MjModel.from_xml_string(ET.tostring(doc,encoding='unicode'))
        return mujoco,model,mujoco.MjData(model),urdf,profile

    def check_mount(self, hardware):
        mujoco,model,data,urdf,profile=self.fixture(hardware)
        neutral=neutral_sensor_transform(urdf,profile)
        calibration=np.eye(4);calibration[:3,:3],calibration[:3,3]=sensor_in_base(hardware)
        imu_to_lidar=np.eye(4)
        imu_to_lidar[:3,:3]=np.array(hardware['lidar_in_imu_rotation']).reshape(3,3)
        imu_to_lidar[:3,3]=hardware['lidar_in_imu_translation']
        for angles in ((0.,0.,0.),(.16,-.08,.10),(-.12,.06,-.07)):
            data.qpos[:]=angles;mujoco.mj_forward(model,data)
            measured=np.eye(4);measured[2,3]=profile['base_to_root_xyz'][2]
            for joint,angle in zip(self.chain,angles):
                origin=joint.find('origin');step=np.eye(4)
                step[:3,3]=np.fromstring(origin.get('xyz','0 0 0'),sep=' ')
                step[:3,:3]=Rotation.from_euler('xyz',np.fromstring(origin.get('rpy','0 0 0'),sep=' ')).as_matrix()
                turn=np.eye(4);turn[:3,:3]=Rotation.from_rotvec(np.fromstring(joint.find('axis').get('xyz'),sep=' ')*angle).as_matrix()
                measured=measured@step@turn
            torso_neutral=neutral_sensor_transform(urdf,profile,'torso_link')
            expected=measured@np.linalg.solve(torso_neutral,calibration)
            sites={}
            for name in ('simulation_lidar','simulation_imu'):
                index=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_SITE,name)
                pose=np.eye(4);pose[:3,:3]=data.site_xmat[index].reshape(3,3);pose[:3,3]=data.site_xpos[index]
                sites[name]=pose
                self.assertEqual(mujoco.mj_id2name(model,mujoco.mjtObj.mjOBJ_BODY,model.site_bodyid[index]),'torso_link')
            np.testing.assert_allclose(sites['simulation_lidar'],expected,atol=1e-9)
            np.testing.assert_allclose(sites['simulation_imu']@imu_to_lidar,expected,atol=1e-9)
            if any(angles):
                self.assertGreater(np.linalg.norm(expected[:3,3]-calibration[:3,3]),.03)

    def test_lidar_and_imu_follow_all_three_waist_joints(self):
        self.check_mount(expand_config({}))

    def test_joint_motion_preserves_user_calibration(self):
        hardware=expand_config({})
        hardware['mount_rpy_deg']=[178.,4.,1.]
        hardware['imu_position_in_base']=[.01956,-.03326,1.318934]
        self.check_mount(hardware)
