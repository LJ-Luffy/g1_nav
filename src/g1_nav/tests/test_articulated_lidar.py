"""Articulated sensor/root consistency; no robot or DDS connections."""
from collections import deque
from pathlib import Path
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock
import xml.etree.ElementTree as ET
import math
import numpy as np
import yaml
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import LookupException
from g1_nav.paths import ROOT
from g1_nav.configuration.common import (expand_config,sensor_in_base,rotation_from_rpy,
                                         quaternion_from_rotation,base_pose)
from g1_nav.localization.mount_geometry import (neutral_sensor_transform,sensor_world_pose,
                                                articulated_base_pose)
from g1_nav.localization.odom_adapter import OdomAdapter
from g1_nav.robot.motion_safety import MotionSafety


class MountFixtures:
    def model(self):
        doc=yaml.safe_load((ROOT/'config/robot_models.yaml').read_text())
        profile=doc['profiles']['g1_29dof_rev_1_0']
        return neutral_sensor_transform(ET.parse(ROOT/'src/g1_description/urdf/g1_29dof_rev_1_0.urdf').getroot(),profile)

    def calibrated(self):
        pose=np.eye(4);pose[:3,:3],pose[:3,3]=sensor_in_base(expand_config({}));return pose

    def measured(self,degrees):
        pivot=np.eye(4);pivot[2,3]=.793
        angle=np.eye(4);angle[:3,:3]=rotation_from_rpy([0.,degrees,0.])
        return pivot@angle@np.linalg.inv(pivot)@self.model()


class ArticulatedGeometryTests(MountFixtures,TestCase):
    def test_model_neutral_matches_verified_default_and_zero_motion_keeps_calibration(self):
        neutral=self.model();calibrated=self.calibrated()
        np.testing.assert_allclose(neutral,calibrated,atol=1e-6)
        config=expand_config({});mount=rotation_from_rpy(config['mount_rpy_deg']);offset=np.array(config['imu_position_in_base'])
        imu=np.eye(4);imu[:3,:3]=np.array(config['lidar_in_imu_rotation']).reshape(3,3);imu[:3,3]=config['lidar_in_imu_translation']
        raw_position=np.array([.1,.2,.3]);raw_rotation=rotation_from_rpy([4.,-3.,24.])
        sensor=sensor_world_pose(raw_position,raw_rotation,mount,offset,imu)
        p,r=articulated_base_pose(sensor,neutral,neutral,calibrated)
        expected_p,expected_r=base_pose(raw_position,raw_rotation,mount,offset)
        np.testing.assert_allclose(p,expected_p,atol=1e-12);np.testing.assert_allclose(r,expected_r,atol=1e-12)

    def test_waist_rotation_does_not_move_a_stationary_root_or_world_obstacle(self):
        neutral=self.model();calibrated=self.calibrated();base=np.eye(4);base[:3,3]=[2.,-3.,0.]
        point=np.array([[2.25,-3.,1.2]])
        for angle in (-6.,0.,6.):
            measured=self.measured(angle);sensor=base@measured@np.linalg.inv(neutral)@calibrated
            p,r=articulated_base_pose(sensor,measured,neutral,calibrated)
            np.testing.assert_allclose(p,base[:3,3],atol=1e-12);np.testing.assert_allclose(r,np.eye(3),atol=1e-12)
            raw=(point-sensor[:3,3])@sensor[:3,:3]
            world=raw@sensor[:3,:3].T+sensor[:3,3]
            gate=MotionSafety(expand_config({}));gate.add_odometry(1.,p,r);gate.add_world_cloud(1.,world)
            self.assertIsNone(gate.limit((.02,0.,0.),(0.,0.,0.),1.05,1.05)[1])
            np.testing.assert_allclose(gate.points,point,atol=1e-12)
            if angle:
                old_root=sensor@np.linalg.inv(calibrated)
                self.assertGreater(np.linalg.norm(old_root[:2,3]-base[:2,3]),.08)

    def test_model_motion_preserves_a_custom_neutral_installation(self):
        neutral=self.model();calibrated=self.calibrated()
        calibrated[:3,:3]=rotation_from_rpy([179.,4.,1.]);calibrated[:3,3]+=[.01,-.02,.03]
        measured=self.measured(5.);base=np.eye(4);base[:3,:3]=rotation_from_rpy([2.,-1.,45.]);base[:3,3]=[.3,.4,.02]
        sensor=base@measured@np.linalg.inv(neutral)@calibrated
        p,r=articulated_base_pose(sensor,measured,neutral,calibrated)
        np.testing.assert_allclose(p,base[:3,3],atol=1e-12);np.testing.assert_allclose(r,base[:3,:3],atol=1e-12)


class ArticulatedOdometryTests(MountFixtures,TestCase):
    def adapter(self):
        config=expand_config({});node=object.__new__(OdomAdapter)
        node.mount=rotation_from_rpy(config['mount_rpy_deg']);node.offset=np.array(config['imu_position_in_base'])
        node.sensor_timeout=.4;node.mapping_mode=False;node.articulated_lidar=True
        node.previous=None;node.velocity=np.zeros(3);node.yaw_velocity=0.
        node.publisher=Mock();node.dynamic_tf=Mock();node.pending_raw=deque(maxlen=20);node.last_queued_stamp=-math.inf
        node.mount_source_ready=True;node.mount_source_at=100.
        node.neutral_mount=self.model();node.calibrated_mount=self.calibrated()
        node.imu_sensor=np.eye(4);node.imu_sensor[:3,:3]=np.array(config['lidar_in_imu_rotation']).reshape(3,3);node.imu_sensor[:3,3]=config['lidar_in_imu_translation']
        pose=TransformStamped();pose.transform.translation.x,pose.transform.translation.y,pose.transform.translation.z=map(float,node.neutral_mount[:3,3])
        q=quaternion_from_rotation(node.neutral_mount[:3,:3]);pose.transform.rotation.x,pose.transform.rotation.y,pose.transform.rotation.z,pose.transform.rotation.w=map(float,q)
        node.mount_buffer=SimpleNamespace(lookup_transform=Mock(return_value=pose))
        node.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=100_000_000_000))
        node.get_logger=lambda:Mock()
        return node

    def message(self,stamp=99.9):
        msg=Odometry();msg.header.frame_id='camera_init';msg.child_frame_id='body'
        msg.header.stamp.sec,msg.header.stamp.nanosec=divmod(round(stamp*1e9),1_000_000_000)
        msg.pose.pose.orientation.w=1.;return msg

    def test_delayed_joint_tf_is_retried_at_the_original_measurement_time(self):
        node=self.adapter();lookup=node.mount_buffer.lookup_transform;pose=lookup.return_value
        lookup.side_effect=LookupException('not yet');msg=self.message();node.on_odom(msg)
        node.publisher.publish.assert_not_called();self.assertEqual(len(node.pending_raw),1)
        lookup.side_effect=None;lookup.return_value=pose;node.process_articulated()
        published=node.publisher.publish.call_args.args[0]
        self.assertEqual(published.header.stamp,msg.header.stamp);self.assertEqual(len(node.pending_raw),0)
        self.assertEqual(lookup.call_args.args[2].nanoseconds,99_900_000_000)

    def test_missing_joint_tf_never_falls_back_to_a_neutral_live_pose(self):
        node=self.adapter();node.mount_buffer.lookup_transform.side_effect=LookupException('missing')
        node.on_odom(self.message());node.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=100_500_000_000))
        node.process_articulated();node.publisher.publish.assert_not_called();self.assertEqual(len(node.pending_raw),0)

    def test_stale_joint_source_pauses_even_when_tf_exists(self):
        node=self.adapter();node.mount_source_ready=False;node.on_odom(self.message())
        node.publisher.publish.assert_not_called();node.mount_buffer.lookup_transform.assert_not_called()

    def test_mapping_keeps_historical_timestamp_with_measured_joint_geometry(self):
        node=self.adapter();node.mapping_mode=True;msg=self.message(98.7);node.on_odom(msg)
        self.assertEqual(node.publisher.publish.call_args.args[0].header.stamp,msg.header.stamp)
