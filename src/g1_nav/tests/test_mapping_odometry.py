"""Temporal odometry behavior; no hardware or SDK connections."""
import unittest
from types import SimpleNamespace
from unittest.mock import Mock
import numpy as np
from nav_msgs.msg import Odometry
from g1_nav.configuration.common import expand_config, rotation_from_rpy
from g1_nav.localization.odom_adapter import OdomAdapter
from g1_nav.robot.g1_cmd_bridge import CommandBridge

class MappingOdometryTests(unittest.TestCase):
    def adapter(self,mapping):
        n=object.__new__(OdomAdapter)
        c=expand_config({})
        n.mount=rotation_from_rpy(c['mount_rpy_deg'])
        n.offset=np.asarray(c['imu_position_in_base'])
        n.sensor_timeout=.4
        n.mapping_mode=mapping
        n.articulated_lidar=False
        n.previous=None
        n.velocity=np.zeros(3)
        n.yaw_velocity=0.
        n.publisher=Mock()
        n.dynamic_tf=Mock()
        n.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=100_000_000_000))
        n.get_logger=lambda:Mock()
        return n
    def message(self,stamp=98.7):
        m=Odometry()
        ns=round(stamp*1e9)
        m.header.stamp.sec,m.header.stamp.nanosec=divmod(ns,1_000_000_000)
        m.header.frame_id='camera_init'
        m.child_frame_id='body'
        m.pose.pose.orientation.w=1.
        return m
    def test_mapping_publishes_delayed_pose_and_tf_with_original_timestamp(self):
        n=self.adapter(True);m=self.message()
        n.on_odom(m)
        p=n.publisher.publish.call_args.args[0]
        self.assertEqual(p.header.stamp,m.header.stamp)
        self.assertEqual((p.header.frame_id,p.child_frame_id),('odom','base_link'))
        for t in n.dynamic_tf.sendTransform.call_args.args[0]:
            self.assertEqual(t.header.stamp,m.header.stamp)
        self.assertAlmostEqual(n.previous[0],98.7)
    def test_navigation_keeps_existing_freshness_limit(self):
        n=self.adapter(False)
        n.on_odom(self.message())
        n.publisher.publish.assert_not_called()
        n.dynamic_tf.sendTransform.assert_not_called()
        n.on_odom(self.message(99.8))
        n.publisher.publish.assert_called_once()
    def test_future_and_zero_stamps_remain_rejected_in_both_modes(self):
        for mapping in (False,True):
            for stamp in (0.,101.):
                n=self.adapter(mapping)
                n.on_odom(self.message(stamp))
                n.publisher.publish.assert_not_called()
    def test_mapping_rejects_duplicates_and_out_of_order_poses(self):
        n=self.adapter(True)
        for stamp in (98.7,98.7,98.6):n.on_odom(self.message(stamp))
        self.assertEqual(n.publisher.publish.call_count,1)
        n.on_odom(self.message(98.8))
        self.assertEqual(n.publisher.publish.call_count,2)
    def test_mapping_rejects_invalid_orientation(self):
        n=self.adapter(True);m=self.message();m.pose.pose.orientation.w=0.
        n.on_odom(m)
        n.publisher.publish.assert_not_called()
    def test_motion_bridge_still_rejects_delayed_odometry(self):
        adapter=self.adapter(True);adapter.on_odom(self.message())
        n=object.__new__(CommandBridge)
        n.config=expand_config({})
        n.get_clock=adapter.get_clock
        n.stamps={};n.last_valid_stamps={}
        n.safety=SimpleNamespace(add_odometry=Mock())
        n.reject=Mock()
        n.mark=Mock()
        n.on_odom(adapter.publisher.publish.call_args.args[0])
        n.reject.assert_called_once()
        n.mark.assert_not_called()
        n.safety.add_odometry.assert_not_called()


class OdometryVelocityFrameTests(unittest.TestCase):
    adapter=MappingOdometryTests.adapter
    message=MappingOdometryTests.message
    def test_filter_does_not_mix_body_frames_when_robot_turns(self):
        n=self.adapter(True);raw=self.message(99.)
        n.publish_odometry(raw,np.zeros(3),np.eye(3),99.)
        # Established velocity in the old body frame, then the same world
        # translation while the body turns 90 degrees. No extra lateral lag.
        n.velocity=np.array([.2,0.,0.])
        rotation=rotation_from_rpy([0.,0.,90.])
        n.publish_odometry(self.message(99.1),np.array([.02,0.,0.]),rotation,99.1)
        expected=rotation.T@np.array([.2,0.,0.])
        np.testing.assert_allclose(n.velocity,expected,atol=1e-10)

if __name__=='__main__':unittest.main()
