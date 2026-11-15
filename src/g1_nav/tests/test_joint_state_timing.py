"""Joint receive-time regression tests; no DDS subscriber or robot connection."""
import math
import threading
import unittest
from types import SimpleNamespace
from unittest import mock

from builtin_interfaces.msg import Time
from g1_nav.robot.unitree_joint_state_bridge import JointStateBridge


class JointStateTimingTests(unittest.TestCase):
    def bridge(self):
        node=object.__new__(JointStateBridge)
        node.lock=threading.Lock();node.latest=None;node.latest_stamp=None
        node.generation=0;node.published_generation=-1
        node.last_valid=node.last_any=None;node.problem=None
        node.last_hold_publish=node.last_wait_warning=-math.inf
        node.names=['test_joint'];node.indices=[0];node.timeout=1.
        node.profile={'expected_mode_machine':[5],'accepted_mode_pr':[0]}
        node.publisher=mock.Mock();node.crc=SimpleNamespace(Crc=lambda _:123)
        node._set_status=mock.Mock();node.get_logger=lambda:mock.Mock()
        node.ros_stamp=Time(sec=10)
        node.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(to_msg=lambda:node.ros_stamp))
        return node

    def sample(self,angle=.3,crc=123):
        return SimpleNamespace(crc=crc,mode_machine=5,mode_pr=0,
                               motor_state=[SimpleNamespace(q=angle,dq=0.,tau_est=0.)])

    def test_timer_delay_does_not_relabel_the_measured_posture(self):
        node=self.bridge()
        with mock.patch('g1_nav.robot.unitree_joint_state_bridge.time.monotonic',return_value=10.):
            node._on_lowstate(self.sample())
        node.ros_stamp=Time(sec=10,nanosec=30_000_000)
        with mock.patch('g1_nav.robot.unitree_joint_state_bridge.time.monotonic',return_value=10.03):
            node._tick()
        message=node.publisher.publish.call_args.args[0]
        self.assertEqual(message.header.stamp,Time(sec=10))
        self.assertEqual(list(message.position),[.3])

    def test_held_posture_retains_the_last_real_timestamp(self):
        node=self.bridge()
        with mock.patch('g1_nav.robot.unitree_joint_state_bridge.time.monotonic',return_value=10.):
            node._on_lowstate(self.sample());node._tick()
        node.ros_stamp=Time(sec=12)
        with mock.patch('g1_nav.robot.unitree_joint_state_bridge.time.monotonic',return_value=12.):
            node._tick()
        self.assertEqual(node.publisher.publish.call_args.args[0].header.stamp,Time(sec=10))
        self.assertEqual(node._set_status.call_args.args[0],'STALE')

    def test_only_a_new_valid_sample_advances_joint_time(self):
        node=self.bridge()
        with mock.patch('g1_nav.robot.unitree_joint_state_bridge.time.monotonic',return_value=10.):
            node._on_lowstate(self.sample());node._tick();node._tick()
        self.assertEqual(node.publisher.publish.call_count,1)
        node.ros_stamp=Time(sec=11)
        with mock.patch('g1_nav.robot.unitree_joint_state_bridge.time.monotonic',return_value=11.):
            node._on_lowstate(self.sample(.4,crc=0))
        self.assertEqual(node.latest_stamp,Time(sec=10));self.assertEqual(node.generation,1)
        with mock.patch('g1_nav.robot.unitree_joint_state_bridge.time.monotonic',return_value=11.):
            node._on_lowstate(self.sample(.5));node._tick()
        message=node.publisher.publish.call_args.args[0]
        self.assertEqual(message.header.stamp,Time(sec=11));self.assertEqual(list(message.position),[.5])


if __name__=='__main__':
    unittest.main()
