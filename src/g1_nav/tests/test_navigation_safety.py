"""Offline regression checks; never load the SDK or connect to a robot."""
from g1_nav.paths import ROOT, BRINGUP
import sys
import unittest
from unittest import mock
import importlib.util
import csv
import tempfile
import math
import threading
import time
from types import SimpleNamespace
import xml.etree.ElementTree as ET
import yaml
from pathlib import Path

import numpy as np

from g1_nav.configuration.common import expand_config, sensor_in_base, rotation_from_rpy, planning_footprint
from g1_nav.robot.motion_safety import (MotionSafety, ramp_rearmed_command, validate_navigation_fsm,
                           acquire_command_lock, SdkSendMetrics, read_navigation_fsm)
from g1_nav.evaluation.navigation_metrics import (Metrics, ObservationFreshness, navigation_fault, goal_end_reason, navigation_setup,
                                report_setup, add_failure_evidence,GroundTruthSamples,
                                report_speed_trend,report_arrival_values,build_report,context_from_report,
                                command_snapshot,control_diagnostics_summary)
from g1_nav.stations.stations import StationStore, navigation_display


class NavigationFsmTests(unittest.TestCase):
    def test_stationary_or_recovery_state_cannot_be_displayed_as_arrived(self):
        self.assertIn('not arrived',navigation_display(2,'following')[0])
        self.assertIn('WAITING',navigation_display(2,'waiting_route')[0])
        self.assertIn('RECOVERING',navigation_display(2,'escaping')[0])
        self.assertEqual(navigation_display(4,'inactive')[0],'ARRIVED')
        self.assertEqual(navigation_display(6,'arrived')[0],'NOT REACHED')
        self.assertEqual(navigation_display(5,'arrived')[0],'CANCELLED')
    def test_startup_retries_discovery_timeout_without_changing_mode(self):
        for fsm in (801, 802):
            with self.subTest(fsm=fsm):
                read=mock.Mock(side_effect=[(3104,None),(0,fsm)]);pause=mock.Mock()
                self.assertEqual(read_navigation_fsm(read,pause),fsm)
                self.assertEqual(read.call_count,2);pause.assert_called_once_with(.25)

    def test_updated_walkrun_802_is_ready_on_first_successful_read(self):
        read=mock.Mock(return_value=(0,802));pause=mock.Mock()
        self.assertEqual(read_navigation_fsm(read,pause),802)
        read.assert_called_once_with();pause.assert_not_called()

    def test_startup_never_retries_an_unsupported_state_or_firmware_error(self):
        for reply in ((0,0),(0,803),(7301,None)):
            read=mock.Mock(return_value=reply);pause=mock.Mock()
            with self.assertRaises(RuntimeError):read_navigation_fsm(read,pause)
            read.assert_called_once();pause.assert_not_called()

    def test_startup_connection_retry_is_bounded(self):
        read=mock.Mock(return_value=(3102,None));pause=mock.Mock()
        with self.assertRaisesRegex(RuntimeError,'3102'):read_navigation_fsm(read,pause)
        self.assertEqual(read.call_count,3);self.assertEqual(pause.call_count,2)

    def test_existing_walk_and_walkrun_states_pass_startup_check(self):
        for fsm in (500, 501, 801, 802):
            with self.subTest(fsm=fsm):
                validate_navigation_fsm(0, fsm)

    def test_other_states_and_failed_reads_cannot_enable_navigation(self):
        for fsm in (0, 1, 2, 3, 4, 702, 706, 803, 999, None, '801', '802', 801.0, 802.0, True):
            with self.subTest(fsm=fsm):
                with self.assertRaisesRegex(RuntimeError, 'fsm='):
                    validate_navigation_fsm(0, fsm)
        for code in (1, -1, 7301):
            for fsm in (500, 501, 801, 802):
                with self.subTest(code=code, fsm=fsm):
                    with self.assertRaises(RuntimeError):
                        validate_navigation_fsm(code, fsm)


class CommandOwnershipTests(unittest.TestCase):
    def test_duplicate_sender_is_refused_and_exit_releases_lock(self):
        with tempfile.TemporaryDirectory() as directory:
            first=acquire_command_lock('test0',directory)
            try:
                with self.assertRaisesRegex(RuntimeError,'已有实机速度发送进程'):
                    acquire_command_lock('test0',directory)
                other=acquire_command_lock('test1',directory);other.close()
            finally:first.close()
            replacement=acquire_command_lock('test0',directory);replacement.close()

    def test_navigation_guard_does_not_compete_with_its_own_sdk_sender(self):
        with tempfile.TemporaryDirectory() as directory:
            launch=acquire_command_lock('test0',directory,role='navigation')
            sender=acquire_command_lock('test0',directory)
            try:
                with self.assertRaisesRegex(RuntimeError,'导航正在运行'):
                    acquire_command_lock('test0',directory,role='navigation')
            finally:sender.close();launch.close()


class SdkDiagnosticsTests(unittest.TestCase):
    def test_real_call_spacing_and_failures_not_configured_frequency(self):
        stats=SdkSendMetrics()
        for i in range(5):stats.record(i*.08,i*.08+.08,0 if i<4 else 3104,'motion')
        data=stats.snapshot(.4)
        self.assertAlmostEqual(data['send_hz'],12.5)
        self.assertAlmostEqual(data['call_max_ms'],80.)
        self.assertEqual(data['error_count'],1)
        self.assertEqual(stats.snapshot(2.)['send_hz'],0.)

    def test_statistics_window_is_bounded_and_missing_is_unknown(self):
        stats=SdkSendMetrics()
        self.assertIsNone(stats.snapshot(0.)['send_hz'])
        for i in range(400):stats.record(i*.05,i*.05+.002,0,'motion')
        self.assertEqual(len(stats.starts),200)
        self.assertEqual(stats.snapshot(20.)['send_count'],400)

    def test_report_keeps_sdk_data_hardware_only_and_zeros_are_not_faults(self):
        dry=command_snapshot(dict(control_diagnostics=dict(nav2_zero_count=0)),0.,{})
        self.assertIsNone(dry['sdk_send_hz'])
        data=dict(control_diagnostics=dict(fsm_id=801,fsm_age_s=.2,fsm_read_code=0,
                  send_hz=19.5,send_count=30,call_max_ms=7.,send_max_gap_ms=55.,error_count=0,
                  nav2_zero_count=5,gate_compute_ms=12.,gate_tick_gap_ms=52.),output_reason='nav2_zero')
        row=command_snapshot(data,0.,{})
        summary=control_diagnostics_summary([dry,row])
        self.assertEqual(summary['fsm_ids'],[801])
        self.assertEqual(summary['nav2_zeros'],5)
        self.assertEqual(row['gate_compute_ms'],12.)
        self.assertEqual(row['gate_tick_gap_ms'],52.)
        self.assertFalse(navigation_fault(row,'controller'))
        self.assertIsNone(control_diagnostics_summary([dict(t_s=0)])['sdk_hz'])
        expired=command_snapshot(data,2.,{})
        self.assertNotIn('fsm_id',expired)


class BridgePipelineTests(unittest.TestCase):
    """运行实际桥接方法，SDK始终由本地假客户端替代；需要ROS Python环境。"""
    def bridge(self):
        try:
            from g1_nav.robot.g1_cmd_bridge import CommandBridge
        except ImportError as error:
            self.skipTest('source ROS环境后运行桥接方法检查：'+str(error))
        node=object.__new__(CommandBridge)
        node.output_stop=threading.Event();node.output_lock=threading.Lock()
        node.diagnostics_lock=threading.Lock();node.send_metrics=SdkSendMetrics()
        node.safe_output=((.3,0.,0.),time.monotonic()-1.)
        node.output_reason='motion';node.sdk_code=None;node.output_epoch=0
        node.last_tick_started=None;node.gate_compute_ms=node.gate_tick_gap_ms=0.
        node.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=int(time.monotonic()*1e9)))
        return node

    def perception_bridge(self):
        node=self.bridge();node.config=expand_config({})
        node.received={'cloud':-math.inf};node.stamps={'cloud':None};node.last_valid_stamps={}
        node.invalid_inputs={};node.input_metrics={};node.marking_received=-math.inf
        node.safety=SimpleNamespace(add_world_cloud=mock.Mock())
        pose=SimpleNamespace(transform=SimpleNamespace(
            translation=SimpleNamespace(x=0.,y=0.,z=0.),
            rotation=SimpleNamespace(x=0.,y=0.,z=0.,w=1.)))
        node.tf_buffer=SimpleNamespace(lookup_transform=mock.Mock(return_value=pose))
        node.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=100_000_000_000))
        return node

    def test_odometry_velocity_is_projected_into_the_planar_command_frame(self):
        from nav_msgs.msg import Odometry
        from g1_nav.configuration.common import quaternion_from_rotation
        node=self.bridge();node.config=expand_config({})
        node.remember_stamp=mock.Mock();node.fresh_stamp=lambda *_:True
        node.advancing_stamp=lambda *_:True;node.mark=mock.Mock();node.reject=mock.Mock()
        node.stamps={'odom':1.};node.safety=SimpleNamespace(add_odometry=mock.Mock())
        message=Odometry();message.header.frame_id='odom';message.child_frame_id='base_link'
        rotation=rotation_from_rpy([4.,6.,35.]);q=quaternion_from_rotation(rotation)
        message.pose.pose.orientation.x,message.pose.pose.orientation.y,message.pose.pose.orientation.z,message.pose.pose.orientation.w=map(float,q)
        planar=rotation_from_rpy([0.,0.,35.]);body_velocity=rotation.T@(planar@np.array([.3,.1,0.]))
        message.twist.twist.linear.x,message.twist.twist.linear.y,message.twist.twist.linear.z=map(float,body_velocity)
        message.twist.twist.angular.z=.2;node.on_odom(message)
        np.testing.assert_allclose(node.measured_velocity,[.3,.1,.2],atol=1e-12)
        node.reject.assert_not_called()
        message.twist.twist.linear.z=float('nan');node.on_odom(message)
        self.assertIsNone(node.measured_velocity)

    def test_slow_simulation_uses_its_clock_without_weakening_real_timeouts(self):
        from g1_nav.robot.g1_cmd_bridge import blocking_reasons
        node=self.perception_bridge();node.simulated_input_clock=True
        with mock.patch('g1_nav.robot.g1_cmd_bridge.time.monotonic',return_value=1000.):
            node.mark('cloud')
            self.assertEqual(node.received['cloud'],100.)
            received=dict.fromkeys(('cmd','odom','cloud','localization'),100.)
            self.assertNotIn('cloud',blocking_reasons((.1,0.,0.),100.39,received,node.config))
            self.assertIn('cloud',blocking_reasons((.1,0.,0.),100.41,received,node.config))
            node.simulated_input_clock=False
            node.mark('cloud')
            self.assertEqual(node.received['cloud'],1000.)

    def obstacle_scan(self,sec=100,frame='odom'):
        from sensor_msgs.msg import PointCloud2,PointField
        msg=PointCloud2();msg.header.frame_id=frame;msg.header.stamp.sec=sec
        msg.height=1;msg.width=0;msg.point_step=12;msg.row_step=0
        msg.fields=[PointField(name=n,offset=i*4,datatype=7,count=1) for i,n in enumerate(('x','y','z'))]
        return msg

    def test_valid_obstacle_evidence_refreshes_required_cloud_without_clearing_reader(self):
        node=self.perception_bridge();node.on_marking(self.obstacle_scan())
        self.assertTrue(math.isfinite(node.received['cloud']))
        self.assertEqual(node.stamps['cloud'],100.)
        node.safety.add_world_cloud.assert_called_once()
        # Empty marking is a valid observation; an absent clearing message
        # cannot manufacture a sensor outage on this collision-evidence path.
        self.assertEqual(node.input_metrics['cloud']['count'],1)

    def test_stale_wrong_frame_or_malformed_obstacles_cannot_refresh_safety(self):
        malformed=self.obstacle_scan();malformed.width=1;malformed.row_step=12
        for msg in (self.obstacle_scan(99),self.obstacle_scan(frame='wrong'),malformed):
            node=self.perception_bridge();node.on_marking(msg)
            self.assertEqual(node.received['cloud'],-math.inf)
            self.assertEqual(node.safe_output[0],(0.,0.,0.))
            node.safety.add_world_cloud.assert_not_called()

    def test_converted_world_evidence_needs_no_second_tf_lookup(self):
        node=self.perception_bridge();lookup=node.tf_buffer.lookup_transform
        lookup.side_effect=AssertionError('measurement transform was already applied')
        node.on_marking(self.obstacle_scan())
        self.assertTrue(math.isfinite(node.received['cloud']))
        node.safety.add_world_cloud.assert_called_once()
        lookup.assert_not_called()

    def test_world_cloud_is_not_accepted_after_its_measurement_deadline(self):
        node=self.perception_bridge()
        node.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=100_500_000_000))
        node.on_marking(self.obstacle_scan())
        self.assertEqual(node.received['cloud'],-math.inf)
        node.safety.add_world_cloud.assert_not_called()

    def test_sensor_frame_cannot_be_mislabelled_as_world_evidence(self):
        node=self.perception_bridge();node.on_marking(self.obstacle_scan(frame='livox_frame'))
        node.safety.add_world_cloud.assert_not_called()
        self.assertEqual(node.safe_output[0],(0.,0.,0.))

    def test_required_obstacle_timeout_has_not_been_relaxed(self):
        from g1_nav.robot.g1_cmd_bridge import blocking_reasons
        node=self.perception_bridge();node.on_marking(self.obstacle_scan())
        now=node.received['cloud'];node.received.update(cmd=now,odom=now,localization=now)
        self.assertNotIn('cloud',blocking_reasons((.1,0.,0.),now+.39,node.received,node.config))
        self.assertIn('cloud',blocking_reasons((.1,0.,0.),now+.41,node.received,node.config))

    def test_replayed_obstacle_stamp_is_rejected_without_new_heartbeat(self):
        node=self.perception_bridge();scan=self.obstacle_scan();node.on_marking(scan)
        received=node.received['cloud'];node.on_marking(scan)
        self.assertEqual(node.received['cloud'],received)
        self.assertEqual(node.marking_received,-math.inf)
        self.assertEqual(node.safe_output[0],(0.,0.,0.))

    def test_expired_approval_still_sends_zero_without_ros_executor(self):
        node=self.bridge();calls=[]
        def send(*velocity,duration):
            calls.append((velocity,duration));node.output_stop.set();return 0
        node.client=SimpleNamespace(SetVelocity=send)
        node.send_loop()
        self.assertEqual(calls,[((0.,0.,0.),.2)])
        self.assertEqual(node.send_metrics.last_reason,'approval_timeout')
        self.assertEqual(node.send_metrics.approval_timeout_stops,1)
        self.assertEqual(node.safe_output[0],(0.,0.,0.))
        self.assertEqual(node.output_epoch,1)

    def test_watchdog_stop_invalidates_a_concurrently_computed_old_speed(self):
        node=self.bridge();epoch=node.output_epoch
        node.client=SimpleNamespace(SetVelocity=lambda *a,**k:node.output_stop.set() or 0)
        node.send_loop()
        self.assertFalse(node.set_output((.45,.2,.4),expected_epoch=epoch))
        self.assertEqual(node.safe_output[0],(0.,0.,0.))
        self.assertEqual(node.output_reason,'sdk_rearm')
        ramp=ramp_rearmed_command((.45,.2,.4),node.safe_output[0],.05,expand_config({}))
        np.testing.assert_allclose(ramp,(.025,.02,.025))
        self.assertTrue(node.set_output(ramp,expected_epoch=node.output_epoch))

    def test_slow_sdk_call_is_measured_and_cannot_keep_old_speed_alive(self):
        node=self.bridge();node.safe_output=((.3,0.,0.),time.monotonic());calls=[]
        def send(*velocity,duration):
            calls.append(velocity)
            if len(calls)==1:time.sleep(.17)
            else:node.output_stop.set()
            return 0
        node.client=SimpleNamespace(SetVelocity=send)
        node.send_loop()
        self.assertEqual(calls,[(.3,0.,0.),(0.,0.,0.)])
        self.assertGreaterEqual(node.send_metrics.max_gap_ms,150.)

    def test_stop_releases_ownership_even_if_final_rpc_fails(self):
        node=self.bridge();node.output_thread=node.mode_thread=None
        def send(*args,**kwargs):raise RuntimeError('fake SDK unavailable')
        node.client=SimpleNamespace(SetVelocity=send)
        with tempfile.TemporaryDirectory() as directory:
            node.command_lock=acquire_command_lock('test0',directory)
            with self.assertRaises(RuntimeError):node.stop()
            self.assertIsNone(node.command_lock)
            replacement=acquire_command_lock('test0',directory);replacement.close()

    def test_controller_zero_uses_smoother_but_invalid_command_remains_immediate(self):
        node=self.bridge();node.controller_zero=False;node.nav2_zero_count=0;node.input_metrics={}
        msg=SimpleNamespace(linear=SimpleNamespace(x=0.,y=0.),angular=SimpleNamespace(z=0.))
        node.on_controller_command(msg)
        self.assertEqual(node.safe_output[0],(.3,0.,0.))
        self.assertEqual(node.nav2_zero_count,1)
        node.on_controller_command(msg);self.assertEqual(node.nav2_zero_count,1)
        msg.linear.x=float('nan');node.on_controller_command(msg)
        self.assertTrue(node.controller_invalid)
        self.assertEqual(node.output_reason,'invalid_controller')

    def test_tick_checks_smoothed_deceleration_after_raw_zero_and_still_hard_stops(self):
        import rclpy
        from g1_nav.robot.g1_cmd_bridge import CommandBridge
        owned=not rclpy.ok()
        if owned:rclpy.init()
        node=CommandBridge(expand_config({}))
        try:
            now=time.monotonic();stamp=node.get_clock().now().nanoseconds*1e-9
            node.command=(.2,0.,0.);node.safe_output=(node.command,now);node.controller_zero=True
            node.controller_received=node.marking_received=now;node.marking_stamp=stamp
            node.received=dict.fromkeys(node.received,now);node.stamps=dict.fromkeys(node.stamps,stamp)
            node.measured_velocity=(0.,0.,0.)
            node.safety=SimpleNamespace(observation={},limit=mock.Mock(return_value=((.2,0.,0.),None,1.)))
            node.tick();self.assertEqual(node.safe_output[0],(.2,0.,0.))
            node.safety.limit.return_value=((0.,0.,0.),'collision_stopping_distance',0.)
            node.tick();self.assertEqual(node.safe_output[0],(0.,0.,0.))
            node.received['cloud']=now-1.
            node.safety.limit.reset_mock();node.tick()
            self.assertEqual(node.safe_output[0],(0.,0.,0.));node.safety.limit.assert_not_called()
        finally:
            node.destroy_node()
            if owned:rclpy.shutdown()

    def test_tick_rearms_from_sender_zero_and_rejects_a_stop_during_computation(self):
        import rclpy
        from g1_nav.robot.g1_cmd_bridge import CommandBridge
        owned=not rclpy.ok()
        if owned:rclpy.init()
        node=CommandBridge(expand_config({}))
        try:
            now=time.monotonic();stamp=node.get_clock().now().nanoseconds*1e-9
            node.command=(.5,-.25,.5);node.last_approved_ros=stamp-.05
            node.controller_received=node.marking_received=now;node.marking_stamp=stamp
            node.received=dict.fromkeys(node.received,now);node.stamps=dict.fromkeys(node.stamps,stamp)
            node.measured_velocity=(0.,0.,0.)
            node.safety=SimpleNamespace(observation={},limit=mock.Mock(side_effect=lambda command,*a,**kw:(command,None,1.)))
            node.tick()
            np.testing.assert_allclose(node.safe_output[0],(.025,-.02,.025),atol=.001)
            def stop_during_check(command,*a,**kw):
                with node.output_lock:
                    node.output_epoch+=1;node.safe_output=((0.,0.,0.),-math.inf)
                return command,None,1.
            node.safety.limit.side_effect=stop_during_check;node.tick()
            self.assertEqual(node.safe_output[0],(0.,0.,0.))
            self.assertEqual(node.output_reason,'sdk_rearm')
        finally:
            node.destroy_node()
            if owned:rclpy.shutdown()

    def test_mode_observer_only_reads_without_changing_velocity_or_mode(self):
        for fsm in (801, 802):
            with self.subTest(fsm=fsm):
                node=self.bridge();before=node.safe_output
                def read():node.output_stop.set();return 0,fsm
                node.mode_client=SimpleNamespace(GetFsmId=read)
                node.observe_mode()
                self.assertEqual(node.fsm_id,fsm)
                self.assertEqual(node.safe_output,before)

    def test_raw_escape_service_is_read_only_and_rejects_stale_requests(self):
        from nav_msgs.srv import GetPlan
        node=self.bridge();node.measured_velocity=(0.,0.,0.)
        node.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=1_100_000_000))
        node.safety=MotionSafety(expand_config({'robot_length':.20,'robot_width':.45}))
        node.safety.history.append((1.,np.zeros(3),np.eye(3),np.array([0,0,0,1.])))
        node.safety.cloud_stamp=1.;node.safety.points=np.array([[.15,0.,.8]])
        request=GetPlan.Request();request.start.header.frame_id=request.goal.header.frame_id='odom'
        request.start.header.stamp.sec=1;request.start.pose.orientation.w=1.
        request.goal.pose.position.x=-.2
        before=node.safe_output
        self.assertEqual(len(node.check_escape(request,GetPlan.Response()).plan.poses),2)
        self.assertEqual(node.safe_output,before)
        node.measured_velocity=(.04,0.,0.) # Ordinary stance sway, swept with actual braking.
        self.assertEqual(len(node.check_escape(request,GetPlan.Response()).plan.poses),2)
        node.measured_velocity=(.3,0.,0.)
        self.assertEqual(len(node.check_escape(request,GetPlan.Response()).plan.poses),0)
        node.measured_velocity=(0.,0.,0.)
        request.start.header.stamp.sec=0
        self.assertEqual(len(node.check_escape(request,GetPlan.Response()).plan.poses),0)

    def test_escape_intent_requires_an_active_fresh_well_formed_recovery(self):
        import json
        node=self.bridge();node.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=10_000_000_000))
        intent=dict(frame='odom',stamp=10.,start=[0.,0.,0.],target=[-.2,0.])
        node.on_recovery(SimpleNamespace(data=json.dumps(dict(state='escaping',escape=intent))))
        self.assertEqual(node.escape_intent,intent)
        for data in (dict(state='waiting_route',escape=intent),dict(state='escaping',escape={}),
                     dict(state='escaping',escape={**intent,'stamp':0.}),
                     dict(state='escaping',escape={**intent,'start':['bad',0.,0.]})):
            node.on_recovery(SimpleNamespace(data=json.dumps(data)));self.assertIsNone(node.escape_intent)

    def test_duplicate_navigation_fails_before_creating_any_nodes(self):
        self.bridge()  # 确认ROS Python环境可用；不创建ROS节点或SDK客户端。
        path=BRINGUP/'navigation.launch.py'
        spec=importlib.util.spec_from_file_location('navigation_lock_regression',path)
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        self.assertEqual(module.bridge_exited(SimpleNamespace(returncode=1),SimpleNamespace(is_shutdown=True)),[])
        self.assertEqual(len(module.bridge_exited(SimpleNamespace(returncode=1),SimpleNamespace(is_shutdown=False))),2)
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);folder=root/'maps/room_01';folder.mkdir(parents=True)
            for name in ('map.pcd','map.pgm','map.yaml'):(folder/name).touch()
            config=expand_config(dict(network_interface='test0'))
            for role in ('navigation','command'):
                owner=acquire_command_lock('test0',directory,role=role)
                try:
                    with self.subTest(role=role), mock.patch.multiple(module,ROOT=root), \
                         mock.patch.object(module,'ready_config',return_value=config), \
                         mock.patch.object(module,'launch_boolean',side_effect=lambda c,n:n!='enable_motion'), \
                         mock.patch.object(module,'LaunchConfiguration',return_value=SimpleNamespace(perform=lambda c:'test')), \
                         mock.patch.object(module,'acquire_command_lock',side_effect=lambda iface,role='command':acquire_command_lock(iface,directory,role)), \
                         mock.patch.object(module,'Node') as node, mock.patch.object(module,'ExecuteProcess') as process:
                        with self.assertRaisesRegex(RuntimeError,'已有'):module.setup(None)
                        node.assert_not_called();process.assert_not_called()
                finally:owner.close()
                probe=acquire_command_lock('test0',directory,role='navigation');probe.close()


class StationTests(unittest.TestCase):
    def make_store(self, directory, origin=None):
        folder=Path(directory)
        # Image rows run downwards; map y runs upwards.
        (folder/'map.pgm').write_bytes(b'P5\n3 3\n255\n'+bytes([254]*6+[0,205,254]))
        (folder/'map.pcd').write_bytes(b'localization map revision 1')
        (folder/'map.yaml').write_text(yaml.safe_dump(dict(image='map.pgm',resolution=1.,
            origin=origin or [0.,0.,0.],negate=0,occupied_thresh=.65,free_thresh=.196)))
        return StationStore(folder/'map.yaml',folder/'stations.yaml')

    def test_resolve_reads_existing_station_file_after_source_move(self):
        from g1_nav.stations import stations
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);folder=root/'maps/room_01';folder.mkdir(parents=True)
            existing=self.make_store(folder);existing.save('bench',[2.5,.5,0])
            config=root/'hardware.yaml'
            config.write_text(yaml.safe_dump(expand_config(dict(map_name='room_01'))))
            args=SimpleNamespace(config=config,map_yaml=None,simulation=False)
            with mock.patch.object(stations,'ROOT',root):
                _,resolved=stations.resolve(args)
            self.assertEqual(resolved.path,existing.path)
            self.assertEqual(resolved.load()['points']['bench']['pose'],[2.5,.5,0])

    def test_reject_unknown_obstacle_and_outside_without_overwriting_points(self):
        with tempfile.TemporaryDirectory() as directory:
            store=self.make_store(directory);store.save('操作台',[2.5,.5,0])
            original=store.path.read_bytes()
            for pose in ([.5,.5,0],[1.5,.5,0],[-.1,.5,0],[3.1,2.5,0],[2.5,.5,float('nan')]):
                with self.assertRaises(ValueError):store.save('bad',pose)
            with self.assertRaises(ValueError):store.save('操作台',[2.5,1.5,0])
            self.assertEqual(store.path.read_bytes(),original)
            store.save('操作台',[2.5,1.5,math.pi/2],replace=True)
            self.assertEqual(store.load()['points']['操作台']['pose'],[2.5,1.5,math.pi/2])

    def test_rotated_map_origin_and_changed_localization_cloud(self):
        with tempfile.TemporaryDirectory() as directory:
            store=self.make_store(directory,[10.,20.,math.pi/2])
            store.save('bench',[9.5,22.5,0])
            with self.assertRaises(ValueError):store.save('wall',[9.5,20.5,0])
            (Path(directory)/'map.pcd').write_bytes(b'new localization coordinate frame')
            with self.assertRaises(ValueError):store.save('new',[9.5,22.5,0])
            updated=StationStore(store.map_yaml,store.path)
            with self.assertRaises(ValueError):updated.load()

    def test_exact_action_id_before_or_after_status_never_steals_another_target(self):
        for request_first in (True,False):
            metrics=Metrics(expand_config({}),'simulation',10.,None,start_mono=100.)
            target=dict(goal_id='a'*32,frame_id='map',pose=[1.,2.,.3],name='bench',cycle=2)
            if request_first:metrics.named_target(target)
            a=metrics.ensure_goal('a'*32,'navigate_to_pose',10.,100.,10.)
            b=metrics.ensure_goal('b'*32,'navigate_to_pose',10.,100.,10.)
            metrics.named_target(target);metrics.named_target(target)
            self.assertEqual((a['target_source'],a['target_name'],a['target_cycle']),('named_station','bench',2))
            self.assertEqual(a['target_x_m'],1.)
            self.assertFalse(b['target_source'])
            self.assertEqual(len(metrics.goals),2)
            self.assertEqual(len(metrics.named_targets),1)

    def test_station_report_excludes_canceled_goals_and_keeps_names_escaped(self):
        with tempfile.TemporaryDirectory() as directory:
            folder=Path(directory)
            fields=['goal_id','target_name','target_cycle','result','action_status','target_source',
                    'position_error_m','yaw_error_deg','partial']
            with (folder/'goals.csv').open('w') as stream:
                writer=csv.DictWriter(stream,fieldnames=fields);writer.writeheader()
                for i,(result,error,status) in enumerate([('succeeded',.02,4),('failed',.8,6),('canceled',9,5)]):
                    writer.writerow(dict(goal_id=str(i),target_name='<bench>',target_cycle=i+1,result=result,
                        position_error_m=error,yaw_error_deg=1,action_status=status,target_source='named_station',partial=0))
            report=build_report(folder,dict(mode='hardware',finished_at='2026-10-26',hardware=expand_config({}))).read_text()
            summary=report.split('id="stations"')[1].split('</section>')[0]
            self.assertIn('&lt;bench&gt;',summary);self.assertIn('1 / 2',summary)
            self.assertIn('2.0 ～ 2.0',summary);self.assertNotIn('900.0',summary)
            self.assertNotIn('本轮没有可用于到达核验的完整真值记录',report)


class PrecisionSamplingTests(unittest.TestCase):
    def test_thin_wall_faces_are_not_averaged_into_wall_middle(self):
        from g1_nav.simulation.maps import make_localization_map
        world=ET.fromstring('<world><model name="wall"><static>true</static><pose>.075 1 1 0 0 0</pose>'
            '<link name="body"><collision name="c"><geometry><box><size>.15 2 2</size></box></geometry>'
            '</collision></link></model></world>')
        config=expand_config({})
        with tempfile.TemporaryDirectory() as d:
            make_localization_map(world,Path(d),config)
            raw=(Path(d)/'map.pcd').read_bytes().split(b'DATA binary\n',1)[1]
            p=np.frombuffer(raw,dtype='<f4').reshape(-1,3)
            p=p[(p[:,1]>.5)&(p[:,1]<1.5)&(p[:,2]>.5)&(p[:,2]<1.5)]
            def centres(leaf):
                _,ids=np.unique(np.floor(p/leaf).astype('i8'),axis=0,return_inverse=True)
                return np.bincount(ids,weights=p[:,0])/np.bincount(ids)
            # Reproduce the former 7.5 cm phantom surface, then check current
            # shared defaults against the unchanged CAD prior.
            self.assertAlmostEqual(float(np.median(centres(.2))),.075,places=5)
            x=centres(config['gicp']['map_voxel_size'])
            self.assertTrue(np.all(np.minimum(abs(x),abs(x-.15))<1e-5))
            self.assertGreater(config['gicp']['scan_voxel_size'],0)


class SensorExtrinsicsTests(unittest.TestCase):
    def test_internal_imu_offset_is_inverted_for_lidar_to_imu_conversion(self):
        config=expand_config({})
        rotation=np.asarray(config['lidar_in_imu_rotation']).reshape(3,3)
        # Livox specifies the IMU origin expressed in the LiDAR frame.
        imu_in_lidar=-rotation.T@np.asarray(config['lidar_in_imu_translation'])
        np.testing.assert_allclose(imu_in_lidar,[.011,.02329,-.04412],atol=1e-9)

    def test_sensor_geometry_agrees_with_selected_official_urdf_at_zero_waist(self):
        root=ROOT
        profile=yaml.safe_load((root/'config/robot_models.yaml').read_text())['profiles']['g1_29dof_rev_1_0']
        tree=ET.parse(ROOT/'src/g1_description'/profile['urdf_relative_path']).getroot()
        frames={'pelvis':np.eye(4)};pending=list(tree.findall('joint'))
        while pending:
            changed=False
            for joint in pending[:]:
                parent=joint.find('parent').get('link')
                if parent not in frames:continue
                origin=joint.find('origin');matrix=np.eye(4)
                if origin is not None:
                    matrix[:3,3]=[float(v) for v in origin.get('xyz','0 0 0').split()]
                    matrix[:3,:3]=rotation_from_rpy(np.rad2deg([float(v) for v in origin.get('rpy','0 0 0').split()]))
                frames[joint.find('child').get('link')]=frames[parent]@matrix
                pending.remove(joint);changed=True
            self.assertTrue(changed)
        base_root=np.eye(4);base_root[:3,3]=profile['base_to_root_xyz']
        base_root[:3,:3]=rotation_from_rpy(profile['base_to_root_rpy_deg'])
        expected=base_root@frames['mid360_link'];rotation,position=sensor_in_base(expand_config({}))
        np.testing.assert_allclose(rotation,expected[:3,:3],atol=1e-8)
        np.testing.assert_allclose(position,expected[:3,3],atol=1e-6)


class TruthAssociationTests(unittest.TestCase):
    def test_use_same_timestamp_instead_of_latest_truth(self):
        s=GroundTruthSamples();s.add(1.,(2.,3.,math.radians(179)),(.2,0.,.1))
        s.add(1.02,(2.02,3.,math.radians(-179)),(.4,0.,.2))
        v=s.at(1.01)
        self.assertAlmostEqual(v['pose'][0],2.01)
        self.assertAlmostEqual(abs(v['pose'][2]),math.pi)
        self.assertAlmostEqual(v['velocity'][0],.3)
        self.assertIsNone(s.at(1.03));self.assertIsNone(s.at(.99))

    def test_missing_stale_or_gapped_truth_never_becomes_zero_error(self):
        s=GroundTruthSamples();self.assertIsNone(s.at(1.))
        s.add(1.,(0.,0.,0.),(0.,0.,0.));s.add(2.,(1.,0.,0.),(0.,0.,0.))
        self.assertIsNone(s.at(1.5));self.assertIsNone(s.latest(3.,.4))


class ReadableReportTests(unittest.TestCase):
    def test_slow_simulation_observations_remain_fresh_but_paused_data_expires(self):
        simulated=ObservationFreshness(True)
        self.assertTrue(simulated.valid(1.,10.,10.,1.1,.4))
        # Only .1 sim seconds elapsed while the PC spent .8 real seconds.
        self.assertTrue(simulated.valid(1.,10.,10.8,1.2,.4))
        self.assertFalse(simulated.valid(1.,10.,11.5,1.2,.4))
        self.assertFalse(simulated.valid(1.,10.,11.6,1.5,.4))
        hardware=ObservationFreshness(False)
        self.assertFalse(hardware.valid(1.,10.,10.8,1.2,.4))

    def test_report_shows_recorded_dimensions_and_travel_for_interrupted_goal(self):
        with tempfile.TemporaryDirectory() as d:
            directory=Path(d)
            with (directory/'goals.csv').open('w') as f:
                w=csv.DictWriter(f,fieldnames=['goal_id','result','distance_m','duration_s','sim_duration_s'])
                w.writeheader();w.writerow(dict(goal_id='a',result='interrupted',distance_m=11.49,duration_s=187,sim_duration_s=80))
            original=(directory/'goals.csv').read_bytes()
            context=dict(mode='mujoco',hardware={'simulation':{
                'scene_dimensions':{'length_front_m':22.25,'corridor_width_m':2.95},'dimension_basis':'PCD原始尺度'}})
            page=build_report(directory,context).read_text()
            for value in ('11.49 m','实验室前侧净长 22.25 m','走廊净宽 2.95 m',
                          '现实 187.0 s','仿真 80.0 s','实时倍率 0.43×'):
                self.assertIn(value,page)
            self.assertEqual(original,(directory/'goals.csv').read_bytes())

    def test_position_and_heading_choose_measurement_sources_independently(self):
        from g1_nav.evaluation.report import goal_table
        goal = dict(result='succeeded', position_error_m=.02, yaw_error_deg=2.5)
        for is_simulation, observed, source in (
            (True, dict(truth_position_error_m=.033), '仿真真值'),
            (False, dict(manual_position_error_cm=3.3), '独立实测'),
        ):
            with self.subTest(source=source):
                page, _ = goal_table([{**goal, **observed}], {}, is_simulation)
                self.assertIn(f'<td data-label="位置误差"><strong>3.3 cm</strong><small>{source}</small>', page)
                self.assertIn('<td data-label="朝向误差"><strong>2.5°</strong><small>定位估计</small>', page)

    def test_report_shows_this_runs_door_seed_and_states(self):
        with tempfile.TemporaryDirectory() as d:
            directory=Path(d)
            context=dict(mode='mujoco',hardware={'simulation':{'doors':dict(mode='random',seed=17,
                states=dict(west_entry='open',middle_entry='closed',east_entry='open'))}})
            page=build_report(directory,context).read_text()
            for value in ('西门开启','中门关闭','东门开启','随机种子 17'):
                self.assertIn(value,page)

    def test_speed_trend_does_not_fill_outages_or_mix_in_truth_oscillations(self):
        rows=[dict(t_s=t,goal_id='a' if t<3 else 'b',vx_mps=v,vy_mps=0,wz_rps=0,truth_speed_mps=9)
              for t,v in [(0,0),(.5,.4),(1,0),(1.5,.4),(2,0),(10,.8),(10.5,.8),(11,.8)]]
        trend=report_speed_trend(rows)
        self.assertEqual([x for x in trend['t'] if math.isfinite(x)],[.5,1.5,10.5])
        self.assertTrue(any(math.isnan(x) for x in trend['speed']))
        np.testing.assert_allclose([x for x in trend['speed'] if math.isfinite(x)],[.2,.2,.8])
        self.assertEqual(rows[1]['truth_speed_mps'],9)

    def test_missing_speed_is_blank_and_goal_changes_are_not_joined(self):
        self.assertFalse(report_speed_trend([dict(t_s=0),dict(t_s=.2)])['speed'])
        self.assertFalse(report_speed_trend([dict(t_s=0,goal_id='a',vx_mps=.5,vy_mps=0),
                                            dict(t_s=.2,goal_id='b',vx_mps=.5,vy_mps=0)])['speed'])
        p,y,basis=report_arrival_values(dict(position_error_m='.02',yaw_error_deg='1'),True)
        self.assertEqual((p,y,basis),(.02,1.,'定位估计'))

    def test_report_keeps_truth_failure_visible_and_never_rewrites_csv(self):
        with tempfile.TemporaryDirectory() as d:
            directory=Path(d)
            fields=['goal_id','result','action_status','target_source','position_error_m','yaw_error_deg',
                    'truth_position_error_m','truth_yaw_error_deg','truth_arrival_ok','duration_s','mean_speed_mps',
                    'failure_reason','failure_source']
            with (directory/'goals.csv').open('w') as f:
                w=csv.DictWriter(f,fieldnames=fields);w.writeheader()
                w.writerow(dict(goal_id='a',result='succeeded',action_status=4,target_source='goal_pose',
                    position_error_m=.02,yaw_error_deg=1,truth_position_error_m=.115,truth_yaw_error_deg=1,
                    truth_arrival_ok=0,duration_s=10,mean_speed_mps=.2))
                w.writerow(dict(goal_id='b',result='failed',action_status=6,failure_reason='目标在墙内',failure_source='recovery_status'))
            original=(directory/'goals.csv').read_bytes()
            context=dict(mode='mujoco',finished_at='2026-10-25T17:00:00',map_name='<test>',
                         hardware={'navigation':{'xy_goal_tolerance':.05,'yaw_goal_tolerance':.1}})
            page=build_report(directory,context).read_text()
            self.assertIn('真值超出容差',page);self.assertIn('11.5 cm',page)
            self.assertIn('目标在墙内',page);self.assertIn('1 个成功，1 个未到达',page)
            self.assertIn('data-result="attention"',page)
            self.assertNotIn('src="https://',page)
            self.assertEqual(context_from_report(directory/'report.html')['map_name'],'<test>')
            self.assertEqual((directory/'goals.csv').read_bytes(),original)


class GeometryTests(unittest.TestCase):
    def test_rectangle_shortcut_preserves_round_corners_and_custom_footprints(self):
        from g1_nav.robot.motion_safety import inside_padded_polygon
        rng=np.random.default_rng(1207)
        for polygon in ([[.1,.225],[.1,-.225],[-.1,-.225],[-.1,.225]],
                        [[.2,.3],[.2,-.1],[-.1,-.1],[-.1,.3]],
                        [[.2,.2],[.2,-.2],[-.2,-.2],[0.,0.]]):
            safety=MotionSafety(expand_config({'footprint':polygon}))
            points=np.vstack((rng.uniform(-.5,.5,(1000,2)),polygon))
            for padding in (0.,.06,.075):
                np.testing.assert_array_equal(safety._inside_body(points,padding),
                    inside_padded_polygon(points,np.asarray(polygon),padding))

    def test_batched_sweep_preserves_pose_checks_and_first_collision(self):
        from g1_nav.robot.motion_safety import inside_padded_polygon
        rng=np.random.default_rng(1206)
        safety=self.safety()
        for n in (1,17,300):
            for command in ((.3,.1,.4),(-.2,.1,-.5),(.01,0.,0.)):
                points=rng.uniform(-.8,.8,(n,2));measured=(.2,-.04,.1)
                expected=None
                for index,(x,y,yaw) in enumerate(safety._stopping_poses(command,.28,measured)):
                    c,s=math.cos(yaw),math.sin(yaw)
                    local=(points-[x,y])@np.array([[c,-s],[s,c]])
                    hit=inside_padded_polygon(local,safety.footprint,.06)
                    if hit.any():expected=(index,(x,y,yaw),int(np.flatnonzero(hit)[0]));break
                free=safety._sweep_is_free(points,command,.28,measured,padding=.06,record=True)
                self.assertEqual(free,expected is None)
                if expected is not None:
                    np.testing.assert_allclose(safety.observation['blocking_pose_xyyaw'],expected[1],atol=1e-12)
                    np.testing.assert_allclose(safety.observation['blocking_point_xy'],points[expected[2]].round(4))

    def test_tilt_cannot_project_a_high_clear_obstacle_into_the_planar_body(self):
        for roll,pitch,point in [(0.,6.,[.25,0.,1.2]),(-6.,0.,[0.,.4,1.2])]:
            with self.subTest(roll=roll,pitch=pitch):
                safety=self.safety()
                rotation=rotation_from_rpy([roll,pitch,0.])
                safety.history.clear();safety.add_odometry(1.,np.zeros(3),rotation)
                safety.points=np.array([point])
                output,reason,_=safety.limit((.02,0.,0.),(0.,0.,0.),1.05,1.05)
                self.assertIsNone(reason);self.assertEqual(output,(.02,0.,0.))
                np.testing.assert_allclose(safety.observation['nearest_points_xyz'][0],point,atol=.001)
                self.assertEqual(safety.observation['geometry_frame'],'base_footprint')

    def test_opposite_tilt_cannot_hide_a_real_planar_margin_intrusion(self):
        for roll,pitch,point in [(0.,-6.,[.14,0.,1.2]),(6.,0.,[0.,.26,1.2])]:
            with self.subTest(roll=roll,pitch=pitch):
                safety=self.safety();rotation=rotation_from_rpy([roll,pitch,0.])
                safety.history.clear();safety.add_odometry(1.,np.zeros(3),rotation)
                safety.points=np.array([point])
                output,reason,_=safety.limit((.02,0.,0.),(0.,0.,0.),1.05,1.05)
                self.assertEqual(output,(0.,0.,0.));self.assertEqual(reason,'collision_stopping_distance')
                self.assertEqual(safety.observation['blocking_stage'],'current_footprint')

    def test_scan_registration_keeps_full_pose_before_planar_projection(self):
        safety=self.safety();safety.sensor_rotation=np.eye(3);safety.sensor_position=np.zeros(3)
        yaw=35.;rotation=rotation_from_rpy([4.,6.,yaw]);position=np.array([2.,-3.,.08])
        planar=rotation_from_rpy([0.,0.,yaw]);relative=np.array([[.25,0.,1.2]])
        world=relative@planar.T+[position[0],position[1],0.]
        raw=(world-position)@rotation
        safety.history.clear();safety.add_odometry(1.,position,rotation);safety.add_cloud(1.,raw)
        np.testing.assert_allclose(safety.points,world,atol=1e-12)
        # Later body roll/pitch changes must not move a stationary wall in XY.
        safety.add_odometry(1.1,position,rotation_from_rpy([-4.,-6.,yaw]))
        _,reason,_=safety.limit((.02,0.,0.),(0.,0.,0.),1.1,1.1)
        self.assertIsNone(reason)
        np.testing.assert_allclose(safety.observation['nearest_points_xyz'],relative,atol=.001)

    def test_escape_uses_the_same_yaw_only_geometry_as_the_normal_gate(self):
        safety=self.safety();rotation=rotation_from_rpy([0.,6.,0.])
        safety.history.clear();safety.add_odometry(1.,np.zeros(3),rotation)
        safety.points=np.array([[.19,0.,1.2]])
        np.testing.assert_allclose(safety.escape_geometry([0.,0.,0.],[-.2,0.],1.05),[-.2,0.])
        self.assertTrue(safety.escape_preflight([0.,0.,0.],[-.2,0.],1.05,(0.,0.,0.)))

    def test_planning_contour_keeps_six_centimetres_without_square_corner_padding(self):
        from g1_nav.robot.motion_safety import polygon_clearance
        config=expand_config({})
        contour=np.asarray(planning_footprint(config))
        np.testing.assert_allclose(np.ptp(contour,axis=0),[.32,.57],atol=1e-9)
        # Every physical-body point plus a 6 cm circular offset is enclosed.
        angles=np.linspace(0,2*np.pi,721)
        for vertex in np.asarray(config['footprint']):
            circle=vertex+.06*np.column_stack((np.cos(angles),np.sin(angles)))
            self.assertTrue(np.all(polygon_clearance(circle,contour)<=1e-8))
        # Boundary remains at least the actual final guard margin from body.
        boundary=np.concatenate([a[None,:]+np.linspace(0,1,20)[:,None]*(z-a)
            for a,z in zip(contour,np.roll(contour,-1,axis=0))])
        self.assertGreaterEqual(polygon_clearance(boundary,np.asarray(config['footprint'])).min(),.06-1e-8)

    def test_configured_planning_margin_has_no_hidden_five_centimetre_floor(self):
        config=expand_config({'collision_guard':{'padding':.03}})
        np.testing.assert_allclose(np.ptp(planning_footprint(config),axis=0),[.26,.51],atol=1e-9)

    def safety(self):
        # These distance fixtures explicitly exercise the 20x45 cm rectangle.
        safety=MotionSafety(expand_config({'robot_length':.20,'robot_width':.45}))
        safety.history.append((1.,np.zeros(3),np.eye(3),np.array([0,0,0,1])))
        safety.cloud_stamp=1.
        return safety

    def test_separated_obstacle_behind_does_not_block_forward(self):
        safety=self.safety();safety.points=np.array([[-1.,.8,1.]])
        output,reason,_=safety.limit((.5,0,0),(.1,0,0),1.1,1.)
        self.assertIsNone(reason)
        self.assertEqual(output,(.5,0,0))

    def test_existing_margin_overlap_can_only_exit_with_a_checked_escape(self):
        safety=self.safety();safety.points=np.array([[.15,0.,.8]])
        intent=dict(start=[0.,0.,0.],target=[-.2,0.])
        self.assertEqual(safety.limit((.05,0.,0.),(0.,0.,0.),1.1,1.)[1],'collision_stopping_distance')
        self.assertTrue(safety.escape_preflight(intent['start'],intent['target'],1.1,(0.,0.,0.)))
        output,reason,_=safety.limit((-.05,0.,0.),(0.,0.,0.),1.1,2.,escape=intent)
        self.assertIsNone(reason);self.assertEqual(output,(-.05,0.,0.))
        self.assertTrue(safety.observation['margin_exit'])
        import json
        json.dumps(safety.observation,allow_nan=False)

    def test_margin_overlap_does_not_block_a_slow_motion_away_from_obstacle(self):
        safety=self.safety();safety.points=np.array([[-.15,0.,.8]])
        out,reason,_=safety.limit((.4,0.,0.),(0.,0.,0.),1.1,1.)
        self.assertIsNone(reason);self.assertGreater(out[0],.1);self.assertLessEqual(out[0],.15)
        self.assertTrue(safety.observation['receding_margin_exit'])
        self.assertEqual(safety.limit((-.05,0.,0.),(0.,0.,0.),1.1,2.)[1],'collision_stopping_distance')

    def test_receding_exception_keeps_body_budget_and_new_obstacle_padding(self):
        for points in ([[-.11,0.,.8]],[[-.15,0.,.8],[.16,0.,.8]]):
            safety=self.safety();safety.points=np.array(points)
            self.assertEqual(safety.limit((.05,0.,0.),(0.,0.,0.),1.1,1.)[1],
                             'collision_stopping_distance')

    def test_margin_exit_cannot_turn_toward_obstacle_or_cruise_parallel_to_a_wall(self):
        safety=self.safety();safety.points=np.array([[0.,.275,.8]])
        for command in ((0.,.05,0.),(.05,0.,0.)):
            self.assertEqual(safety.limit(command,(0.,0.,0.),1.1,1.)[1],
                             'collision_stopping_distance')

    def test_escape_does_not_allow_moving_toward_or_along_a_blocked_margin(self):
        for point,command in (([.15,0.,.8],(.05,0.,0.)),([0.,.27,.8],(0.,.05,0.))):
            safety=self.safety();safety.points=np.array([point])
            intent=dict(start=[0.,0.,0.],target=[-.2,0.])
            self.assertEqual(safety.limit(command,(0.,0.,0.),1.1,1.,escape=intent)[1],'collision_stopping_distance')

    def test_checked_escape_can_leave_contact_but_cannot_deepen_it(self):
        for x in (.09,.11):
            safety=self.safety();safety.points=np.array([[x,0.,.8]])
            self.assertIsNotNone(safety.escape_geometry([0.,0.,0.],[-.2,0.],1.1))
            self.assertIsNone(safety.escape_geometry([0.,0.,0.],[.2,0.],1.1))
        # A return inside the nominal outline is not a permanent deadlock.
        # A deeper overlap may be relieved, but not driven deeper.
        safety=self.safety();safety.points=np.array([[.07,0.,.7]])
        self.assertTrue(safety.escape_preflight([0.,0.,0.],[-.2,0.],1.1,(0.,0.,0.)))
        self.assertFalse(safety.escape_preflight([0.,0.,0.],[.2,0.],1.1,(0.,0.,0.)))

    def test_escape_rejects_a_new_obstacle_or_an_endpoint_without_full_padding(self):
        for points in ([[.15,0.,.8],[-.25,0.,.8]],[[.15,0.,.8],[-.35,0.,.8]]):
            safety=self.safety();safety.points=np.array(points)
            self.assertIsNone(safety.escape_geometry([0.,0.,0.],[-.2,0.],1.1))

    def test_short_exit_fits_between_obstacles_when_twenty_centimetres_does_not(self):
        safety=self.safety();safety.points=np.array([[.15,0.,.8],[-.28,0.,.8]])
        self.assertTrue(safety.escape_preflight([0.,0.,0.],[-.10,0.],1.1,(0.,0.,0.)))
        self.assertFalse(safety.escape_preflight([0.,0.,0.],[-.20,0.],1.1,(0.,0.,0.)))

    def test_escape_has_bounded_extent_and_keeps_original_sensor_deadline(self):
        safety=self.safety();safety.points=np.array([[.15,0.,.8]])
        self.assertIsNone(safety.escape_geometry([0.,0.,0.],[-.8,0.],1.1))
        self.assertTrue(safety.escape_preflight([0.,0.,0.],[-.5,0.],1.1,(0.,0.,0.)))
        self.assertIsNone(safety.escape_geometry([0.,0.,0.],[-.2,0.],1.41))
        self.assertTrue(safety.escape_preflight([.1,0.,0.],[-.2,0.],1.1,(0.,0.,0.)))
        self.assertFalse(safety.escape_preflight([.6,0.,0.],[.4,0.],1.1,(0.,0.,0.)))

    def test_escape_checks_measured_stopping_motion_and_command_limits(self):
        safety=self.safety();safety.points=np.array([[.15,0.,.8]])
        intent=dict(start=[0.,0.,0.],target=[-.2,0.])
        self.assertFalse(safety.escape_preflight(intent['start'],intent['target'],1.1,(.3,0.,0.)))
        for command in ((-.05,0.,.2),):
            self.assertEqual(safety.limit(command,(0.,0.,0.),1.1,1.,escape=intent)[1],'collision_stopping_distance')
        out,reason,_=safety.limit((-.16,0.,0.),(0.,0.,0.),1.1,1.,escape=intent)
        self.assertIsNone(reason);np.testing.assert_allclose(out,(-.15,0.,0.))
        out,reason,_=safety.limit((-.15,0.,0.),(0.,0.,0.),1.1,2.,escape=intent)
        self.assertIsNone(reason);self.assertEqual(out,(-.15,0.,0.))

    def test_escape_bearing_change_is_capped_without_a_false_stop(self):
        safety=self.safety();safety.points=np.array([[2.,0.,.8]])
        intent=dict(start=[0.,0.,0.],target=[-.10,-.10])
        # Recorded last-goal command: the per-axis smoother produces a vector
        # of 0.154 m/s although the behavior's own vector was capped at 0.15.
        command=(-.068,-.138,-.038)
        out,reason,_=safety.limit(command,(-.06,-.05,0.),1.1,1.,escape=intent)
        self.assertIsNone(reason)
        self.assertAlmostEqual(math.hypot(*out[:2]),.15)
        self.assertAlmostEqual(out[0]/out[1],command[0]/command[1])
        safety.points=np.array([[-.12,-.23,.8]])
        self.assertEqual(safety.limit(command,(0.,0.,0.),1.1,2.,escape=intent)[1],
                         'collision_stopping_distance')

    def test_zero_request_does_not_create_a_collision_pulse_or_extend_release(self):
        safety=self.safety();safety.points=np.array([[.15,0.,.8]])
        before=safety.observation.copy()
        self.assertEqual(safety.limit((0.,0.,0.),(.03,0.,0.),1.1,1.)[:2],((0.,0.,0.),None))
        self.assertEqual(safety.observation,before)
        # A request toward the same point still receives immediate protection.
        self.assertEqual(safety.limit((.05,0.,0.),(.03,0.,0.),1.1,1.)[1],
                         'collision_stopping_distance')

    def test_escape_preflight_never_changes_the_guard_or_sends_output(self):
        safety=self.safety();safety.points=np.array([[.15,0.,.8]])
        before=safety.observation.copy()
        self.assertTrue(safety.escape_preflight([0.,0.,0.],[-.2,0.],1.1,(0.,0.,0.)))
        self.assertEqual(safety.observation,before)

    def test_raw_preflight_proves_clearance_for_a_raster_padding_area_increase(self):
        safety=self.safety();safety.points=np.array([[.175,.324,.8]])
        self.assertTrue(safety.escape_preflight([0.,0.,0.],[-.3,.03],1.1,(0.,0.,0.)))

    def test_longer_exit_is_checked_in_full_and_cannot_cross_a_new_obstacle(self):
        safety=self.safety()
        safety.points=np.array([[x,y,.8] for x in np.linspace(-.3,.3,13) for y in (-.29,.29)])
        self.assertTrue(safety.escape_preflight([0.,0.,0.],[.5,0.],1.1,(0.,0.,0.)))
        safety.points=np.vstack([safety.points,[.4,0.,.8]])
        self.assertFalse(safety.escape_preflight([0.,0.,0.],[.5,0.],1.1,(0.,0.,0.)))

    def test_recovery_can_pass_a_side_wall_while_keeping_full_new_obstacle_clearance(self):
        safety=self.safety();safety.points=np.array([[0.,.45,.8],[.45,0.,.8]])
        # The map chooses the exit. A closer wall is fine while its full
        # 6 cm margin remains clear; nearest-point improvement is redundant.
        self.assertTrue(safety.escape_preflight([0.,0.,0.],[.2,0.],1.1,(0.,0.,0.)))
        self.assertTrue(safety.escape_preflight([0.,0.,0.],[-.2,0.],1.1,(0.,0.,0.)))

    def test_raw_preflight_does_not_require_the_static_blocker_to_be_visible(self):
        safety=self.safety();safety.points=np.array([[2.,0.,.8]])
        self.assertTrue(safety.escape_preflight([0.,0.,0.],[-.2,0.],1.1,(0.,0.,0.)))
        safety.cloud_stamp=.5
        self.assertFalse(safety.escape_preflight([0.,0.,0.],[-.2,0.],1.1,(0.,0.,0.)))

    def test_lateral_escape_tolerates_safe_opposite_sway_but_not_body_contact(self):
        safety=self.safety();safety.points=np.array([[0.,.275,.8]])
        intent=dict(start=[0.,0.,0.],target=[0.,-.2])
        measured=(0.,.025,0.)
        self.assertTrue(safety.escape_preflight(intent['start'],intent['target'],1.1,measured))
        out,reason,_=safety.limit((0.,-.04,0.),measured,1.1,1.,escape=intent)
        self.assertIsNone(reason);self.assertEqual(out,(0.,-.04,0.))
        safety.points=np.array([[0.,.225,.8]])
        out,reason,_=safety.limit((0.,-.04,0.),measured,1.1,2.,escape=intent)
        self.assertEqual(out,(0.,0.,0.));self.assertEqual(reason,'collision_stopping_distance')

    def test_checked_escape_tolerates_brief_sway_across_the_padding_boundary(self):
        safety=self.safety();safety.points=np.array([[0.,-.287,.8]])
        intent=dict(start=[0.,0.,0.],target=[0.,.2])
        command=(0.,.10,0.);measured=(0.,-.06,0.)
        self.assertEqual(safety.limit(command,measured,1.1,1.,escape=intent)[:2],(command,None))
        stopped=((0.,0.,0.),'collision_stopping_distance')
        self.assertEqual(safety.limit(command,measured,1.1,1.)[:2],stopped)
        self.assertEqual(safety.limit(command,(0.,-.12,0.),1.1,1.,escape=intent)[:2],stopped)
        intent['target']=[-.2,0.]
        self.assertEqual(safety.limit((-.10,0.,0.),measured,1.1,1.,escape=intent)[:2],stopped)

    def test_escape_rotation_cannot_deepen_a_near_contact(self):
        safety=self.safety();safety.points=np.array([[.11,.20,.8]])
        intent=dict(start=[0.,0.,0.],target=[-.2,0.])
        out,reason,_=safety.limit((-.01,0.,-.12),(0.,0.,0.),1.1,1.,escape=intent)
        self.assertEqual(out,(0.,0.,0.));self.assertEqual(reason,'collision_stopping_distance')

    def test_safe_acceleration_lag_toward_escape_endpoint_does_not_cancel_action(self):
        safety=self.safety();safety.points=np.array([[.15,0.,.8]])
        intent=dict(start=[0.,0.,0.],target=[-.2,0.])
        # Bearing correction is checked geometrically, without banning a
        # direction merely because a lateral component is present.
        out,reason,_=safety.limit((-.04,.004,0.),(0.,0.,0.),1.1,1.,escape=intent)
        self.assertIsNone(reason);self.assertEqual(out,(-.04,.004,0.))
        out,reason,_=safety.limit((-.04,.02,0.),(0.,0.,0.),1.1,2.,escape=intent)
        self.assertIsNone(reason);self.assertEqual(out,(-.04,.02,0.))
        out,reason,_=safety.limit((.04,0.,0.),(0.,0.,0.),1.1,2.,escape=intent)
        self.assertEqual(out,(0.,0.,0.));self.assertEqual(reason,'collision_stopping_distance')

    def test_malformed_escape_intent_fails_closed_without_exception(self):
        safety=self.safety();safety.points=np.array([[.15,0.,.8]])
        self.assertEqual(safety.limit((-.04,0.,0.),(0.,0.,0.),1.1,1.,escape={})[1],
                         'collision_stopping_distance')

    def test_actual_obstacle_in_braking_sweep_stops(self):
        safety=self.safety();safety.points=np.array([[.35,0.,1.]])
        output,reason,_=safety.limit((.5,0,0),(.5,0,0),1.1,1.)
        self.assertEqual(output,(0.,0.,0.))
        self.assertEqual(reason,'collision_stopping_distance')

    def test_normal_guard_stop_records_which_geometry_failed(self):
        safety=self.safety();safety.points=np.array([[.15,0.,1.]])
        output,reason,_=safety.limit((.2,0.,0.),(0.,0.,0.),1.1,1.)
        self.assertEqual(output,(0.,0.,0.));self.assertEqual(reason,'collision_stopping_distance')
        self.assertEqual(safety.observation['blocking_stage'],'current_footprint')
        self.assertAlmostEqual(safety.observation['minimum_gap_m'],.05)
        self.assertAlmostEqual(safety.observation['reference_gap_m'],.06)

    def test_stale_geometry_never_authorizes_motion(self):
        safety=self.safety();safety.points=np.empty((0,3))
        output,reason,_=safety.limit((.5,0,0),(0.,0.,0.),2.,2.)
        self.assertEqual(output,(0.,0.,0.))
        self.assertEqual(reason,'obstacle_geometry_stale')

    def test_voxel_shell_does_not_trap_a_clear_retreat(self):
        # Captured beside a pedestrian: actual return is 6.7 cm beyond the
        # 22.5 cm body side, but voxel + approximation margin reports overlap.
        safety=self.safety();safety.points=np.array([[.082,.292,.86]])
        output,reason,_=safety.limit((.025,-.02,0.),(0.,0.,0.),1.1,1.)
        self.assertIsNone(reason)
        self.assertEqual(output,(.025,-.02,0.))
        self.assertTrue(safety.observation['exact_recheck'])

    def test_original_six_cm_margin_still_blocks_approaching_an_existing_overlap(self):
        safety=self.safety();safety.points=np.array([[.082,.275,.86]])
        output,reason,_=safety.limit((0.,.02,0.),(0.,0.,0.),1.1,1.)
        self.assertEqual(output,(0.,0.,0.))
        self.assertEqual(reason,'collision_stopping_distance')

    def test_precise_recheck_does_not_allow_approaching_a_person(self):
        safety=self.safety();safety.points=np.array([[.082,.292,.86]])
        output,reason,_=safety.limit((0.,.25,0.),(0.,0.,0.),1.1,1.)
        self.assertEqual(output,(0.,0.,0.))
        self.assertEqual(reason,'collision_stopping_distance')

    def test_actual_moving_braking_sweep_is_still_checked(self):
        safety=self.safety();safety.points=np.array([[.17,0.,.86]])
        output,reason,_=safety.limit((-.12,0.,0.),(.3,0.,0.),1.1,1.)
        self.assertEqual(output,(0.,0.,0.))
        self.assertEqual(reason,'collision_stopping_distance')

    def test_brief_missing_person_is_not_instant_clearance_or_permanent_ghost(self):
        safety=self.safety();safety.sensor_rotation=np.eye(3);safety.sensor_position=np.zeros(3)
        for stamp in (1.1,1.2,1.31):
            safety.add_odometry(stamp,np.zeros(3),np.eye(3))
        safety.add_cloud(1.,np.array([[.35,0.,.8]]))
        safety.add_cloud(1.1,np.empty((0,3)))
        self.assertEqual(safety.limit((.5,0,0),(.5,0,0),1.1,1.1)[1],'collision_stopping_distance')
        safety.add_cloud(1.31,np.empty((0,3)))
        # Once the bounded observation memory expires, a freshly checked
        # clear sweep can resume without another independent stop timer.
        self.assertIsNone(safety.limit((.5,0,0),(0.,0.,0.),1.31,1.31)[1])

    def test_duplicate_scan_cannot_push_a_person_out_of_observation_memory(self):
        safety=self.safety();safety.sensor_rotation=np.eye(3);safety.sensor_position=np.zeros(3)
        safety.add_cloud(1.,np.array([[.15,0.,.8]]))
        for _ in range(5):safety.add_world_cloud(1.,np.empty((0,3)))
        self.assertEqual(len(safety.points),1)
        self.assertEqual(safety.limit((.1,0.,0.),(0.,0.,0.),1.1,1.1)[1],'collision_stopping_distance')

    def test_near_obstacle_can_decelerate_below_quarter_speed_without_a_stop(self):
        # Check both longitudinal directions and lateral stepping: the latter
        # is also used by the recovery controller beside a bench.
        for command,point in [((.5,0.,0.),[.20,0.,.8]),
                              ((-.5,0.,0.),[-.20,0.,.8]),
                              ((0.,.25,0.),[0.,.305,.8]),
                              ((0.,-.25,0.),[0.,-.305,.8])]:
            with self.subTest(command=command):
                safety=self.safety();safety.points=np.array([point])
                out,reason,scale=safety.limit(command,(0.,0.,0.),1.1,1.1)
                self.assertIsNone(reason)
                self.assertGreater(scale,0.)
                self.assertLess(scale,.25)
                reaction=safety.reaction_time+.1
                for initial in (None,(0.,0.,0.)):
                    self.assertTrue(safety._sweep_is_free(safety.points[:,:2],out,reaction,
                                    initial_velocity=initial,padding=safety.padding))
                # A lower request cannot erase the actual stopping distance.
                moving=tuple(v*.6 for v in command)
                out,reason,_=safety.limit(command,moving,1.1,1.1)
                self.assertEqual(out,(0.,0.,0.))
                self.assertEqual(reason,'collision_stopping_distance')

    def test_braking_speed_is_refined_between_coarse_safe_and_unsafe_levels(self):
        safety=self.safety();safety.points=np.array([[.5,0.,.8]])
        command=(.5,0.,0.);out,reason,scale=safety.limit(command,(0.,0.,0.),1.1,1.1)
        self.assertIsNone(reason);self.assertGreater(scale,.75);self.assertLess(scale,1.)
        self.assertTrue(safety._sweep_is_free(safety.points[:,:2],out,.3,padding=.06))
        self.assertTrue(safety._sweep_is_free(safety.points[:,:2],out,.3,(0.,0.,0.),padding=.06))
        safety.points=np.array([[.15,0.,.8]])
        self.assertEqual(safety.limit(command,(0.,0.,0.),1.1,1.1)[1],'collision_stopping_distance')


class ResumeTests(unittest.TestCase):
    def test_resume_starts_from_approved_zero(self):
        result=ramp_rearmed_command((.5,.25,.5),(0.,0.,0.),.05,expand_config({}))
        np.testing.assert_allclose(result,(.025,.020,.025))

    def test_emergency_zero_is_not_delayed(self):
        self.assertEqual(ramp_rearmed_command((0.,0.,0.),(.5,.2,.5),.05,expand_config({})),(0.,0.,0.))

    def test_reversal_decelerates_instead_of_suddenly_clearing_an_axis(self):
        previous=(.1,0.,0.);config=expand_config({});values=[]
        for _ in range(8):
            output=ramp_rearmed_command((-.2,0.,0.),previous,.05,config)
            self.assertLessEqual(abs(output[0]-previous[0]),.025+1e-9)
            values.append(output[0]);previous=output
        self.assertAlmostEqual(values[0],.075)
        self.assertLess(values[-1],0.)

    def test_stopping_translation_while_turning_is_gradual(self):
        result=ramp_rearmed_command((0.,0.,.2),(.2,.1,.2),.05,expand_config({}))
        np.testing.assert_allclose(result,(.175,.08,.2))

    def test_collision_protection_can_override_normal_ramp_immediately(self):
        safety=MotionSafety(expand_config({}));safety.cloud_stamp=1.
        safety.history.append((1.,np.zeros(3),np.eye(3),np.array([0,0,0,1])))
        safety.points=np.array([[.35,0.,1.]])
        ramp=ramp_rearmed_command((.2,0.,0.),(.5,0.,0.),.05,expand_config({}))
        output,reason,_=safety.limit(ramp,(.5,0.,0.),1.1,1.)
        self.assertEqual(output,(0.,0.,0.))
        self.assertEqual(reason,'collision_stopping_distance')


class WaitingMetricsTests(unittest.TestCase):
    def test_intentional_wait_does_not_fake_command_timeouts(self):
        row=dict(state='blocked', blocked='cmd|controller|cloud', recovery_state='waiting_route')
        self.assertFalse(navigation_fault(row, 'cmd'))
        self.assertFalse(navigation_fault(row, 'controller'))
        self.assertTrue(navigation_fault(row, 'cloud'))

    def test_following_still_reports_command_timeouts(self):
        self.assertTrue(navigation_fault(dict(state='blocked', blocked='cmd', recovery_state='following'), 'cmd'))

    def test_near_goal_waits_do_not_hide_behind_precision_adjustment(self):
        for reason, recovery, state, blocked in (
            ('waiting_route', 'waiting_route', 'blocked', 'cmd|controller'),
            ('escaping', 'escaping', 'commanding_motion', ''),
            ('collision_stopping_distance', 'following', 'blocked', 'collision_stopping_distance'),
            (None, 'following', 'commanding_motion', ''),
        ):
            with self.subTest(reason=reason):
                writer = SimpleNamespace(put=lambda *args: None)
                metrics = Metrics(expand_config({}), 'hardware', 0., writer, start_mono=100.)
                metrics.target((1., 0., 0.), 0.)
                metrics.status('navigate_to_pose', [('goal', 0., 2)], 100., 0.)
                metrics.sample({}, 100., (.7, 0., 0.),
                               dict(velocity=(.12, 0., 0.), x=.7, y=0., stamp=0.))
                for i in range(1, 9):
                    t = .2*i
                    metrics.sample(dict(state=state, recovery_state=recovery, blocked=blocked), 100.+t,
                                   (.85, 0., .4), dict(velocity=(.005, 0., 0.), x=.85, y=0., stamp=t))
                for i in range(9, 17):
                    t = .2*i
                    metrics.sample(dict(state='nav2_zero_command', recovery_state='following'), 100.+t,
                                   (1., 0., 0.), dict(velocity=(0., 0., 0.), x=1., y=0., stamp=t))
                g = metrics.goals['goal']
                self.assertEqual(g['pause_count'], int(reason is not None))
                self.assertAlmostEqual(g['pause_time_s'], 1.8 if reason else 0.)
                self.assertEqual(dict(g['_pause_reasons']), {reason: 1} if reason else {})


class ClockTests(unittest.TestCase):
    class Writer:
        def put(self,*args): pass

    def metrics(self):
        return Metrics(expand_config({}),'mujoco',0.,self.Writer(),start_mono=100.)

    def test_half_speed_simulation_preemption(self):
        metrics=self.metrics();metrics.observe_clock(102.,1.)
        metrics.status('navigate_to_pose',[('old',1.,2)],102.,1.)
        metrics.observe_clock(110.,5.);metrics.preemptions.append(5.)
        metrics.status('navigate_to_pose',[('old',1.,6),('new',5.,2)],110.,5.)
        self.assertTrue(metrics.replaced(metrics.goals['old']))
        self.assertEqual(metrics.goals['old']['start_s'],2.)
        self.assertEqual(metrics.goals['old']['_end_ros'],5.)

    def test_abort_without_preemption_stays_failed(self):
        metrics=self.metrics()
        metrics.status('navigate_to_pose',[('old',1.,2)],102.,1.)
        metrics.status('navigate_to_pose',[('old',1.,6)],110.,5.)
        self.assertFalse(metrics.replaced(metrics.goals['old']))

    def test_velocity_integrates_simulation_seconds(self):
        metrics=self.metrics()
        metrics.status('navigate_to_pose',[('old',0.,2)],100.,0.)
        for i in range(21):
            wall=i*.2;sim=wall*.5
            metrics.sample({},100.+wall,(sim*.2,0.,0.),
                dict(velocity=(.2,0.,0.),x=sim*.2,y=0.,stamp=sim),sim)
        self.assertAlmostEqual(metrics.goals['old']['velocity_distance_m'],.4)
        self.assertAlmostEqual(metrics.goals['old']['distance_m'],.4)


class EvaluationReportTests(unittest.TestCase):
    class Writer:
        def __init__(self): self.rows=[]
        def put(self,kind,row): self.rows.append((kind,row.copy()))

    def test_truth_tolerance_is_reported_separately_from_action_success(self):
        writer=self.Writer();m=Metrics(expand_config({}),'mujoco',0.,writer,start_mono=100.)
        m.target((1.,2.,0.),0.);m.status('navigate_to_pose',[('a',0.,2)],100.,0.)
        m.status('navigate_to_pose',[('a',0.,4)],101.,1.,terminal_pose=(1.,2.,0.),terminal_truth=(1.115,2.,0.))
        m.close(101.1,None,1.1)
        row=next(row for kind,row in writer.rows if kind=='goal')
        self.assertEqual(row['result'],'succeeded')
        self.assertAlmostEqual(row['truth_position_error_m'],.115)
        self.assertEqual(row['truth_arrival_ok'],0)
        self.assertAlmostEqual(row['end_localization_error_m'],.115)

    def test_hardware_without_external_truth_keeps_truth_fields_blank(self):
        writer=self.Writer();m=Metrics(expand_config({}),'hardware',0.,writer,start_mono=100.)
        m.target((1.,2.,0.),0.);m.status('navigate_to_pose',[('a',0.,2)],100.,0.)
        m.status('navigate_to_pose',[('a',0.,4)],101.,1.,terminal_pose=(1.,2.,0.))
        m.close(101.1,None,1.1)
        row=next(row for kind,row in writer.rows if kind=='goal')
        self.assertEqual(row['truth_position_error_m'],'')
        self.assertEqual(row['truth_arrival_ok'],'')

    def test_stationary_average_uses_the_same_samples_for_estimate_and_truth(self):
        writer=self.Writer();config=expand_config({'navigation':{'xy_goal_tolerance':.05,'yaw_goal_tolerance':.1}})
        m=Metrics(config,'mujoco',0.,writer,start_mono=100.)
        m.target((1.,2.,0.),0.);m.status('navigate_to_pose',[('a',0.,2)],100.,0.)
        m.status('navigate_to_pose',[('a',0.,4)],101.,1.,terminal_pose=(1.,2.,0.),terminal_truth=(1.02,2.,0.))
        for i in range(10):
            p=(1.+.01*i,2.,0.)
            m.sample({},101.+i*.1,p,dict(velocity=(0.,0.,0.),x=p[0],y=p[1],stamp=1.+i*.1),
                1.+i*.1,truth=(p[0]+.02,p[1],p[2]))
        row=next(row for kind,row in writer.rows if kind=='goal')
        self.assertEqual(row['truth_measurement'],'stationary_mean_0.8s')
        self.assertAlmostEqual(row['truth_end_x_m']-row['end_x_m'],.02)
        self.assertAlmostEqual(row['end_localization_error_m'],.02)

    def test_physics_contact_is_failure_even_if_action_has_no_terminal_status(self):
        for reason,obstacle in [('pedestrian_contact','person_1'),('obstacle_contact','chair')]:
            with self.subTest(reason=reason):
                writer=self.Writer();m=Metrics(expand_config({}),'mujoco',0.,writer,start_mono=100.)
                m.status('navigate_to_pose',[('a',0.,2)],100.,0.)
                m.diagnostic('controller_server','Optimizer fail to compute path',100.8)
                m.simulation_failure(dict(failed=True,reason=reason,
                    contact_links=[dict(robot_link='left_elbow_link',obstacle=obstacle)]),101.,None,1.)
                m.close(102.,None,2.)
                rows=[row for kind,row in writer.rows if kind=='goal']
                self.assertEqual(len(rows),1)
                self.assertEqual(rows[0]['result'],'failed')
                self.assertEqual(rows[0]['failure_source'],'simulation_contact')
                self.assertIn('left_elbow_link',rows[0]['failure_reason'])

    def test_records_explicit_terminal_reason_without_turning_cancellation_into_failure(self):
        writer=self.Writer();m=Metrics(expand_config({}),'mujoco',0.,writer,start_mono=100.)
        m.status('navigate_to_pose',[('a',0.,2)],100.,0.)
        m.recovery(dict(state='goal_in_static_obstacle'),101.)
        m.status('navigate_to_pose',[('a',0.,6)],101.,1.)
        m.close(101.1,None,1.1)
        goal=next(row for kind,row in writer.rows if kind=='goal')
        self.assertIn('静态墙体',goal['failure_reason'])
        self.assertEqual(goal['failure_source'],'recovery_status')
        reason,source=goal_end_reason(dict(result='canceled',failure_reason=goal['failure_reason']),{})
        self.assertIn('取消',reason);self.assertEqual(source,'action_status')

    def test_contact_remains_failure_when_recovery_later_reaches_the_goal(self):
        writer=self.Writer();m=Metrics(expand_config({}),'mujoco',0.,writer,start_mono=100.)
        m.status('navigate_to_pose',[('a',0.,2)],100.,0.)
        m.simulation_failure(dict(failed=True,reason='obstacle_contact'),101.,(0.,0.,0.),1.)
        m.status('navigate_to_pose',[('a',0.,4)],105.,5.,terminal_pose=(1.,0.,0.))
        m.close(105.1,None,5.1)
        row=next(row for kind,row in writer.rows if kind=='goal')
        self.assertEqual(row['result'],'failed')
        self.assertEqual(row['failure_source'],'simulation_contact')

    def test_recovered_planning_error_does_not_label_success_or_later_failure(self):
        for terminal in [4,6]:
            writer=self.Writer();m=Metrics(expand_config({}),'mujoco',0.,writer,start_mono=100.)
            m.status('navigate_to_pose',[('a',0.,2)],100.,0.)
            m.diagnostic('controller_server','Failed to make progress',101.)
            m.status('navigate_to_pose',[('a',0.,terminal)],110.,10.)
            m.close(110.1,None,10.1)
            row=next(row for kind,row in writer.rows if kind=='goal')
            if terminal==4:self.assertFalse(row['failure_reason'])
            else:self.assertEqual(row['failure_source'],'unknown')

    def test_instant_rejection_keeps_reason_before_first_action_status(self):
        writer=self.Writer();m=Metrics(expand_config({}),'mujoco',0.,writer,start_mono=100.)
        m.recovery(dict(state='goal_cannot_fit'),100.02)
        m.status('navigate_to_pose',[('a',0.,6)],100.05,.05)
        m.close(100.1,None,.1)
        row=next(row for kind,row in writer.rows if kind=='goal')
        self.assertEqual(row['failure_source'],'recovery_status')
        self.assertIn('轮廓',row['failure_reason'])

    def test_rejection_reason_is_not_reused_for_a_later_goal(self):
        writer=self.Writer();m=Metrics(expand_config({}),'mujoco',0.,writer,start_mono=100.)
        m.recovery(dict(state='goal_cannot_fit'),100.)
        m.status('navigate_to_pose',[('b',2.,6)],102.1,2.1)
        m.close(102.2,None,2.2)
        row=next(row for kind,row in writer.rows if kind=='goal')
        self.assertEqual(row['failure_source'],'unknown')

    def test_old_report_reads_terminal_evidence_even_with_missing_goal_id(self):
        with tempfile.TemporaryDirectory() as d:
            goals=[dict(goal_id='failed',result='failed',start_s='0',end_s='1234.6')]
            with (Path(d)/'trace.csv').open('w') as f:
                w=csv.DictWriter(f,fieldnames=['t_s','goal_id','event','recovery_state']);w.writeheader()
                for i in range(15000):
                    w.writerow(dict(t_s=i*.1,goal_id='',event='',recovery_state=
                        'goal_cannot_fit' if i==12346 else ''))
            add_failure_evidence(goals,d,{})
            self.assertEqual(goals[0]['failure_source'],'recovery_status')
            self.assertIn('安全站位',goals[0]['failure_reason'])

    def test_wireless_report_uses_lossless_trace_and_terminal_evidence(self):
        import gzip
        from unittest.mock import patch
        from g1_nav.evaluation.recording import compress_trace

        with tempfile.TemporaryDirectory(dir=Path('logs/development').resolve()) as d:
            folder = Path(d)
            (folder/'goals.csv').write_text('goal_id,result,start_s,end_s\na,failed,0,12\n')
            trace = folder/'trace.csv'
            trace.write_bytes(b't_s,goal_id,recovery_state\r\n11.8,a,goal_cannot_fit\r\n')
            raw = trace.read_bytes()
            with patch('g1_nav.evaluation.recording.gzip.open', side_effect=OSError('disk full')):
                with self.assertRaises(OSError):
                    compress_trace(folder)
            self.assertEqual(trace.read_bytes(), raw)
            compress_trace(folder)
            zipped = folder/'trace.csv.gz'
            self.assertEqual(gzip.decompress(zipped.read_bytes()), raw)
            self.assertFalse(trace.exists())
            page = build_report(folder, dict(mode='hardware', finished_at='2026-11-17',
                                             wireless_session='test')).read_text()
            self.assertIn('PC2 无线', page)
            self.assertIn('href="trace.csv.gz"', page)
            self.assertIn('安全站位', page)
            self.assertEqual(gzip.decompress(zipped.read_bytes()), raw)

    def test_logs_are_clues_and_unrelated_warnings_are_not_causes(self):
        goals=[dict(goal_id='a',result='failed',start_s='0',end_s='10'),
               dict(goal_id='b',result='interrupted',start_s='11',end_s='20')]
        with tempfile.TemporaryDirectory() as d:
            add_failure_evidence(goals,d,dict(navigation_warnings=[
                dict(t_s=9.9,text='controller_server: Failed to make progress'),
                dict(t_s=19.9,text='rviz2: Failed to make progress')]))
        reason,source=goal_end_reason(goals[0],{})
        self.assertEqual(source,'log_clue');self.assertIn('具体成因未确认',reason)
        self.assertIn('尚未完成',goal_end_reason(goals[1],{})[0])

    def test_failure_explains_both_original_arrival_tolerances(self):
        reason,source=goal_end_reason(dict(result='inconsistent_success',position_error_m=.25,
                                           yaw_error_deg=25),expand_config({}))
        self.assertEqual(source,'arrival_check')
        self.assertIn('位置误差',reason);self.assertIn('朝向误差',reason)

    def test_switching_at_a_good_snapshot_is_not_fabricated_success_or_failure(self):
        g=dict(result='replaced',position_error_m=.029,yaw_error_deg=3.3)
        config=expand_config({'navigation':{'xy_goal_tolerance':.05,'yaw_goal_tolerance':.1}})
        reason,source=goal_end_reason(g,config)
        self.assertIn('快照已在容差内',reason)
        self.assertIn('尚未返回成功',reason)
        self.assertEqual(g['result'],'replaced')
        self.assertEqual(source,'action_status')

    def test_settings_snapshot_uses_bt_rate_not_planner_warning_threshold(self):
        with tempfile.TemporaryDirectory() as d:
            bt=Path(d)/'navigate.xml';bt.write_text('<root><RateController hz="2.0"/></root>')
            nav=dict(planner_server=dict(ros__parameters=dict(expected_planner_frequency=99.,GridBased={
                'plugin':'g1_navigation::G1RoutePlanner','primary_planner':'nav2_smac_planner/SmacPlanner2D'})),
                controller_server=dict(ros__parameters=dict(controller_frequency=12.,FollowPath={
                    'plugin':'g1_navigation::G1HeadingController','motion_model':'Omni'})),
                bt_navigator=dict(ros__parameters=dict(default_nav_to_pose_bt_xml=str(bt))))
            setup=navigation_setup(expand_config({}),nav)
            self.assertEqual(setup['frequencies']['replan_single'],2.)
            self.assertEqual(setup['frequencies']['controller'],12.)
            self.assertEqual(setup['local_planner'],'nav2_mppi_controller::MPPIController')
            self.assertTrue(setup['rectangular_route_check'])
            nav['controller_server']['ros__parameters']['controller_frequency']=77.
            self.assertEqual(report_setup(dict(navigation_setup=setup))['frequencies']['controller'],12.)

    def test_unverified_old_settings_never_use_current_defaults(self):
        setup=report_setup(dict(hardware={'navigation':{'global_planner':'navfn','local_planner':'rpp'}},
                                generated_nav_sha256='not-a-valid-hash'))
        self.assertEqual(setup['global_planner'],'navfn')
        self.assertIsNone(setup['frequencies']['local_update_frequency'])
        self.assertIsNone(setup['frequencies']['replan_single'])


class SimulationConfigParityTests(unittest.TestCase):
    def test_hidden_simulation_tuning_is_rejected(self):
        from g1_nav.simulation.prepare import compare_algorithm_config
        a = dict(controller_frequency=10., footprint=[[-.175, -.3], [.175, .3]],
                 sensor_timeout=.4)
        for changed in (dict(a, controller_frequency=20.), dict(a, sensor_timeout=.8),
                        dict(a, footprint=[[-.175, -.2], [.175, .2]])):
            with self.subTest(changed=changed), self.assertRaises(ValueError):
                compare_algorithm_config(a, changed)

    def test_only_clock_and_same_resource_type_paths_may_differ(self):
        from g1_nav.simulation.prepare import compare_algorithm_config
        changes=[]
        a=dict(use_sim_time=False, map_file='/robot/maps/room/map.pcd', resolution=.05)
        b=dict(use_sim_time=True, map_file='/sim/maps/lab/map.pcd', resolution=.050000000745)
        self.assertEqual(compare_algorithm_config(a,b,overrides=changes),2)
        self.assertEqual(len(changes),2)
        with self.assertRaises(ValueError):
            compare_algorithm_config(a,dict(b,resolution=.1))
        with self.assertRaises(ValueError):
            compare_algorithm_config(a,dict(b,extra_override=True))
        with self.assertRaises(ValueError):
            compare_algorithm_config(a,dict(b,use_sim_time=False))


if __name__=='__main__': unittest.main()
