import unittest
import json
import pickle
from concurrent.futures import Future
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
from scipy.spatial.transform import Rotation

from g1_nav.arms.hardware import HardwareArms, pack
from g1_nav.arms.model import ArmModel
from g1_nav.arms.motion import DEMOS, ArmCommand, ArmSample, Trajectory, grip_point, load_config
from g1_nav.arms.service import ArmExperiment


class HardwareFeedbackTests(unittest.TestCase):
    def setUp(self):
        self.arms = HardwareArms.__new__(HardwareArms)
        self.arms.bridge = SimpleNamespace(measured_velocity=(0., 0., 0.),
                                          received={'odom': 10.}, config={'sensor_timeout': .5})
        self.arms.reader = Mock()
        self.arms.crc = SimpleNamespace(Crc=lambda message: 123)
        self.arms.feedback = None, -float('inf')
        self.arms.odom_xy = (1., 2.)
        self.message = SimpleNamespace(
            sample_info=SimpleNamespace(valid_data=True), crc=123, mode_machine=5, mode_pr=0,
            motor_state=[SimpleNamespace(q=.01 * i, dq=0.) for i in range(35)],
            imu_state=SimpleNamespace(quaternion=[1., 0., 0., 0.]))

    def test_missing_feedback_expires_without_refreshing_cached_state(self):
        self.arms.reader.take.return_value = []
        self.assertIsNone(self.arms.sample(10.))
        self.arms.reader.take.return_value = [self.message]
        sample = self.arms.sample(10.)
        np.testing.assert_array_equal(sample.xy, [1., 2.])
        np.testing.assert_allclose(sample.q, np.arange(29) * .01)
        self.arms.reader.take.return_value = []
        self.assertIsNotNone(self.arms.sample(10.1))
        self.assertIsNone(self.arms.sample(10.21))

    def test_disposed_dds_sample_does_not_refresh_feedback(self):
        self.arms.reader.take.return_value = [self.message]
        self.assertIsNotNone(self.arms.sample(10.))
        self.arms.reader.take.return_value = [SimpleNamespace(sample_info=SimpleNamespace(valid_data=False))]
        self.assertIsNone(self.arms.sample(10.21))

    def test_latest_state_still_requires_crc_and_pr_joint_coordinates(self):
        self.arms.reader.take.return_value = [self.message]
        self.message.crc = 124
        self.assertIsNone(self.arms.sample(10.))
        self.message.crc = 123
        self.message.mode_pr = 1
        self.assertIsNone(self.arms.sample(10.))


class ArmReadinessTests(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        def plan(function, *args):
            future = Future()
            future.set_result(function(*args))
            return future
        self.arm = ArmExperiment(Mock(), Path(directory.name) / 'control.lock', directory.name, 'simulation',
                                 planner=Mock(submit=Mock(side_effect=plan)))
        self.sample = ArmSample(np.zeros(29), np.zeros(29), np.eye(3), np.zeros(2), np.zeros(3))

    def test_start_while_standing_without_a_navigation_goal(self):
        self.arm.update(0., self.sample, True)
        self.assertTrue(self.arm.snapshot()['ready'])
        self.arm.start('single_reach')
        self.addCleanup(self.arm.finish, publish=False)
        self.assertTrue(self.arm.active)

    def test_planning_keeps_feedback_updates_running_without_taking_control(self):
        pending = Future()
        self.arm.planner.submit.side_effect = None
        self.arm.planner.submit.return_value = pending
        for now in (0., .4, .8):
            self.arm.update(now, self.sample, True)
        self.arm.start('tube_transfer')
        self.addCleanup(self.arm.finish, publish=False)
        for now in (1., 2., 3.):
            self.assertIsNone(self.arm.update(now, self.sample, True))
            self.assertEqual(self.arm.phase, 'planning')
            self.assertTrue(self.arm.active)
        pending.set_result(Trajectory(self.arm.model, self.arm.config, 'single_reach',
                                     self.sample.q[15:], np.eye(3)))
        self.assertIsNone(self.arm.update(3.1, None, True, '等待反馈'))
        first = self.arm.update(3.2, self.sample, True)
        self.assertEqual(first.weight, 0.)
        self.assertEqual(self.arm.start_time, 3.2)

    def test_stop_during_planning_never_acquires_upper_body_control(self):
        pending = Future()
        self.arm.planner.submit.side_effect = None
        self.arm.planner.submit.return_value = pending
        for now in (0., .4, .8):
            self.arm.update(now, self.sample, True)
        self.arm.start('tube_transfer')
        self.arm.stop('stopped', '取消准备')
        self.assertFalse(self.arm.active)
        self.assertTrue(pending.cancelled())
        self.assertIsNone(self.arm.command)
        self.assertIsNone(self.arm.lease)

    def test_navigation_and_arm_demo_can_run_together(self):
        moving = replace(self.sample, velocity=np.array([.2, .02, .1]))
        self.arm.update(1., moving, False)
        self.arm.start('single_reach')
        self.addCleanup(self.arm.finish, publish=False)
        command = self.arm.update(1.1, moving, False)
        self.assertEqual(command.weight, 0.)
        self.assertTrue(self.arm.active)
        self.assertEqual(self.arm.terminal, 'succeeded')

    def test_navigation_status_is_not_subscribed_by_the_arm_test(self):
        self.arm.node.create_subscription.assert_not_called()

    def test_report_measures_the_two_hands_separately_from_joint_feedback(self):
        self.arm.update(0., self.sample, True)
        self.arm.start('single_reach')
        self.arm.update(.1, self.sample, True)
        target = self.arm.command.q.copy()
        target[3] += .1  # Only the left shoulder reference differs from feedback.
        self.arm.command = replace(self.arm.command, q=target)
        self.arm.phase, self.arm.now = 'reach', 1.
        self.arm.record(self.sample, 0.)
        self.arm.finish(publish=False)
        metrics = json.loads((self.arm.output/'arm_summary.json').read_text())['metrics']
        self.assertGreater(metrics['left_grip_error_p95_mm'], 1.)
        self.assertEqual(metrics['right_grip_error_p95_mm'], 0.)
        html = (self.arm.output/'report.html').read_text()
        self.assertIn('左手位置跟踪误差 P95', html)
        self.assertIn('右手位置跟踪误差 P95', html)

    def test_waist_holds_the_measured_starting_angles_through_release(self):
        positions = self.sample.q.copy()
        positions[12:15] = [.12, -.04, .07]
        standing = replace(self.sample, q=positions)
        for now in (0., .4, .8):
            self.arm.update(now, standing, True)
        self.arm.start('single_reach')
        self.arm.update(.82, standing, True)
        received = positions.copy()
        received[14] += .05
        displaced = replace(standing, q=received)
        command = self.arm.update(2., displaced, True)
        np.testing.assert_array_equal(command.q[:3], positions[12:15])
        np.testing.assert_array_equal(command.dq[:3], np.zeros(3))
        self.assertEqual(command.weight, 1.)
        self.assertAlmostEqual(self.arm.metrics['peak_waist_error_deg'], np.rad2deg(.05))
        self.arm.interrupt('停止测试')
        released = self.arm.update(3.01, None, True)
        np.testing.assert_array_equal(released.q[:3], positions[12:15])
        np.testing.assert_array_equal(released.tau[:3], command.tau[:3])
        self.assertEqual(released.weight, 0.)
        self.assertFalse(self.arm.active)
        self.assertTrue((self.arm.output / 'report.html').is_file())

    def test_planning_time_does_not_advance_the_first_takeover_command(self):
        for now in (0., .4, .8):
            self.arm.update(now, self.sample, True)
        self.arm.start('dual_reach')
        self.addCleanup(self.arm.finish, publish=False)
        first = self.arm.update(1.6, self.sample, True)
        self.assertEqual(first.weight, 0.)
        self.assertEqual((self.arm.phase, self.arm.progress), ('takeover', 0.))
        second = self.arm.update(1.62, self.sample, True)
        self.assertGreater(second.weight, 0.)
        self.assertLess(second.weight, .001)


class ArmDemoTests(unittest.TestCase):
    def setUp(self):
        self.model = ArmModel()
        self.config = load_config()
        self.home = np.array([.35, .18, 0., .87, 0., 0., 0., .35, -.18, 0., .87, 0., 0., 0.])

    def test_all_prepared_trajectories_round_trip_between_processes(self):
        from g1_nav.arms.motion import DEMOS
        for name in DEMOS:
            with self.subTest(demo=name):
                original = Trajectory(self.model, self.config, name, self.home)
                received = pickle.loads(pickle.dumps(original))
                for t in np.linspace(0., original.duration, 15):
                    np.testing.assert_allclose(received.sample(t)[0], original.sample(t)[0])

    def test_tube_transfer_fits_the_recorded_slightly_backward_torso(self):
        home = np.deg2rad([11.7,4.1,-2.6,81.9,8.4,8.,.5,1.3,-7.,27.,79.,-10.2,.9,-9.7])
        torso = Rotation.from_euler('xyz', [-.6,-4.7,66.8], degrees=True).as_matrix()
        trajectory = Trajectory(self.model, self.config, 'tube_transfer', home, torso)
        self.assertGreater(trajectory.duration, 0.)
        np.testing.assert_allclose(trajectory.sample(trajectory.duration)[0], home, atol=1e-9)

    def test_gravity_matches_arm_potential_energy_in_a_tilted_stance(self):
        positions = np.r_[np.zeros(12), .1, -.06, .08, self.home]
        pelvis = Rotation.from_euler('xyz', [.07, -.09, .35]).as_matrix()
        torso = self.model.torso_rotation(positions, pelvis)

        def energy(q):
            return 9.81 * sum(mass * (torso @ com)[2] for side in range(2)
                              for _, _, _, com, mass in self.model.frames(side, q[15 + 7 * side:22 + 7 * side]))

        numerical = [(energy(positions + delta) - energy(positions - delta)) / .00002
                     for delta in np.eye(29)[15:] * .00001]
        np.testing.assert_allclose(self.model.gravity(positions, torso), numerical, atol=1e-7)

    def test_waist_gravity_matches_upper_body_potential_energy(self):
        positions = np.r_[np.zeros(12), .1, -.06, .08, self.home]
        pelvis = Rotation.from_euler('xyz', [.07, -.09, .35]).as_matrix()

        def energy(q):
            p, R = np.zeros(3), pelvis
            height_times_mass = 0.
            for joint, angle in zip(self.model.waist, q[12:15]):
                p, R, _ = joint.place(p, R, angle)
                height_times_mass += joint.mass * (p + R @ joint.com)[2]
            for joint in self.model.torso_fixed:
                origin, rotation, _ = joint.place(p, R, 0.)
                height_times_mass += joint.mass * (origin + rotation @ joint.com)[2]
            for side in range(2):
                for _, _, _, com, mass in self.model.frames(side, q[15 + 7 * side:22 + 7 * side]):
                    height_times_mass += mass * (p + R @ com)[2]
            return 9.81 * height_times_mass

        numerical = [(energy(positions + delta) - energy(positions - delta)) / .00002
                     for delta in np.eye(29)[12:15] * .00001]
        np.testing.assert_allclose(self.model.waist_gravity(positions, pelvis), numerical, atol=1e-7)

    def test_sweep_reaches_lateral_ik_target_and_returns_to_the_measured_pose(self):
        trajectory = Trajectory(self.model, self.config, 'wrist_sweep', self.home)
        reached = next(segment.end for segment in trajectory.segments if segment.phase == 'reach')
        swept = next(segment.end for segment in trajectory.segments if segment.phase == 'sweep')
        p0, R0 = self.model.wrist(1, reached[7:])
        p1, R1 = self.model.wrist(1, swept[7:])
        np.testing.assert_allclose(p1 - p0, [0., -self.config['sweep_m'], 0.], atol=.004)
        self.assertLess(Rotation.from_matrix(R0.T @ R1).magnitude(), .04)
        np.testing.assert_array_equal(swept[:7], self.home[:7])
        samples = [trajectory.sample(t) for t in np.arange(0, trajectory.duration, .005)]
        velocities = np.array([s[1] for s in samples])
        self.assertLessEqual(np.max(np.abs(velocities)), self.config['max_joint_speed'] + 1e-6)
        self.assertLessEqual(np.max(np.abs(np.diff(velocities, axis=0))) / .005,
                             self.config['max_joint_acceleration'] + 1e-3)
        q, _, weight, _ = trajectory.sample(trajectory.duration)
        np.testing.assert_array_equal(q, self.home)
        self.assertEqual(weight, 0.)

    def test_stop_during_reach_starts_at_the_current_reference_and_releases(self):
        trajectory = Trajectory(self.model, self.config, 'dual_reach', self.home)
        t = self.config['blend_seconds'] + 1.
        before, _, weight, phase = trajectory.sample(t)
        self.assertEqual(phase, 'reach')
        self.assertEqual(trajectory.cancel(t), 0.)
        q, _, stopped_weight, phase = trajectory.sample(0.)
        np.testing.assert_array_equal(q, before)
        self.assertEqual((weight, stopped_weight, phase), (1., 1., 'return'))
        self.assertEqual(trajectory.sample(trajectory.duration)[2], 0.)

    def test_tube_transfer_has_level_endpoints_a_lift_and_bounded_joint_motion(self):
        attitude = Rotation.from_euler('xyz', [.04, .065, 0.]).as_matrix()
        trajectory = Trajectory(self.model, self.config, 'tube_transfer', self.home, attitude)
        stages = {segment.phase: segment for segment in trajectory.segments}
        settings = self.config['tube_transfer']
        for phase, key in (('grasp', 'pick_xyz'), ('place', 'place_xyz')):
            point = attitude @ grip_point(self.model, stages[phase].start[7:])
            np.testing.assert_allclose(point[2], settings[key][2], atol=.002)
        transfer = stages['transfer']
        center = self.model.wrist(1, transfer.curve(.5)[7:])
        pick, pick_rotation = self.model.wrist(1, transfer.start[7:])
        self.assertGreater((attitude @ (center[0] - pick))[2], settings['lift_m'] - .003)
        self.assertLess(Rotation.from_matrix(pick_rotation.T @ center[1]).magnitude(), .015)
        step = .004
        samples = [trajectory.sample(t) for t in np.arange(0, trajectory.duration, step)]
        velocities = np.array([sample[1] for sample in samples])
        np.testing.assert_allclose([sample[0][:7] for sample in samples], np.tile(self.home[:7], (len(samples), 1)))
        self.assertLessEqual(np.max(np.abs(velocities)), settings['max_joint_speed'] + .0001)
        self.assertLessEqual(np.max(np.abs(np.diff(velocities, axis=0))) / step, settings['max_joint_acceleration'] + .001)

    def test_tube_stop_lifts_along_the_transfer_before_returning(self):
        trajectory = Trajectory(self.model, self.config, 'tube_transfer', self.home)
        transfer = next(segment for segment in trajectory.segments if segment.phase == 'transfer')
        elapsed = transfer.time + .8 * transfer.duration
        before = trajectory.sample(elapsed)[0]
        trajectory.cancel(elapsed)
        lift, backoff, retract, hold, release = trajectory.segments
        self.assertEqual((lift.phase, backoff.phase, retract.phase, hold.phase, release.phase),
                         ('withdraw', 'backoff', 'return', 'return_hold', 'release'))
        np.testing.assert_array_equal(lift.start, before)
        self.assertGreater(grip_point(self.model, lift.end[7:])[2], grip_point(self.model, before[7:])[2])
        self.assertEqual(trajectory.sample(trajectory.duration)[2], 0.)

    def test_dual_grasp_carries_both_sides_of_the_box_together(self):
        trajectory = Trajectory(self.model, self.config, 'dual_grasp', self.home)
        settings = self.config['dual_grasp']
        grasp = next(s.end for s in trajectory.segments if s.phase == 'box_grasp')
        carry = next(s for s in trajectory.segments if s.phase == 'box_carry')
        left = grip_point(self.model, grasp[:7], side=0)
        right = grip_point(self.model, grasp[7:])
        np.testing.assert_allclose(.5 * (left + right), settings['pick_xyz'], atol=.004)
        for s in np.linspace(0., 1., 11):
            q = carry.curve(s)
            span = grip_point(self.model, q[:7], side=0) - grip_point(self.model, q[7:])
            np.testing.assert_allclose(span, [0., settings['width_m'], 0.], atol=.007)

    def test_handover_keeps_the_offering_hand_steady_until_the_other_is_in_position(self):
        trajectory = Trajectory(self.model, self.config, 'hand_over', self.home)
        stages = {s.phase: s for s in trajectory.segments}
        receive, handoff = stages['receive'], stages['handoff']
        for s in np.linspace(0., 1., 7):
            np.testing.assert_allclose(receive.curve(s)[7:], receive.start[7:], atol=1e-9)
        # The receiving hand approaches while the other finishes offering.
        _, speed, _, _ = trajectory.sample(receive.time)
        self.assertGreater(np.linalg.norm(speed[:7]), .01)
        np.testing.assert_allclose(speed[7:], 0., atol=1e-9)
        _, speed, _, _ = trajectory.sample(stages['carry_left'].time)
        self.assertGreater(np.linalg.norm(speed[7:]), .01)
        left = grip_point(self.model, handoff.end[:7], side=0)
        right = grip_point(self.model, handoff.end[7:])
        settings = self.config['hand_over']
        np.testing.assert_allclose(.5 * (left + right), settings['center_xyz'], atol=.004)
        self.assertAlmostEqual(left[1] - right[1], settings['grip_spacing_m'], delta=.007)
        np.testing.assert_allclose(stages['clear_right'].start[:7], stages['clear_right'].end[:7])

    def test_pipette_visits_each_point_and_finishes_an_in_progress_lift_before_return(self):
        trajectory = Trajectory(self.model, self.config, 'pipette', self.home)
        down = [s for s in trajectory.segments if s.phase == 'sample_down']
        up = [s for s in trajectory.segments if s.phase == 'sample_up']
        settings = self.config['pipette']
        np.testing.assert_allclose([grip_point(self.model, s.end[7:]) for s in down],
                                   settings['points_xyz'], atol=.004)
        for dip, lift in zip(down, up):
            np.testing.assert_allclose(lift.end, dip.start, atol=1e-9)
            self.assertGreater(np.linalg.norm(trajectory.sample(dip.time)[1][7:]), .005)
            self.assertGreater(np.linalg.norm(trajectory.sample(lift.time + lift.duration)[1][7:]), .005)
        elapsed = up[-1].time + .55 * up[-1].duration
        before = trajectory.sample(elapsed)[0]
        self.assertEqual(trajectory.cancel(elapsed), 0.)
        np.testing.assert_allclose(trajectory.sample(0.)[0], before, atol=1e-9)
        np.testing.assert_allclose(trajectory.segments[0].end, up[-1].end, atol=1e-9)
        q, _, weight, _ = trajectory.sample(trajectory.duration)
        np.testing.assert_array_equal(q, self.home)
        self.assertEqual(weight, 0.)

    def test_workstation_handoff_holds_the_home_pose_and_gradually_returns_control(self):
        trajectory = Trajectory(self.model, self.config, 'hand_over', self.home)
        hold, release = trajectory.segments[-2:]
        self.assertEqual((hold.phase, release.phase), ('return_hold', 'release'))
        self.assertEqual(hold.duration, self.config['release_hold_seconds'])
        self.assertEqual(release.duration, self.config['release_seconds'])
        times = np.r_[np.arange(hold.time, trajectory.duration, .02), trajectory.duration]
        weights = []
        for t in times:
            q, dq, weight, _ = trajectory.sample(t)
            np.testing.assert_array_equal(q, self.home)
            np.testing.assert_array_equal(dq, np.zeros(14))
            weights.append(weight)
        self.assertEqual((weights[0], weights[-1]), (1., 0.))
        steps = -np.diff(weights)
        self.assertGreaterEqual(steps.min(), 0.)
        self.assertLessEqual(steps.max(), 1.875 * .02 / release.duration + 1e-8)

    def test_moving_joins_keep_velocity_and_acceleration_continuous_without_removing_holds(self):
        for name in DEMOS:
            with self.subTest(demo=name):
                trajectory = Trajectory(self.model, self.config, name, self.home)
                trajectory = pickle.loads(pickle.dumps(trajectory))
                joined = 0
                for left, right in zip(trajectory.segments, trajectory.segments[1:]):
                    t, epsilon = right.time, .0001
                    before, after = trajectory.sample(t-epsilon), trajectory.sample(t+epsilon)
                    self.assertLess(np.max(np.abs(after[0]-before[0])), 2*epsilon*trajectory.speed+1e-7)
                    self.assertLess(np.max(np.abs(after[1]-before[1])), 2*epsilon*trajectory.acceleration+1e-5)
                    if left.timed and right.timed:
                        a0 = left.curve(1., 2) / left.duration**2
                        a1 = right.curve(0., 2) / right.duration**2
                        np.testing.assert_allclose(a0, a1, atol=1e-8)
                        if np.linalg.norm(trajectory.sample(t)[1]) > .001:
                            joined += 1
                    if np.array_equal(right.start, right.end):
                        np.testing.assert_allclose(trajectory.sample(t+.5*right.duration)[1], 0., atol=1e-9)
                if name in ('tube_transfer', 'dual_grasp', 'hand_over', 'pipette'):
                    self.assertGreaterEqual(joined, 2)
                    speeds = [np.max(np.abs(trajectory.sample(b.time)[1]))
                              for a, b in zip(trajectory.segments, trajectory.segments[1:]) if a.timed and b.timed]
                    self.assertGreater(min(speeds), .008)
                    self.assertGreater(max(speeds), .08)
                velocities = np.array([trajectory.sample(t)[1] for t in np.arange(0, trajectory.duration, .005)])
                self.assertLessEqual(np.max(np.abs(velocities)), trajectory.speed+.0001)
                self.assertLessEqual(np.max(np.abs(np.diff(velocities, axis=0)))/.005, trajectory.acceleration+.002)

    def test_cancelling_blended_phases_starts_at_the_current_pose_and_returns_home(self):
        for name in ('tube_transfer', 'dual_grasp', 'hand_over', 'pipette'):
            source = Trajectory(self.model, self.config, name, self.home)
            for segment in source.segments:
                if not segment.timed:
                    continue
                for fraction in (.04, .5, .96):
                    with self.subTest(demo=name, phase=segment.phase, fraction=fraction):
                        trajectory = pickle.loads(pickle.dumps(source))
                        t = segment.time + fraction*segment.duration
                        before = trajectory.sample(t)[0]
                        resumed = trajectory.cancel(t)
                        np.testing.assert_allclose(trajectory.sample(resumed)[0], before, atol=1e-8)
                        np.testing.assert_allclose(trajectory.sample(trajectory.duration)[0], self.home, atol=1e-8)
                        self.assertEqual(trajectory.sample(trajectory.duration)[2], 0.)

    def test_immediate_release_keeps_its_last_pose_through_the_final_frame(self):
        trajectory = Trajectory(self.model, self.config, 'single_reach', self.home)
        t = self.config['blend_seconds'] + 1.
        q = trajectory.sample(t)[0]
        trajectory.release(t)
        self.assertEqual(trajectory.duration, self.config['blend_seconds'])
        end, dq, weight, _ = trajectory.sample(trajectory.duration)
        np.testing.assert_array_equal(q, end)
        np.testing.assert_array_equal(dq, np.zeros(14))
        self.assertEqual(weight, 0.)

    def test_arm_sdk_frame_drives_waist_and_dual_arms(self):
        frame = SimpleNamespace(motor_cmd=[SimpleNamespace(mode=0, q=0.) for _ in range(35)])
        q = np.linspace(.01, .5, 17)
        kp = np.r_[self.config['waist']['kp'], np.tile(self.config['kp'], 2)]
        kd = np.r_[self.config['waist']['kd'], np.tile(self.config['kd'], 2)]
        command = ArmCommand(q, np.zeros(17), np.ones(17), kp, kd, .7)
        packet = pack(frame, command, 5, SimpleNamespace(Crc=lambda msg: len(msg.motor_cmd)))
        self.assertEqual((packet.mode_machine, packet.crc, packet.motor_cmd[29].q), (5, 35, .7))
        self.assertEqual([i for i, joint in enumerate(packet.motor_cmd) if joint.mode], list(range(12, 29)))
        for field in ('q', 'dq', 'kp', 'kd', 'tau'):
            np.testing.assert_array_equal([getattr(joint, field) for joint in packet.motor_cmd[12:29]],
                                          getattr(command, field))
        self.assertTrue(all(joint.q == 0. for joint in packet.motor_cmd[:12] + packet.motor_cmd[30:]))
