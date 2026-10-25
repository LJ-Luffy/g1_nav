"""Offline regression checks; never load the SDK or connect to a robot."""
import sys
import unittest
import csv
import tempfile
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts/internal'))
from common import expand_config
from motion_safety import MotionSafety, ramp_rearmed_command
from navigation_metrics import (Metrics, navigation_fault, goal_end_reason, navigation_setup,
                                report_setup, add_failure_evidence)


class GeometryTests(unittest.TestCase):
    def safety(self):
        safety=MotionSafety(expand_config({}))
        safety.history.append((1.,np.zeros(3),np.eye(3),np.array([0,0,0,1])))
        safety.cloud_stamp=1.
        return safety

    def test_separated_obstacle_behind_does_not_block_forward(self):
        safety=self.safety();safety.points=np.array([[-1.,.8,1.]])
        output,reason,_=safety.limit((.5,0,0),(.1,0,0),1.1,1.)
        self.assertIsNone(reason)
        self.assertEqual(output,(.5,0,0))

    def test_actual_obstacle_in_braking_sweep_stops(self):
        safety=self.safety();safety.points=np.array([[.35,0.,1.]])
        output,reason,_=safety.limit((.5,0,0),(.5,0,0),1.1,1.)
        self.assertEqual(output,(0.,0.,0.))
        self.assertEqual(reason,'collision_stopping_distance')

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

    def test_original_six_cm_margin_remains_a_stop(self):
        safety=self.safety();safety.points=np.array([[.082,.275,.86]])
        output,reason,_=safety.limit((.025,-.02,0.),(0.,0.,0.),1.1,1.)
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
        # Memory expires; the release hysteresis has also elapsed.
        self.assertIsNone(safety.limit((.5,0,0),(0.,0.,0.),1.31,1.4)[1])


class ResumeTests(unittest.TestCase):
    def test_resume_starts_from_approved_zero(self):
        result=ramp_rearmed_command((.5,.25,.5),(0.,0.,0.),.05,expand_config({}))
        np.testing.assert_allclose(result,(.025,.020,.025))

    def test_emergency_zero_is_not_delayed(self):
        self.assertEqual(ramp_rearmed_command((0.,0.,0.),(.5,.2,.5),.05,expand_config({})),(0.,0.,0.))

    def test_reversal_passes_through_zero(self):
        result=ramp_rearmed_command((-.2,0.,0.),(.1,0.,0.),.05,expand_config({}))
        self.assertEqual(result,(0.,0.,0.))


class WaitingMetricsTests(unittest.TestCase):
    def test_intentional_wait_does_not_fake_command_timeouts(self):
        row=dict(state='blocked', blocked='cmd|controller|cloud', recovery_state='waiting_route')
        self.assertFalse(navigation_fault(row, 'cmd'))
        self.assertFalse(navigation_fault(row, 'controller'))
        self.assertTrue(navigation_fault(row, 'cloud'))

    def test_following_still_reports_command_timeouts(self):
        self.assertTrue(navigation_fault(dict(state='blocked', blocked='cmd', recovery_state='following'), 'cmd'))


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

    def test_physics_contact_is_failure_even_if_action_has_no_terminal_status(self):
        writer=self.Writer();m=Metrics(expand_config({}),'mujoco',0.,writer,start_mono=100.)
        m.status('navigate_to_pose',[('a',0.,2)],100.,0.)
        m.simulation_failure(dict(failed=True,reason='pedestrian_contact',
            contact_links=[dict(robot_link='left_elbow_link',obstacle='person_1')]),101.,None,1.)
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


if __name__=='__main__': unittest.main()
