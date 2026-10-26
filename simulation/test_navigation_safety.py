"""Offline regression checks; never load the SDK or connect to a robot."""
import sys
import unittest
import csv
import tempfile
import math
import xml.etree.ElementTree as ET
import yaml
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts/internal'))
from common import expand_config
from motion_safety import MotionSafety, ramp_rearmed_command
from navigation_metrics import (Metrics, navigation_fault, goal_end_reason, navigation_setup,
                                report_setup, add_failure_evidence,GroundTruthSamples,
                                report_speed_trend,report_arrival_values,build_report,context_from_report)
from stations import StationStore


class StationTests(unittest.TestCase):
    def make_store(self, directory, origin=None):
        folder=Path(directory)
        # Image rows run downwards; map y runs upwards.
        (folder/'map.pgm').write_bytes(b'P5\n3 3\n255\n'+bytes([254]*6+[0,205,254]))
        (folder/'map.pcd').write_bytes(b'localization map revision 1')
        (folder/'map.yaml').write_text(yaml.safe_dump(dict(image='map.pgm',resolution=1.,
            origin=origin or [0.,0.,0.],negate=0,occupied_thresh=.65,free_thresh=.196)))
        return StationStore(folder/'map.yaml',folder/'stations.yaml')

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
        sys.path.insert(0,str(Path(__file__).resolve().parent))
        from prepare import make_localization_map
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
        for mode,reason,obstacle in [('mujoco','pedestrian_contact','person_1'),('gazebo','obstacle_contact','chair')]:
            with self.subTest(mode=mode):
                writer=self.Writer();m=Metrics(expand_config({}),mode,0.,writer,start_mono=100.)
                m.status('navigate_to_pose',[('a',0.,2)],100.,0.)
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
