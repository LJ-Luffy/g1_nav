"""Session rollover must release the old task and its displayed feedback."""
import json
import math
from contextlib import nullcontext
from pathlib import Path
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
from uuid import uuid4

from g1_nav.paths import LOGS

try:
    from action_msgs.msg import GoalStatus
    from std_msgs.msg import String
    from g1_nav.web.ros_bridge import DashboardBridge, WebGoal, display_obstacles
    from g1_nav.stations.stations import StationStore
except ImportError:
    DashboardBridge = None


@unittest.skipIf(DashboardBridge is None, 'ROS environment required')
class DashboardSessionTest(unittest.TestCase):
    def test_session_finish_waits_for_the_published_retraction_time(self):
        clock = [0.]

        def advance(seconds):
            clock[0] += seconds

        def fresh(key, timeout):
            if key == 'session':
                return {'id': 'launch', 'mode': 'simulation'}
            if key == 'arms':
                remaining = max(0., 19.4 - rate * clock[0])
                return {'session_id': 'launch', 'active': remaining > 0., 'stop_remaining_s': remaining}
            if key == 'command':
                return {'output': [0., 0., 0.]}

        idle = SimpleNamespace(service_is_ready=lambda: False)
        state = SimpleNamespace(lock=threading.RLock(), fresh=fresh, arm_action=Mock(),
                                nav_cancel=idle, through_cancel=idle, preview_cancel=idle,
                                navigation_busy=lambda: False)
        for rate in (1., .5):
            with self.subTest(rate=rate):
                clock[0] = 0.
                state.arm_action.reset_mock()
                with patch('g1_nav.web.ros_bridge.time.monotonic', side_effect=lambda: clock[0]), \
                     patch('g1_nav.web.ros_bridge.time.sleep', side_effect=advance):
                    self.assertTrue(DashboardBridge.finish_goals(state, 'launch'))
                state.arm_action.assert_called_once_with('stop', {'session_id': 'launch'})
                self.assertGreaterEqual(clock[0], 19.4 / rate + 1.)

    def test_localization_seed_is_available_before_matching_and_uses_current_map(self):
        from builtin_interfaces.msg import Time
        state = SimpleNamespace(lock=threading.RLock(), operation=nullcontext,
            snapshot=lambda: dict(can_localize=True, session={'id': 'active'}, map_revision='map'),
            grid=Mock(), initial_pose=Mock(), get_clock=Mock(), samples={'localization': {'state': 'rejected'}})
        state.get_clock.return_value.now.return_value.to_msg.return_value = Time(sec=12)
        pose = dict(x=1., y=2., yaw=math.pi / 2, session_id='active', map_revision='map')
        self.assertEqual(DashboardBridge.localize(state, pose), {'accepted': True})
        message = state.initial_pose.publish.call_args.args[0]
        self.assertEqual(message.header.frame_id, 'map')
        self.assertEqual(message.header.stamp.sec, 12)
        self.assertEqual((message.pose.pose.position.x, message.pose.pose.position.y), (1., 2.))
        self.assertAlmostEqual(message.pose.pose.orientation.z, math.sqrt(.5))
        self.assertAlmostEqual(message.pose.covariance[35], math.radians(15)**2)
        self.assertNotIn('localization', state.samples)
        for change in ({'session_id': 'previous'}, {'map_revision': 'previous'}):
            with self.assertRaisesRegex(ValueError, '地图已变化'):
                DashboardBridge.localize(state, dict(pose, **change))
        self.assertEqual(state.initial_pose.publish.call_count, 1)

    def test_map_shows_distant_cart_without_spending_its_budget_on_wall_heights(self):
        import numpy as np
        wall = np.column_stack([np.full(4000, 2.), np.zeros(4000), np.linspace(.1, 1.9, 4000)])
        cart = np.array([[9.1, 6.1, .7], [9.1, 6.1, .1]])
        result = display_obstacles(np.vstack([wall, cart, [np.nan, 0., 0.]]))
        self.assertEqual(result, [[2., 0.], [9.1, 6.1]])
        self.assertEqual(display_obstacles(np.empty((0, 3))), [])

    def test_lifecycle_active_does_not_enable_actions_before_discovery(self):
        import threading
        samples = dict(session={'valid': True, 'id': 'current'}, localization={'state': 'matched'},
                       command={'state': 'ready'}, active=True, arms={'session_id': 'current', 'active': True})
        state = SimpleNamespace(lock=threading.RLock(), parameters={'sensor_timeout': .4,
            'localization_timeout': 2.5}, fresh=lambda key, timeout: samples.get(key),
            robot_pose=lambda loc: {'x': 0., 'y': 0., 'yaw': 0.},
            grid=SimpleNamespace(info={'revision': 'map'}), planner=Mock(), navigator=Mock(),
            ending_session=None, navigation_busy=lambda: False, preview_id=None,
            stations=[], paths=[], goal_snapshot=lambda: None)
        for planner, navigator, expected in ((False, True, False), (True, False, False), (True, True, True)):
            state.planner.server_is_ready.return_value = planner
            state.navigator.server_is_ready.return_value = navigator
            actual = DashboardBridge.snapshot(state)
            self.assertEqual(actual['can_preview'], expected)
            self.assertEqual(actual['can_start'], expected)
        samples['localization'] = {'state': 'rejected'}
        state.robot_pose = lambda loc: None
        actual = DashboardBridge.snapshot(state)
        self.assertFalse(actual['can_start'])
        self.assertTrue(actual['can_localize'])

    def test_new_launch_clears_owned_goal_and_old_map_before_becoming_ready(self):
        import threading
        task = Mock(lease=object())
        state = SimpleNamespace(simulation=False, session_key=('old','dry_run','map'),
            lock=threading.RLock(), task=task, ending_session='old', parameters={'old':True},
            samples={'old':True}, static_transforms={}, buffer=Mock(), record=Mock())
        message = String(data=json.dumps(dict(id='new',pid=42,mode='dry_run',map_name='lab',
            map_sha256='map',valid=False)))
        DashboardBridge.on_session(state,message)
        task.close.assert_called_once_with('interrupted')
        self.assertIsNone(state.task)
        self.assertIsNone(state.ending_session)
        self.assertIsNone(state.grid)
        self.assertIsNone(state.parameters)
        self.assertEqual(state.statuses,{})
        self.assertEqual(state.feedback,{})
        self.assertEqual(state.paths,[])
        self.assertEqual(state.samples,{})
        self.assertEqual(state.session_key,('new','dry_run','map'))

    def test_goal_status_keeps_latest_result_across_web_and_external_goals(self):
        owned = WebGoal(uuid4(), {'x': 1., 'y': 2., 'yaw': 0.}, ('session',), None, '起点', 5.)
        owned.close('succeeded')
        external = uuid4().hex
        statuses = {external: (GoalStatus.STATUS_ABORTED, 3.)}
        state = SimpleNamespace(task=owned, statuses={'navigate_to_pose': statuses},
                                feedback={}, goal_target=None)
        goal = DashboardBridge.goal_snapshot(state)
        self.assertEqual((goal['id'], goal['state'], goal['distance_remaining']),
                         (owned.identifier.hex, 'succeeded', 0.))
        statuses[external] = (GoalStatus.STATUS_EXECUTING, 6.)
        self.assertEqual(DashboardBridge.goal_snapshot(state)['state'], 'executing')
        statuses[external] = (GoalStatus.STATUS_ABORTED, 6.)
        goal = DashboardBridge.goal_snapshot(state)
        self.assertEqual((goal['id'], goal['state']), (external, 'aborted'))

    def test_terminal_reason_belongs_to_the_submitted_pose(self):
        import threading
        task = WebGoal(uuid4(), {}, ('session',), None, '工位', 4., request_stamp_ns=4_000_000_000)
        task.close('aborted')
        state = SimpleNamespace(lock=threading.RLock(), task=task, record=Mock(), statuses={}, feedback={})
        for stamp, expected in ((3_000_000_000, None), (4_000_000_000, '工位容差内没有站位')):
            message = String(data=json.dumps(dict(state='goal_cannot_fit', reason='工位容差内没有站位', goal_stamp_ns=stamp)))
            DashboardBridge.on_recovery(state, message)
            self.assertEqual(DashboardBridge.goal_snapshot(state).get('failure_reason'), expected)

    def test_edits_persist_selected_and_current_poses_for_the_active_map(self):
        with tempfile.TemporaryDirectory(prefix='web_stations_', dir=LOGS / 'development') as directory:
            folder = Path(directory)
            (folder / 'map.pgm').write_bytes(b'P5\n2 2\n255\n' + bytes([254] * 4))
            (folder / 'map.yaml').write_text('image: map.pgm\nresolution: 1.0\norigin: [0, 0, 0]\n')
            store = StationStore(folder / 'map.yaml', folder / 'stations.yaml')
            session = dict(id='active', valid=True, map_name='lab', map_sha256=store.identity)
            scope = dict(session_id='active', map_sha256=store.identity, map_revision='revision')
            current = dict(x=1.5, y=1.5, yaw=0.0)
            state = SimpleNamespace(lock=threading.RLock(), grid=SimpleNamespace(info={'revision': 'revision'}),
                                    session_key=('active', 'dry_run', store.identity), simulation=False,
                                    parameters=None, stations=[], robot_pose=lambda localization: current,
                                    fresh=lambda key, timeout: session if key == 'session' else {'healthy': True})
            with patch.object(StationStore, 'for_map', return_value=store) as resolve:
                DashboardBridge.edit_station(state, 'save', dict(scope, source='target', name='台一', x=.5, y=.5, yaw=.5))
                DashboardBridge.edit_station(state, 'save', dict(scope, source='current', name='台二'))
                before = store.load()['points']
                self.assertEqual(before['台一']['pose'], [.5, .5, .5])
                self.assertEqual(before['台二']['pose'], [1.5, 1.5, 0.0])
                with self.assertRaisesRegex(RuntimeError, '会话已变化'):
                    DashboardBridge.edit_station(state, 'delete', dict(scope, session_id='old', name='台二'))
                result = DashboardBridge.edit_station(state, 'delete', dict(scope, name='台一'))
                self.assertEqual(result['stations'], [dict(name='台二', **current)])
                self.assertEqual(store.load()['points'], {'台二': before['台二']})
                resolve.assert_called_with('lab', None)


if __name__ == '__main__':
    unittest.main()
