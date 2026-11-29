"""Session identity, exact report association, and local launch ownership."""
import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

from g1_nav.bringup import session
from g1_nav.paths import LOGS
from g1_nav.web.runtime import Runtime


class SessionTest(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory(dir=LOGS/'development', prefix='ws_')
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.cache = self.root/'sessions'
        patcher = patch.object(session, 'CACHE', self.cache)
        patcher.start(); self.addCleanup(patcher.stop)

    def test_launch_endpoint_requests_its_own_shutdown_and_tracks_its_report(self):
        shutdown = Mock()
        launch = session.LaunchSession('simulation', {'scene': 'normal'}, True, shutdown)
        self.addCleanup(launch.close)
        initial = session.active_session(True)
        self.assertTrue(initial['running'])
        self.assertEqual(initial['id'], launch.identifier)
        self.assertEqual(session.active_session(False), {})
        with patch.dict(os.environ, launch.environment):
            session.report_status(phase='ready', directory=str(self.root/'one_report'))
        self.assertEqual(session.active_session(True)['report']['directory'], str(self.root/'one_report'))
        session.finish_session(launch.identifier)
        self.assertEqual(session.active_session(True)['phase'], 'stopping')
        shutdown.assert_called_once_with()
        session.finish_session(launch.identifier)
        self.assertEqual(shutdown.call_count, 1)
        launch.close()
        self.assertFalse(session.active_session(True)['running'])

    def test_stale_process_identity_is_not_an_active_launch(self):
        folder = self.cache/'old';folder.mkdir(parents=True)
        session.write_json(self.cache/'simulation.json', {'id': 'old'})
        session.write_json(folder/'session.json', dict(id='old', pid=os.getpid(), identity=['wrong', 'boot'], phase='running'))
        self.assertFalse(session.active_session(True)['running'])

    def test_runtime_never_associates_a_report_from_another_root(self):
        bridge = Mock(simulation=True)
        runtime = Runtime(bridge, self.root)
        state = dict(id='one', running=False, report={'phase': 'ready', 'directory': '/elsewhere/result'})
        with patch('g1_nav.web.runtime.active_session', return_value=state):
            self.assertNotIn('url', runtime.snapshot()['session']['report'])
        state['report']['directory'] = str(self.root/'本轮报告')
        with patch('g1_nav.web.runtime.active_session', return_value=state):
            self.assertIn('/reports/', runtime.snapshot()['session']['report']['url'])

    def test_stale_finish_and_double_start_do_not_control_a_launch(self):
        runtime = Runtime(Mock(simulation=True), self.root)
        with patch('g1_nav.web.runtime.active_session', return_value={'id':'new', 'running':True}):
            with self.assertRaises(RuntimeError):runtime.begin('finish', {'session_id':'old'})
            with self.assertRaises(RuntimeError):runtime.begin('start', {})
        self.assertIsNone(runtime.operation)

    def test_finish_cancels_goals_before_ending_the_exact_session(self):
        bridge = Mock(simulation=True);runtime = Runtime(bridge, self.root)
        events=[]
        bridge.finish_goals.side_effect=lambda key:events.append(('cancel',key)) or True
        with patch('g1_nav.web.runtime.active_session', return_value={'running':False}), \
             patch('g1_nav.web.runtime.finish_session', side_effect=lambda key:events.append(('finish',key))):
            runtime.work('finish', {'id':'one'}, None)
        self.assertEqual(events, [('cancel','one'), ('finish','one')])
        self.assertTrue(runtime.zero_confirmed)

    def test_unavailable_stop_service_does_not_prevent_launch_shutdown(self):
        bridge = Mock(simulation=True)
        bridge.finish_goals.side_effect = RuntimeError('等待工位动作接口')
        runtime = Runtime(bridge, self.root)
        with patch('g1_nav.web.runtime.active_session', return_value={'running': False}), \
             patch('g1_nav.web.runtime.finish_session') as finish:
            runtime.work('finish', {'id': 'one'}, None)
        finish.assert_called_once_with('one')
        self.assertFalse(runtime.zero_confirmed)
        self.assertIsNone(runtime.error)

    def test_changing_scene_resets_only_the_scene_specific_launch_options(self):
        runtime = Runtime(Mock(simulation=True), self.root)
        previous = dict(scene='305', doors='random', door_seed='42', map_source='slam',
                        localization='lio', pedestrian_seed='7', gui='true', rviz='false')
        for scene in ('305', 'normal'):
            with self.subTest(scene=scene), \
                 patch('g1_nav.web.runtime.active_session', side_effect=[
                     {'id': 'old', 'running': False}, {'id': 'new', 'running': True}]), \
                 patch('g1_nav.web.runtime.finish_session'), \
                 patch('g1_nav.web.runtime.subprocess.Popen') as launch:
                runtime.work('restart', {'id': 'old', 'options': previous},
                             runtime.options({'scene': scene, 'gui': True}))
                self.assertIsNone(runtime.error)
                args = launch.call_args.args[0]
                self.assertIn(f'scene:={scene}', args)
                self.assertIn('localization:=lio', args)
                self.assertIn('pedestrian_seed:=7', args)
                for option in ('doors:=random', 'door_seed:=42', 'map_source:=slam'):
                    self.assertEqual(option in args, scene == '305')

    def test_hardware_web_start_enables_motion_and_leaves_rviz_to_the_terminal(self):
        runtime = Runtime(Mock(simulation=False), self.root)
        with patch('g1_nav.web.runtime.active_session', return_value={'id': 'new', 'running': True}), \
                patch('g1_nav.web.runtime.subprocess.run'), \
                patch('g1_nav.web.runtime.subprocess.Popen') as launch:
            runtime.work('start', {}, runtime.options({}))
        self.assertIsNone(runtime.error)
        args = launch.call_args.args[0]
        self.assertIn('enable_motion:=true', args)
        self.assertIn('rviz:=false', args)

    def test_web_restart_enables_motion_after_an_existing_preview_only_session(self):
        runtime = Runtime(Mock(simulation=False), self.root)
        previous = {'enable_motion': False, 'rviz': True, 'rviz_on_computer': True, 'camera': False}
        with patch('g1_nav.web.runtime.active_session', side_effect=[
                {'id': 'old', 'running': False}, {'id': 'new', 'running': True}]), \
                patch('g1_nav.web.runtime.finish_session'), \
                patch('g1_nav.web.runtime.subprocess.run'), \
                patch('g1_nav.web.runtime.subprocess.Popen') as launch:
            runtime.work('restart', {'id': 'old', 'options': previous}, runtime.options({}))
        self.assertIsNone(runtime.error)
        args = launch.call_args.args[0]
        self.assertIn('enable_motion:=true', args)
        self.assertIn('rviz:=false', args)
        self.assertIn('camera:=false', args)
        self.assertFalse(any(arg.startswith('rviz_on_computer:=') for arg in args))

    def test_browser_cannot_pass_shell_commands_or_select_hardware_in_simulation(self):
        runtime=Runtime(Mock(simulation=True), self.root)
        for values in ({'scene':'normal; arbitrary'}, {'enable_motion':True}, {'gui':'true'}, {'command':'arbitrary'}):
            with self.assertRaises(ValueError):runtime.options(values)
        self.assertEqual(runtime.options({'scene':'305'})['scene'], '305')


if __name__ == '__main__':
    unittest.main()
