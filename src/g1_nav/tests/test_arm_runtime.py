"""The optional demo owns only its explicit process and exits independently."""
from contextlib import ExitStack
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch

from g1_nav.arms import runtime
from g1_nav.bringup.session import read_json
from g1_nav.paths import LOGS


class ArmRuntimeTests(unittest.TestCase):
    def setUp(self):
        self.stack = ExitStack()
        self.addCleanup(self.stack.close)
        folder = Path(self.stack.enter_context(TemporaryDirectory(dir=LOGS / 'development')))
        self.stack.enter_context(patch.object(runtime, 'CACHE', folder / 'sessions'))
        self.stack.enter_context(patch.object(runtime, 'TRIAL', folder / 'sessions/arm_trial.json'))
        self.stack.enter_context(patch.object(runtime, 'process_identity', return_value=('start', 'boot')))
        self.spawn = self.stack.enter_context(patch.object(runtime.subprocess, 'Popen', return_value=Mock(pid=123)))
        self.kill = self.stack.enter_context(patch.object(runtime.os, 'kill'))
        self.session = dict(id='navigation', running=True, options={'evaluation_dir': str(folder / 'reports')})

    def test_viewing_status_does_not_launch_a_demo(self):
        status = runtime.snapshot(self.session['id'])
        self.assertTrue(status['ready'])
        self.assertFalse(status['active'])
        self.spawn.assert_not_called()

    def test_only_an_explicit_run_launches_a_separate_process(self):
        trial = runtime.launch('tube_transfer', self.session)
        command = self.spawn.call_args.args[0]
        self.assertEqual(command[:4], ['/usr/bin/python3', '-m', 'g1_nav.arms.runner', 'tube_transfer'])
        self.assertTrue(self.spawn.call_args.kwargs['start_new_session'])
        self.assertIn(self.session['options']['evaluation_dir'], command)
        self.assertEqual(runtime.snapshot('navigation')['id'], trial['id'])
        with self.assertRaisesRegex(RuntimeError, '已有手臂测试'):
            runtime.launch('single_reach', self.session)
        self.assertEqual(self.spawn.call_count, 1)

    def test_stop_targets_only_the_demo_from_that_session(self):
        runtime.launch('single_reach', self.session)
        runtime.stop('different-navigation')
        self.kill.assert_not_called()
        runtime.stop('navigation')
        self.kill.assert_called_once_with(123, runtime.signal.SIGINT)

    def test_exited_demo_can_be_started_again(self):
        runtime.launch('single_reach', self.session)
        with patch.object(runtime, 'process_identity', return_value=None):
            status = runtime.snapshot('navigation')
            self.assertFalse(status['active'])
            self.assertTrue(status['ready'])
            runtime.launch('dual_reach', self.session)
            self.assertFalse(runtime.snapshot('navigation')['active'])
        self.assertEqual(read_json(runtime.TRIAL)['demo'], 'dual_reach')
        self.assertEqual(self.spawn.call_count, 2)
