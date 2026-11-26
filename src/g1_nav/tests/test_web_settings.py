"""G1 configuration edits and launch-time parameter snapshots."""
import copy
from pathlib import Path
import tempfile
import unittest

import yaml

from g1_nav.paths import ROOT, LOGS
from g1_nav.web.settings import Settings, navigation_parameters, replace_scalar
from g1_nav.configuration.common import expand_config
from g1_nav.robot.motion_safety import SdkSendMetrics
from g1_nav.evaluation.metrics import Metrics


class WebSettingsTest(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory(prefix='web_settings_', dir=LOGS / 'development')
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        (self.root / 'config').mkdir()
        self.path = self.root / 'config/hardware.yaml'
        self.path.write_bytes((ROOT / 'config/hardware.yaml').read_bytes())
        for name in ('room_01', '305'):
            folder = self.root / 'maps' / name
            folder.mkdir(parents=True)
            for filename in ('map.pcd', 'map.pgm', 'map.yaml'):
                (folder / filename).touch()
        (self.root / 'maps/unfinished').mkdir()
        self.settings = Settings(self.root)

    def test_g1_speed_and_planner_edits_preserve_calibration_and_comments(self):
        original = self.path.read_text()
        before = yaml.safe_load(original)
        values = self.settings.read()
        self.assertEqual(values['maps'], ['305', 'room_01'])
        values['map_name'] = '305'
        values['speeds']['max_forward_speed'] = .30
        values['speeds']['max_lateral_speed'] = .18
        values['planners']['local_planner'] = 'rpp'
        saved = self.settings.save(values)
        before.update(map_name='305', max_forward_speed=.30, max_lateral_speed=.18)
        before['navigation']['local_planner'] = 'rpp'
        self.assertEqual(yaml.safe_load(self.path.read_text()), before)
        for line in original.splitlines():
            if '#' in line:
                self.assertIn(line.split('#', 1)[1], self.path.read_text())
        self.assertEqual(saved['limits']['reverse'], .25)
        self.assertEqual(saved['limits']['forward'], .30)

    def test_invalid_or_stale_edit_leaves_configuration_consistent(self):
        values = self.settings.read()
        original = self.path.read_bytes()
        for value in (-.1, float('nan'), True):
            request = copy.deepcopy(values)
            request['speeds']['max_forward_speed'] = value
            with self.assertRaises(ValueError):
                self.settings.save(request)
            self.assertEqual(self.path.read_bytes(), original)
        request = copy.deepcopy(values)
        request['planners']['local_planner'] = 'omni'
        with self.assertRaises(ValueError):
            self.settings.save(request)
        self.path.write_text(self.path.read_text() + '\n# measured installation\n')
        with self.assertRaisesRegex(ValueError, '配置已更新'):
            self.settings.save(values)

    def test_simulation_can_save_shared_speeds_before_hardware_mapping(self):
        (self.root / 'maps/room_01/map.pcd').unlink()
        values = self.settings.read()
        values['speeds']['max_yaw_speed'] = .4
        saved = self.settings.save(values)
        self.assertEqual(saved['map_name'], 'room_01')
        self.assertEqual(saved['speeds']['max_yaw_speed'], .4)

    def test_running_snapshot_is_independent_of_saved_settings(self):
        config = expand_config(yaml.safe_load(self.path.read_text()))
        running = navigation_parameters(config)
        values = self.settings.read()
        values['speeds']['max_forward_speed'] = .3
        self.settings.save(values)
        self.assertEqual(running['limits']['forward'], config['max_forward_speed'])
        config['collision_guard']['padding'] = .2
        self.assertNotEqual(running['collision_guard']['padding'], .2)

    def test_adding_an_implicit_g1_speed_preserves_the_next_yaml_section(self):
        original = 'map_name: room_01\n# tuning\nnavigation:\n  local_planner: mppi\n'
        changed = replace_scalar(original, ['max_lateral_speed'], .2)
        self.assertEqual(yaml.safe_load(changed)['max_lateral_speed'], .2)
        self.assertIn('# tuning', changed)
        self.assertEqual(yaml.safe_load(changed)['navigation'], {'local_planner': 'mppi'})

    def test_sdk_display_tracks_the_actual_call(self):
        metrics = SdkSendMetrics()
        self.assertIsNone(metrics.snapshot(1.)['last_velocity'])
        requested = [.2, .1, -.1]
        metrics.record(1., 1.01, 0, 'motion', requested)
        requested[0] = .5
        self.assertEqual(metrics.snapshot(1.02)['last_velocity'], [.2, .1, -.1])
        metrics.record(1.05, 1.06, 0, 'approval_timeout', [0., 0., 0.])
        self.assertEqual(metrics.snapshot(1.07)['last_velocity'], [0., 0., 0.])
        self.assertEqual(metrics.snapshot(1.07)['last_code'], 0)

    def test_preview_does_not_count_as_navigation_planning_in_either_message_order(self):
        preview_id, navigation_id = 'a' * 32, 'b' * 32
        for metadata_first in (True, False):
            with self.subTest(metadata_first=metadata_first):
                metrics = Metrics(expand_config({}), 'mujoco', 0., None, start_mono=100.)
                goal = metrics.ensure_goal('c' * 32, 'navigate_to_pose', 1., 101., 1.)
                if metadata_first:
                    metrics.ignore_planner(preview_id)
                metrics.planner(preview_id, 1.1)
                if not metadata_first:
                    self.assertEqual(goal['planning_attempts'], 1)
                    metrics.ignore_planner(preview_id)
                metrics.planner(navigation_id, 1.2)
                metrics.planner(preview_id, 1.1)
                self.assertEqual(goal['planning_attempts'], 1)
                self.assertEqual(goal['_planner_ids'], {navigation_id})
                self.assertEqual(list(metrics.planners), [(navigation_id, 1.2)])


if __name__ == '__main__':
    unittest.main()
