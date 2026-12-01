"""Planner tuning reaches effective ROS parameters without touching live resources."""
import contextlib
import copy
import io
from pathlib import Path
import tempfile
import unittest

import yaml

from g1_nav.paths import ROOT
from g1_nav.configuration.common import DEFAULT_HARDWARE
from g1_nav.configuration.generate_config import generate


TEMPLATE = Path('/opt/ros/humble/share/nav2_bringup/params/nav2_params.yaml')
SECTIONS = ('smac_2d', 'navfn', 'mppi', 'rpp')


class PlannerConfigurationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if not TEMPLATE.is_file():
            raise unittest.SkipTest('需要本机Nav2参数模板')

    def setUp(self):
        output = ROOT / 'logs/development'
        output.mkdir(parents=True, exist_ok=True)
        self.temporary = tempfile.TemporaryDirectory(prefix='planner_config_', dir=output)
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        (self.root / 'config').mkdir()
        self.hardware = copy.deepcopy(DEFAULT_HARDWARE)
        self.hardware.update(hardware_verified=False, map_name='planner_test')
        folder = self.root / 'maps' / self.hardware['map_name']
        folder.mkdir(parents=True)
        (folder / 'map.yaml').write_text(yaml.safe_dump({'resolution': .05}))

    def generated(self, config):
        (self.root / 'config/hardware.yaml').write_text(yaml.safe_dump(config))
        with contextlib.redirect_stdout(io.StringIO()):
            generate(self.root, TEMPLATE)
        return {p.name: yaml.safe_load(p.read_text())
                for p in (self.root / 'config/generated').iterdir()
                if p.name != 'generated_state.json'}

    @staticmethod
    def parameters(files):
        nav = files['nav2.yaml']
        return (nav['planner_server']['ros__parameters']['GridBased'],
                nav['controller_server']['ros__parameters']['FollowPath'])

    def test_legacy_configuration_without_tuning_sections_keeps_all_outputs(self):
        for global_planner in ('smac_2d', 'navfn'):
            for local_planner in ('mppi', 'rpp'):
                with self.subTest(global_planner=global_planner, local_planner=local_planner):
                    current = copy.deepcopy(self.hardware)
                    current['navigation'].update(global_planner=global_planner, local_planner=local_planner)
                    expected = self.generated(current)
                    legacy = copy.deepcopy(current)
                    for section in SECTIONS:
                        legacy['navigation'].pop(section, None)
                    self.assertEqual(self.generated(legacy), expected)

    def test_selected_planner_tuning_reaches_native_plugins_and_keeps_protection(self):
        tuned = copy.deepcopy(self.hardware)
        settings = tuned['navigation']
        settings['smac_2d'].update(max_planning_time=.15, cost_travel_multiplier=3)
        settings['navfn']['use_astar'] = True
        settings['mppi'].update(time_steps=50, batch_size=750, obstacle_weight=4,
                               path_align_weight=8, path_follow_weight=6,
                               goal_weight=7, goal_angle_weight=2)
        settings['rpp'].update(lookahead_time=2, min_lookahead_dist=.4, max_lookahead_dist=1.1)
        for global_planner in ('smac_2d', 'navfn'):
            for local_planner in ('mppi', 'rpp'):
                with self.subTest(global_planner=global_planner, local_planner=local_planner):
                    baseline = copy.deepcopy(self.hardware)
                    baseline['navigation'].update(global_planner=global_planner, local_planner=local_planner)
                    settings.update(global_planner=global_planner, local_planner=local_planner)
                    original, changed = self.generated(baseline), self.generated(tuned)
                    planner, controller = self.parameters(changed)
                    if global_planner == 'smac_2d':
                        self.assertEqual(planner['max_planning_time'], .15)
                        self.assertEqual(planner['cost_travel_multiplier'], 3.)
                        self.assertIs(type(planner['cost_travel_multiplier']), float)
                    else:
                        self.assertIs(planner['use_astar'], True)
                    self.assertIs(planner['allow_unknown'], False)
                    if local_planner == 'mppi':
                        self.assertEqual((controller['time_steps'], controller['batch_size']), (50, 750))
                        for critic, weight in (('CostCritic', 4.), ('PathAlignCritic', 8.),
                                               ('PathFollowCritic', 6.), ('GoalCritic', 7.),
                                               ('GoalAngleCritic', 2.)):
                            self.assertEqual(controller[critic]['cost_weight'], weight)
                            self.assertIs(type(controller[critic]['cost_weight']), float)
                        self.assertIs(controller['CostCritic']['consider_footprint'], True)
                    else:
                        self.assertEqual(controller['lookahead_time'], 2.)
                        self.assertIs(type(controller['lookahead_time']), float)
                        self.assertEqual(controller['min_lookahead_dist'], .4)
                        self.assertEqual(controller['max_lookahead_dist'], 1.1)
                        self.assertIs(controller['use_collision_detection'], True)
                    for name in ('fastlio.yaml', 'rtabmap_mapping.yaml', 'gicp_localization.yaml', 'MID360_config.json'):
                        self.assertEqual(changed[name], original[name])
                    for name in ('local_costmap', 'global_costmap', 'velocity_smoother', '/**'):
                        self.assertEqual(changed['nav2.yaml'][name], original['nav2.yaml'][name])
                    for key in ('general_goal_checker', 'progress_checker', 'controller_frequency'):
                        self.assertEqual(changed['nav2.yaml']['controller_server']['ros__parameters'][key],
                                         original['nav2.yaml']['controller_server']['ros__parameters'][key])

    def test_hardware_approach_settings_reach_both_controller_wrappers(self):
        for planner in ('mppi', 'rpp'):
            hardware = copy.deepcopy(self.hardware)
            hardware['navigation'].update(local_planner=planner, approach_response_time=.4,
                                          minimum_approach_speed=.12, minimum_lateral_approach_speed=.14)
            _, follow = self.parameters(self.generated(hardware))
            self.assertEqual(follow['heading_response_time'], .4)
            self.assertEqual(follow['heading_min_translation'], .12)
            self.assertEqual(follow['heading_min_lateral_translation'], .14)

    def test_inactive_planner_sections_do_not_change_effective_parameters(self):
        for global_planner, local_planner in (('smac_2d', 'mppi'), ('navfn', 'rpp')):
            with self.subTest(global_planner=global_planner, local_planner=local_planner):
                baseline = copy.deepcopy(self.hardware)
                baseline['navigation'].update(global_planner=global_planner, local_planner=local_planner)
                original = self.generated(baseline)
                inactive = copy.deepcopy(baseline)
                if global_planner == 'smac_2d':
                    inactive['navigation']['navfn']['use_astar'] = True
                    inactive['navigation']['rpp']['lookahead_time'] = 2.
                else:
                    inactive['navigation']['smac_2d']['cost_travel_multiplier'] = 3.
                    inactive['navigation']['mppi'].update(time_steps=70, obstacle_weight=6.)
                self.assertEqual(self.generated(inactive), original)

    def test_path_pruning_covers_configured_prediction_horizon(self):
        config = copy.deepcopy(self.hardware)
        config['navigation']['local_planner'] = 'mppi'
        config['navigation']['mppi']['time_steps'] = 80
        files = self.generated(config)
        _, controller = self.parameters(files)
        horizon_distance = controller['vx_max'] * controller['model_dt'] * controller['time_steps']
        self.assertGreaterEqual(controller['prune_distance'], horizon_distance)
        frequency = files['nav2.yaml']['controller_server']['ros__parameters']['controller_frequency']
        self.assertAlmostEqual(controller['model_dt'] * frequency, 1.)

    def test_invalid_settings_cannot_replace_existing_generated_files(self):
        self.generated(self.hardware)
        folder = self.root / 'config/generated'
        before = {p.name: p.read_bytes() for p in folder.iterdir()}
        invalid = [
            ('smac_2d', None), ('navfn', []), ('mppi', 'fast'), ('rpp', 2),
            ('smac_2d', {'max_planning_time': 0}),
            ('smac_2d', {'cost_travel_multiplier': float('inf')}),
            ('navfn', {'use_astar': 1}),
            ('mppi', {'time_steps': True}), ('mppi', {'time_steps': 1}),
            ('mppi', {'batch_size': 2.5}), ('mppi', {'batch_size': 0}),
            ('mppi', {'obstacle_weight': float('nan')}),
            ('mppi', {'goal_weight': False}), ('mppi', {'goal_angle_weight': -1}),
            ('mppi', {'path_align_weight': 'large'}), ('mppi', {'path_follow_weight': 0}),
            ('mppi', {'batch_szie': 1000}),
            ('rpp', {'lookahead_time': True}), ('rpp', {'min_lookahead_dist': 0}),
            ('rpp', {'min_lookahead_dist': 1., 'max_lookahead_dist': .5}),
        ]
        for section, values in invalid:
            with self.subTest(section=section, values=values):
                config = copy.deepcopy(self.hardware)
                if isinstance(values, dict):
                    config['navigation'][section].update(values)
                else:
                    config['navigation'][section] = values
                with self.assertRaisesRegex(ValueError, 'navigation\\.' + section):
                    self.generated(config)
                self.assertEqual({p.name: p.read_bytes() for p in folder.iterdir()}, before)
