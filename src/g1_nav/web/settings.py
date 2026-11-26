"""Read saved maps and edit the shared navigation settings for the next launch."""
import copy
import hashlib
import json
import os
from pathlib import Path
import tempfile
import threading

import yaml

from g1_nav.configuration.common import expand_config, planning_footprint, validate_config


SPEED_FIELDS = ('max_forward_speed', 'max_lateral_speed', 'max_yaw_speed')
PLANNER_FIELDS = ('global_planner', 'local_planner')


def navigation_parameters(config):
    """Parameters captured by G1 when the navigation session starts."""
    nav = config['navigation']
    parameters = {name: nav[name] for name in (*PLANNER_FIELDS, 'controller_frequency',
                  'xy_goal_tolerance', 'yaw_goal_tolerance')}
    parameters.update(collision_guard=config['collision_guard'], footprint=config['footprint'],
                      planning_footprint=planning_footprint(config),
                      limits=dict(forward=config['max_forward_speed'],
                                  reverse=min(config['max_forward_speed'], .25),
                                  lateral=config['max_lateral_speed'], yaw=config['max_yaw_speed']),
                      sensor_timeout=config['sensor_timeout'], localization_timeout=config['localization_timeout'])
    return copy.deepcopy(parameters)


def replace_scalar(source, keys, value):
    """Replace one YAML value while retaining comments and surrounding text."""
    node = yaml.compose(source)
    for index, key in enumerate(keys):
        child = next((entry for name, entry in node.value if name.value == key), None)
        if child is None:
            branch = value
            for name in reversed(keys[index:]):
                branch = {name: branch}
            if node.flow_style or not node.value:
                mapping = yaml.safe_load(source[node.start_mark.index:node.end_mark.index])
                mapping.update(branch)
                return source[:node.start_mark.index] + json.dumps(mapping, ensure_ascii=False) + source[node.end_mark.index:]
            offset = node.end_mark.index
            if offset < len(source):
                offset -= node.end_mark.column
            prefix = source[:offset]
            if not prefix.endswith('\n'):
                prefix += '\n'
            block = yaml.safe_dump(branch, sort_keys=False, allow_unicode=True)
            block = ''.join(' ' * node.start_mark.column + line for line in block.splitlines(keepends=True))
            return prefix + block + source[offset:]
        node = child
    return source[:node.start_mark.index] + json.dumps(value, ensure_ascii=False) + source[node.end_mark.index:]


class Settings:
    def __init__(self, root):
        self.root = Path(root)
        self.path = self.root / 'config/hardware.yaml'
        self.lock = threading.Lock()

    def read(self):
        source = self.path.read_text()
        config = expand_config(yaml.safe_load(source))
        maps = [folder.name for folder in sorted((self.root / 'maps').iterdir())
                if folder.is_dir() and all((folder / name).is_file()
                                          for name in ('map.yaml', 'map.pgm', 'map.pcd'))]
        return dict(version=hashlib.sha256(source.encode()).hexdigest(), maps=maps,
                    map_name=config['map_name'], speeds={key: config[key] for key in SPEED_FIELDS},
                    planners={key: config['navigation'][key] for key in PLANNER_FIELDS},
                    limits=navigation_parameters(config)['limits'], scenes=['normal', 'complex', '305'])

    def save(self, request):
        with self.lock:
            current = self.read()
            if request.get('version') != current['version']:
                raise ValueError('配置已更新，请重新读取后保存')
            map_name = request.get('map_name', current['map_name'])
            if map_name != current['map_name'] and map_name not in current['maps']:
                raise ValueError('请选择包含二维地图和定位点云的已保存地图')
            speeds = request.get('speeds')
            planners = request.get('planners')
            if not isinstance(speeds, dict) or set(speeds) != set(SPEED_FIELDS):
                raise ValueError('请填写前进、横移和转向上限')
            if not isinstance(planners, dict) or set(planners) != set(PLANNER_FIELDS):
                raise ValueError('请选择全局和局部规划器')
            source = replace_scalar(self.path.read_text(), ['map_name'], map_name)
            for key, value in speeds.items():
                if type(value) not in (int, float):
                    raise ValueError('速度参数需要填写数值')
                source = replace_scalar(source, [key], value)
            for key, value in planners.items():
                source = replace_scalar(source, ['navigation', key], value)
            validate_config(copy.deepcopy(yaml.safe_load(source)))
            directory = self.root / 'logs/development'
            directory.mkdir(parents=True, exist_ok=True)
            with tempfile.NamedTemporaryFile(mode='w', dir=directory, delete=False) as temporary:
                temporary.write(source)
                staged = Path(temporary.name)
            try:
                staged.chmod(self.path.stat().st_mode & 0o777)
                os.replace(staged, self.path)
            finally:
                staged.unlink(missing_ok=True)
            return self.read()
