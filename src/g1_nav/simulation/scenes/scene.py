"""读取三个场景的配置，并用公共模型搭建实验室。"""
import yaml
from g1_nav.paths import ROOT
from g1_nav.simulation.scenes import objects

CONFIG_DIR = ROOT / 'config/scenes'


def load_layout(name='normal'):
    if name not in ('normal', 'complex', '305'):
        raise ValueError('scene 只能为 normal、complex 或305')
    return yaml.safe_load((CONFIG_DIR / (name + '.yaml')).read_text())


def get_scene(name='normal'):
    data = load_layout(name)
    definition = data['scene']
    resolution = 0.05  # 场景预览尺寸；实际地图分辨率由hardware.static_map决定。
    if name == '305':
        return dict(name=name, label=data['label'], **{k: definition[k] for k in
            ('width', 'height', 'start', 'view_center', 'origin')},
            map_width=round((definition['width'] + 2) / resolution),
            map_height=round((definition['height'] + 2) / resolution),
            map_name='simulation_' + name, people=data['people'], stations=[],
            measured_dimensions=dict(data['measurements']['clear_dimensions']),
            dimension_basis='PCD原始尺度，未用卷尺独立核验；实验室为非矩形')
    return dict(name=name, label=data['label'], width=definition['width'], height=definition['height'],
        start=definition['start'], map_width=round((definition['width'] + 2) / resolution),
        map_height=round((definition['height'] + 2) / resolution), map_name='simulation_' + name,
        people=data['people'], stations=data['stations'])


def add_walls(world, scene, layout):
    width, height = scene['width'], scene['height']
    wall_height = layout['scene']['wall_height']
    thickness = layout['scene']['wall_thickness']
    for name, x, y, sx, sy in [
        ('south_wall', width / 2, thickness / 2, width + thickness, thickness),
        ('north_wall', width / 2, height - thickness / 2, width + thickness, thickness),
        ('west_wall', thickness / 2, height / 2, thickness, height),
        ('east_wall', width - thickness / 2, height / 2, thickness, height)]:
        objects._box(world, name, x, y, wall_height / 2, sx, sy, wall_height, objects.WALL)
    for partition in layout.get('partitions', []):
        x = partition['x']
        for low, high in partition['segments']:
            objects._box(world, f'partition_{x:g}_{low:g}', x, (low + high) / 2,
                wall_height / 2, partition['thickness'], high - low, wall_height, objects.WALL)


BUILDERS = {name: getattr(objects, '_' + name) for name in
    ('bench', 'cabinet', 'instrument', 'bottles', 'box', 'cylinder', 'marking', 'cart', 'chair')}


def add_objects(world, entries, assets):
    for entry in entries:
        parameters = dict(entry)
        kind = parameters.pop('type')
        if kind == 'assembly':
            parts = parameters.pop('parts')
            _, link = objects._assembly(world, **parameters)
            for part in parts:
                objects._part(link, **part)
        else:
            if kind == 'instrument':
                parameters['index'] = assets
            BUILDERS[kind](world, **parameters)


def add_lab(world, scene=None, moving=True, include_people=True, assets=None, backend='gazebo'):
    scene = get_scene() if scene is None else scene
    layout = load_layout(scene['name'])
    if scene['name'] == '305':
        from g1_nav.simulation.scenes.lab_305 import add_scene
        add_scene(world, layout, assets)
    else:
        add_walls(world, scene, layout)
        add_objects(world, layout['objects'], assets)
        for i, station in enumerate(scene['stations']):
            x, y, _ = station['pose']
            objects._marking(world, f'workstation_{i}', x, y, .45, .035, (.18, .48, .58, 1.))
    if include_people:
        for person in scene['people']:
            objects._person(world, person, moving)
