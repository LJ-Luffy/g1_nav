"""Chemical-laboratory geometry shared by the Gazebo and MuJoCo simulations.

The world floor/physics live in lab.sdf. This module adds the lab furniture,
partitions, hazard markings and moving pedestrians to that world before
prepare.py exports the static map and writes the run cache. It deliberately
uses only upright boxes/cylinders so make_map() can rasterise it.
"""
import math
import xml.etree.ElementTree as ET

WALL_HEIGHT = 2.8
MAP_RESOLUTION = 0.05
MAP_ORIGIN = (-1.0, -1.0, 0.0)


def get_scene(name='normal'):
    """场景入口：保持家具真实尺寸，只改变布局和物体数量。单位均为米。"""
    if name not in ('normal', 'complex'):
        raise ValueError('scene 只能为 normal（普通）或 complex（复杂）')
    complex_scene = name == 'complex'
    width, height = (24., 16.) if complex_scene else (12., 10.)
    people = [dict(name='person_1', start=(6.8, 1.0), speed=.42, pause=.8,
                   color=(.90, .38, .10, 1.), waypoints=[(6.8, 1.), (6.8, 3.5)])]
    if complex_scene:
        people = [
            dict(name='person_1', start=(5.7, 2.), speed=.42, pause=.8,
                 color=(.90, .38, .10, 1.), waypoints=[(5.7, 2.), (5.7, 4.2)]),
            dict(name='person_2', start=(12., 9.6), speed=.45, pause=.8,
                 color=(.10, .35, .85, 1.), waypoints=[(12., 9.6), (12., 10.8)]),
            dict(name='person_3', start=(20.5, 4.5), speed=.38, pause=1.,
                 color=(.12, .55, .25, 1.), waypoints=[(20.5, 4.5), (20.5, 6.5)]),
        ]
    return dict(name=name, label='复杂实验室' if complex_scene else '普通实验室',
                width=width, height=height, start=(2., 2., 0.),
                map_width=round((width+2)/MAP_RESOLUTION),
                map_height=round((height+2)/MAP_RESOLUTION),
                map_name='gazebo_'+name, people=people)

BENCH = (0.52, 0.48, 0.42, 1.0)
FUME = (0.68, 0.72, 0.76, 1.0)
METAL = (0.35, 0.38, 0.40, 1.0)
CABINET = (0.30, 0.36, 0.42, 1.0)
BATH = (0.10, 0.42, 0.55, 1.0)
YELLOW = (0.92, 0.70, 0.08, 1.0)
WALL = (0.62, 0.66, 0.70, 1.0)


def _child(parent, tag, text=None, **attrs):
    result = ET.SubElement(parent, tag, attrs)
    if text is not None:
        result.text = str(text)
    return result


def _pose(x, y, z, yaw=0.0):
    return f'{x:.6g} {y:.6g} {z:.6g} 0 0 {yaw:.6g}'


def _material(parent, color):
    material = _child(parent, 'material')
    for key in ('ambient', 'diffuse'):
        _child(material, key, ' '.join(f'{v:.3g}' for v in color))


def _model(world, name, x, y, z, yaw=0.0, static=True):
    model = _child(world, 'model', name=name)
    _child(model, 'pose', _pose(x, y, z, yaw))
    _child(model, 'static', 'true' if static else 'false')
    return model


def _inertial(link, mass=20.0):
    inertial = _child(link, 'inertial')
    _child(inertial, 'mass', mass)
    inertia = _child(inertial, 'inertia')
    for key, value in dict(ixx=1.0, iyy=1.0, izz=1.0, ixy=0.0, ixz=0.0, iyz=0.0).items():
        _child(inertia, key, value)


def _box(world, name, x, y, z, sx, sy, sz, color, yaw=0.0,
         static=True, collision=True, gravity=False):
    model = _model(world, name, x, y, z, yaw, static)
    _child(model, 'self_collide', 'false')
    link = _child(model, 'link', name=f'{name}_body')
    if not static:
        _child(link, 'gravity', 'true' if gravity else 'false')
        _inertial(link, 20.0)
    if collision:
        coll = _child(link, 'collision', name='collision')
        _child(coll, 'geometry')
        box = _child(coll.find('geometry'), 'box')
        _child(box, 'size', f'{sx} {sy} {sz}')
        _child(coll, 'pose', '0 0 0 0 0 0')
    visual = _child(link, 'visual', name='visual')
    geometry = _child(visual, 'geometry')
    box = _child(geometry, 'box')
    _child(box, 'size', f'{sx} {sy} {sz}')
    _material(visual, color)
    return model


def _cylinder(world, name, x, y, z, radius, length, color, yaw=0.0,
              static=True, collision=True):
    model = _model(world, name, x, y, z, yaw, static)
    _child(model, 'self_collide', 'false')
    link = _child(model, 'link', name=f'{name}_body')
    if not static:
        _child(link, 'gravity', 'false')
        _inertial(link, 20.0)
    if collision:
        coll = _child(link, 'collision', name='collision')
        geometry = _child(coll, 'geometry')
        cylinder = _child(geometry, 'cylinder')
        _child(cylinder, 'radius', radius)
        _child(cylinder, 'length', length)
        _child(coll, 'pose', '0 0 0 0 0 0')
    visual = _child(link, 'visual', name='visual')
    geometry = _child(visual, 'geometry')
    cylinder = _child(geometry, 'cylinder')
    _child(cylinder, 'radius', radius)
    _child(cylinder, 'length', length)
    _material(visual, color)
    return model


def _marking(world, name, x, y, sx, sy, color=YELLOW):
    """Visual-only floor marking: no collision, so it never enters the map."""
    model = _model(world, name, x, y, 0.006, static=True)
    link = _child(model, 'link', name=f'{name}_body')
    visual = _child(link, 'visual', name='visual')
    geometry = _child(visual, 'geometry')
    box = _child(geometry, 'box')
    _child(box, 'size', f'{sx} {sy} 0.01')
    _material(visual, color)
    return model


def _person(world, person, moving=True):
    name = person['name']
    x, y = person['start']
    model = _model(world, name, x, y, 0.0, 0.0, static=False)
    _child(model, 'self_collide', 'false')
    link = _child(model, 'link', name=f'{name}_body')
    _child(link, 'gravity', 'false')
    _inertial(link, 20.0)

    coll = _child(link, 'collision', name='collision')
    geometry = _child(coll, 'geometry')
    cylinder = _child(geometry, 'cylinder')
    _child(cylinder, 'radius', 0.25)
    _child(cylinder, 'length', 1.70)
    _child(coll, 'pose', '0 0 0.85 0 0 0')

    body = _child(link, 'visual', name='body_visual')
    geometry = _child(body, 'geometry')
    cylinder = _child(geometry, 'cylinder')
    _child(cylinder, 'radius', 0.25)
    _child(cylinder, 'length', 1.45)
    _child(body, 'pose', '0 0 0.725 0 0 0')
    _material(body, person['color'])

    head = _child(link, 'visual', name='head_visual')
    geometry = _child(head, 'geometry')
    sphere = _child(geometry, 'sphere')
    _child(sphere, 'radius', 0.18)
    _child(head, 'pose', '0 0 1.62 0 0 0')
    _material(head, (0.82, 0.68, 0.58, 1.0))

    # A high-visibility band makes the pedestrian easy to read in RViz/Gazebo.
    band = _child(link, 'visual', name='band_visual')
    geometry = _child(band, 'geometry')
    cylinder = _child(geometry, 'cylinder')
    _child(cylinder, 'radius', 0.255)
    _child(cylinder, 'length', 0.12)
    _child(band, 'pose', '0 0 1.10 0 0 0')
    _material(band, (0.95, 0.95, 0.95, 1.0))
    if moving:
        # 常驻话题更新行人速度与里程计，避免周期性创建服务子进程。
        velocity = _child(model, 'plugin', filename='ignition-gazebo-velocity-control-system',
                          name='gz::sim::systems::VelocityControl')
        _child(velocity, 'topic', f'/simulation/{name}/cmd_vel')
        odometry = _child(model, 'plugin', filename='ignition-gazebo-odometry-publisher-system',
                          name='gz::sim::systems::OdometryPublisher')
        for key, value in dict(odom_topic=f'/simulation/{name}/odometry',
                              odom_frame='world', robot_base_frame=name,
                              dimensions=3, odom_publish_frequency=10).items():
            _child(odometry, key, value)
    return model


def _add_walls(world, scene):
    w, h = scene['width'], scene['height']
    for name, x, y, sx, sy in [
            ('south_wall', w/2, .075, w+.15, .15),
            ('north_wall', w/2, h-.075, w+.15, .15),
            ('west_wall', .075, h/2, .15, h),
            ('east_wall', w-.075, h/2, .15, h)]:
        _box(world, name, x, y, WALL_HEIGHT/2, sx, sy, WALL_HEIGHT, WALL)
    if scene['name'] == 'complex':
        # 三个实验区；两道隔断均有两个 2 m 门洞，保留明确的绕行路线。
        for x in (8., 16.):
            for low, high in [(.15, 4.5), (6.5, 9.5), (11.5, h-.15)]:
                _box(world, f'partition_{x:g}_{low:g}', x, (low+high)/2,
                     WALL_HEIGHT/2, .12, high-low, WALL_HEIGHT, WALL)


def _add_normal(world):
    # 普通化学实验室：中央实验台、靠墙操作台、通风柜、柜架、水槽及化学槽。
    for name, x, y, sx, sy in [
            ('bench_island', 6., 5., 3., 1.2),
            ('bench_west', 1., 5.8, 1.2, 4.),
            ('bench_north', 6., 8.9, 3.5, 1.)]:
        _box(world, name, x, y, .45, sx, sy, .9, BENCH)
    _box(world, 'fume_hood', 1.1, 8.6, 1.4, 1.5, 1.5, 2.8, FUME)
    _box(world, 'reagent_cabinet', 10.9, 8.2, .9, 1., 2., 1.8, CABINET)
    _box(world, 'storage_rack', 10.9, 4.6, 1., 1., 2., 2., CABINET)
    _box(world, 'sink', 1., 5., .95, .55, .5, .12, METAL)
    _box(world, 'chemical_bath', 9.2, 8.8, .2, .8, .8, .4, BATH)
    _cylinder(world, 'eyewash', 10.8, 1.2, .45, .18, .9, METAL)
    _marking(world, 'hazard_marking', 6., 6., 3., .08)


def _add_complex(world):
    # 24 x 16 m = 384 m²；三个实验区使用真实尺寸的简化家具。
    for bay, cx in enumerate((4., 12., 20.), 1):
        for suffix, y, sx, sy in [('south', 1.1, 3., 1.),
                                  ('island', 8., 4., 1.2),
                                  ('north', 12., 3.5, 1.2)]:
            _box(world, f'bench_{bay}_{suffix}', cx, y, .45, sx, sy, .9, BENCH)
        _box(world, f'fume_hood_{bay}', cx-2.8, 13.8, 1.4, 1.5, 1.5, 2.8, FUME)
        _box(world, f'reagent_cabinet_{bay}', cx+2., 14.9, .9, 1.5, .7, 1.8, CABINET)
        _box(world, f'chemical_bath_{bay}', cx+2.5, 12., .2, .8, .8, .4, BATH)
        _box(world, f'sink_{bay}', cx-.8, 8., .95, .55, .5, .12, METAL)
        _marking(world, f'hazard_marking_{bay}', cx, 9., 4., .08)
    _box(world, 'storage_rack', 22.8, 2., 1., .8, 2., 2., CABINET)
    _cylinder(world, 'eyewash', 1.1, 10., .45, .18, .9, METAL)


def add_lab(world, scene=None, moving=True, include_people=True):
    scene = get_scene() if scene is None else scene
    _add_walls(world, scene)
    (_add_complex if scene['name'] == 'complex' else _add_normal)(world)
    _box(world, 'chair', 4., 3.8, .45, .5, .5, .9,
         (.20, .22, .24, 1.), static=False)
    if include_people:
        for person in scene['people']:
            _person(world, person, moving)
