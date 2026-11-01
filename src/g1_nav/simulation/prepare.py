#!/usr/bin/env python3
"""只生成仿真缓存；不改实机配置、地图或上游 G1 模型。"""
from g1_nav.paths import ROOT, APP, VENDOR_ROS
import math
import hashlib
import json
import shutil
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path
import sys

import numpy as np
import yaml

from g1_nav.configuration.common import rotation_from_rpy, sensor_in_base, validate_config
from g1_nav.configuration.generate_config import generate
from g1_nav.robot.unitree_joint_state_bridge import load_profile
import g1_nav.simulation.scenes.lab_scene as lab_scene

PROFILE = 'g1_29dof_rev_1_0'

# MID-360 nominal geometry/rate, not an optical non-repetitive scan emulator.
# Balance horizontal and vertical sampling: sparse 16-ring scans produced
# nearly collinear five-neighbour floor patches in FAST-LIO. 128x32 retains
# the same 204,800 rays/s while supporting local surface normals.
# 5 real-time GPU packets form one Livox scan; no invented per-point timestamps.
SENSOR_MODEL = dict(horizontal_samples=128, vertical_samples=32, packet_rate=50,
                    packets_per_scan=5, vertical_min_deg=-7., vertical_max_deg=52.,
                    imu_rate=200, range_sigma_m=.01,
                    gyro_sigma_rps=.001, accel_sigma_mps2=.01)


def compare_algorithm_config(reference, simulated, path=(), overrides=None):
    """Reject hidden simulation tuning; only clock and resource paths may differ."""
    overrides = [] if overrides is None else overrides
    allowed_paths = {'map_file', 'yaml_filename', 'database_path',
                     'default_nav_to_pose_bt_xml', 'default_nav_through_poses_bt_xml'}
    if isinstance(reference, dict) and isinstance(simulated, dict):
        keys = set(reference) | set(simulated)
        count = 0
        for key in sorted(keys):
            a, b = reference.get(key), simulated.get(key)
            if key == 'use_sim_time':
                if b is not True:
                    raise ValueError('仿真时钟未启用：'+'.'.join((*path, key)))
                overrides.append(dict(parameter='.'.join((*path, key)), hardware=a, simulation=b))
            elif key not in reference or key not in simulated:
                raise ValueError('仿真与实机参数结构不同：'+'.'.join((*path, key)))
            else:
                count += compare_algorithm_config(a, b, (*path, key), overrides)
        return count
    if path and path[-1] in allowed_paths:
        if Path(reference).name != Path(simulated).name:
            raise ValueError('仿真资源类型与实机不同：'+'.'.join(path))
        if path[-1].endswith('_bt_xml') and Path(reference).read_bytes() != Path(simulated).read_bytes():
            raise ValueError('仿真与实机行为树内容不同：'+'.'.join(path))
        if reference != simulated:
            overrides.append(dict(parameter='.'.join(path), hardware=reference, simulation=simulated))
        return 1
    if isinstance(reference, list) and isinstance(simulated, list):
        if len(reference) != len(simulated):
            raise ValueError('仿真与实机参数长度不同：'+'.'.join(path))
        return sum(compare_algorithm_config(a, b, (*path, str(i)), overrides)
                   for i, (a, b) in enumerate(zip(reference, simulated)))
    numeric = all(isinstance(x, (float, int)) and not isinstance(x, bool)
                  for x in (reference, simulated))
    if not (math.isclose(reference, simulated, rel_tol=1e-7, abs_tol=1e-6) if numeric
            else type(reference) is type(simulated) and reference == simulated):
        raise ValueError('仿真与实机算法参数不同：'+'.'.join(path)+f' ({reference!r} / {simulated!r})')
    return 1


def audit_configuration(cache, template, simulated_hardware):
    """Generate a hardware reference from the same snapshot and inspect actual files."""
    reference = cache/'hardware_reference'
    (reference/'config').mkdir(parents=True)
    shutil.copy2(ROOT/'config/hardware.yaml', reference/'config/hardware.yaml')
    (reference/'config/bt').symlink_to(ROOT/'config/bt', target_is_directory=True)
    original = yaml.safe_load((reference/'config/hardware.yaml').read_text())
    source_map = ROOT/'maps'/original['map_name']/'map.yaml'
    if source_map.is_file():
        dest = reference/'maps'/original['map_name']
        dest.mkdir(parents=True)
        shutil.copy2(source_map, dest/'map.yaml')
    generate(reference, template, VENDOR_ROS)
    validate_config(original)
    comparable = {k: v for k, v in simulated_hardware.items()
                  if k not in ('ros_domain_id', 'map_name', 'simulation')}
    original = {k: v for k, v in original.items() if k not in ('ros_domain_id', 'map_name')}
    count = compare_algorithm_config(original, comparable, ('hardware',))
    overrides = []
    files = ['nav2.yaml', 'fastlio.yaml', 'gicp_localization.yaml', 'rtabmap_mapping.yaml']
    for name in files:
        a = yaml.safe_load((reference/'config/generated'/name).read_text())
        b = yaml.safe_load((cache/'config/generated'/name).read_text())
        count += compare_algorithm_config(a, b, (name,), overrides)
    return dict(status='passed', checked_values=count, files=files, expected_overrides=overrides)


def child(parent, tag, text=None, **attrs):
    result = ET.SubElement(parent, tag, attrs)
    if text is not None:
        result.text = str(text)
    return result


def pose_matrix(text):
    values = np.fromstring(text or '0 0 0 0 0 0', sep=' ')
    if len(values) != 6:
        raise ValueError('仿真场景 pose 需有 x y z roll pitch yaw 六个数')
    result = np.eye(4)
    result[:3, :3] = rotation_from_rpy(np.rad2deg(values[3:]))
    result[:3, 3] = values[:3]
    return result


def matrix_pose(matrix):
    r = matrix[:3, :3]
    # All our URDF origins have ordinary, non-singular RPY rotations.
    return ' '.join(f'{x:.10g}' for x in [*matrix[:3, 3],
        math.atan2(r[2, 1], r[2, 2]), math.asin(float(np.clip(-r[2, 0], -1, 1))),
        math.atan2(r[1, 0], r[0, 0])])


def make_robot(world, hardware, profile, urdf, share, scene, raw_range):
    """矩形刚体负责底座物理；外观网格由显示插件按关节正运动学更新。"""
    model = child(world, 'model', name='g1')
    child(model, 'pose', '{} {} 0 0 0 {}'.format(*scene['start']))
    child(model, 'self_collide', 'false')
    link = child(model, 'link', name='base_footprint')
    child(link, 'gravity', 'false')
    inertial = child(link, 'inertial')
    child(inertial, 'pose', '0 0 0.7 0 0 0')
    child(inertial, 'mass', 35)
    inertia = child(inertial, 'inertia')
    for key, value in dict(ixx=5, iyy=5, izz=2, ixy=0, ixz=0, iyz=0).items():
        child(inertia, key, value)
    collision = child(link, 'collision', name='walking_body')
    child(collision, 'pose', '0 0 0.7 0 0 0')
    child(child(child(collision, 'geometry'), 'box'), 'size',
          f'{hardware["robot_length"]} {hardware["robot_width"]} 1.35')
    contact_sensor=child(link,'sensor',name='body_contact',type='contact')
    contact=child(contact_sensor,'contact');child(contact,'collision','walking_body')
    child(contact,'topic','/simulation/contacts');child(contact_sensor,'always_on','true')
    child(contact_sensor,'update_rate',50)
    # Flatten the verified URDF at zero joint positions. The TF model uses the
    # same transforms. No joint effort controllers / biped balance are simulated.
    tree = ET.fromstring(urdf)
    colors = {m.get('name'): m.find('color').get('rgba') for m in tree.findall('material')
              if m.find('color') is not None}
    frames = {profile['root_frame']: pose_matrix(' '.join(map(str, [
        *profile['base_to_root_xyz'], *np.deg2rad(profile['base_to_root_rpy_deg'])])))}
    pending = list(tree.findall('joint'))
    while pending:
        progress = False
        for joint in pending[:]:
            parent = joint.find('parent').get('link')
            if parent not in frames:
                continue
            origin = joint.find('origin')
            xyz = origin.get('xyz', '0 0 0') if origin is not None else '0 0 0'
            rpy = origin.get('rpy', '0 0 0') if origin is not None else '0 0 0'
            frames[joint.find('child').get('link')] = frames[parent] @ pose_matrix(xyz+' '+rpy)
            pending.remove(joint)
            progress = True
        if not progress:
            raise ValueError('G1 URDF 关节树不连通')
    for part in tree.findall('link'):
        for index, visual in enumerate(part.findall('visual')):
            mesh = visual.find('geometry/mesh')
            if mesh is None:
                continue
            origin = visual.find('origin')
            local = pose_matrix((origin.get('xyz', '0 0 0')+' '+origin.get('rpy', '0 0 0'))
                                if origin is not None else None)
            vis = child(link, 'visual', name=part.get('name')+f'_{index}')
            # The Gazebo meshes are display-only and updated asynchronously
            # through a transport topic. Exclude ONLY these own meshes from
            # GPU rays, rather than treating delayed animated legs as obstacles
            # or clearing a blind area around the robot. External visuals keep
            # their normal flags and remain detectable at every distance.
            child(vis, 'visibility_flags', 2)
            child(vis, 'pose', matrix_pose(frames[part.get('name')] @ local))
            geometry = child(child(vis, 'geometry'), 'mesh')
            filename = mesh.get('filename')
            if filename.startswith('package://'):
                package, relative = filename[10:].split('/', 1)
                path = Path(get_package_share_directory(package)) / relative
            else:
                path = share / filename
            child(geometry, 'uri', path.resolve().as_uri())
            child(geometry, 'scale', mesh.get('scale', '1 1 1'))
            material = child(vis, 'material')
            color = visual.find('material/color')
            reference = visual.find('material')
            rgba = color.get('rgba') if color is not None else colors.get(
                reference.get('name') if reference is not None else '', '0.55 0.57 0.59 1')
            child(material, 'ambient', rgba)
            child(material, 'diffuse', rgba)
    walking = child(model, 'plugin', filename='libg1_sim_visuals.so', name='g1_simulation::WalkingVisuals')
    for visual in link.findall('visual'):
        child(walking, 'visual_name', visual.get('name'))
    rotation, translation = sensor_in_base(hardware)
    sensor = child(link, 'sensor', name='lidar', type='gpu_lidar')
    transform = np.eye(4)
    transform[:3, :3], transform[:3, 3] = rotation, translation
    child(sensor, 'pose', matrix_pose(transform))
    child(sensor, 'always_on', 'true')
    child(sensor, 'update_rate', SENSOR_MODEL['packet_rate'])
    child(sensor, 'topic', '/simulation/lidar')
    child(sensor, 'visualize', 'false')
    lidar = child(sensor, 'lidar')
    child(lidar, 'visibility_mask', 4294967293)  # All bits except own-mesh bit 2.
    scan = child(lidar, 'scan')
    # Each packet stays below 200 KiB. 128*32*50 ~= 200,000 rays/s.
    # The physical mounting rotation is already applied above: do not flip FOV.
    for axis, samples, low, high in [
            ('horizontal', SENSOR_MODEL['horizontal_samples'], -math.pi, math.pi),
            ('vertical', SENSOR_MODEL['vertical_samples'],
             math.radians(SENSOR_MODEL['vertical_min_deg']), math.radians(SENSOR_MODEL['vertical_max_deg']))]:
        section = child(scan, axis)
        for key, value in dict(samples=samples, resolution=1, min_angle=low, max_angle=high).items():
            child(section, key, value)
    ranges = child(lidar, 'range')
    # FAST-LIO receives the raw device stream on hardware, before Nav2's
    # 12 m filtering. Do not silently shorten its simulated scan to that range.
    for key, value in dict(min=0.1, max=raw_range, resolution=0.01).items():
        child(ranges, key, value)
    noise = child(lidar, 'noise')
    child(noise, 'type', 'gaussian')
    child(noise, 'mean', 0.)
    child(noise, 'stddev', SENSOR_MODEL['range_sigma_m'])
    imu = child(link, 'sensor', name='mid360_imu', type='imu')
    child(imu, 'pose', ' '.join(map(str, [*hardware['imu_position_in_base'],
                                        *np.deg2rad(hardware['mount_rpy_deg'])])))
    child(imu, 'always_on', 'true')
    child(imu, 'update_rate', SENSOR_MODEL['imu_rate'])
    child(imu, 'topic', '/simulation/imu')
    settings = child(imu, 'imu')
    # These noise values are explicit simulation assumptions, not G1 calibration.
    for name, sigma in [('angular_velocity', SENSOR_MODEL['gyro_sigma_rps']),
                        ('linear_acceleration', SENSOR_MODEL['accel_sigma_mps2'])]:
        group = child(settings, name)
        for axis in ('x', 'y', 'z'):
            noise = child(child(group, axis), 'noise', type='gaussian')
            child(noise, 'mean', 0.)
            child(noise, 'stddev', sigma)
    velocity = child(model, 'plugin', filename='ignition-gazebo-velocity-control-system',
                     name='gz::sim::systems::VelocityControl')
    child(velocity, 'topic', '/simulation/drive')
    odometry = child(model, 'plugin', filename='ignition-gazebo-odometry-publisher-system',
                     name='gz::sim::systems::OdometryPublisher')
    for key, value in dict(odom_topic='/simulation/odometry', odom_frame='world',
                           robot_base_frame='base_link', dimensions=3, odom_publish_frequency=50).items():
        child(odometry, key, value)


def collision_projection(shape, transform, min_height, max_height):
    """Project the part intersecting the robot's height band, including tilt.

    Use SciPy's convex hull of clipped primitive vertices. Cylinder raster
    proxies are circumscribed 32-gons; they never understate the round surface.
    """
    from scipy.spatial import ConvexHull, QhullError
    import itertools
    box,cylinder,sphere=shape.find('box'),shape.find('cylinder'),shape.find('sphere')
    if sphere is not None:
        radius=float(sphere.findtext('radius'));z=transform[2,3]
        dz=max(min_height-z,z-max_height,0.)
        if dz>=radius:return None
        r=math.sqrt(radius*radius-dz*dz)/math.cos(math.pi/32)
        angles=np.linspace(0,2*math.pi,32,endpoint=False)
        points=np.column_stack([r*np.cos(angles),r*np.sin(angles)])+transform[:2,3]
    else:
        if box is not None:
            vertices=np.array(list(itertools.product((-1,1),repeat=3)),dtype=float)
            edges=[(i,j) for i in range(8) for j in range(i+1,8) if np.count_nonzero(vertices[i]!=vertices[j])==1]
            vertices*=np.fromstring(box.findtext('size'),sep=' ')/2
        elif cylinder is not None:
            r=float(cylinder.findtext('radius'))/math.cos(math.pi/32)
            h=float(cylinder.findtext('length'))/2
            angle=np.linspace(0,2*math.pi,32,endpoint=False)
            ring=np.column_stack([r*np.cos(angle),r*np.sin(angle)])
            vertices=np.concatenate([np.column_stack([ring,np.full(32,z)]) for z in (-h,h)])
            edges=[(i,(i+1)%32) for i in range(32)]+[(i+32,(i+1)%32+32) for i in range(32)]+[(i,i+32) for i in range(32)]
        else:raise ValueError('场景先验仅支持 box/cylinder/sphere 基础碰撞体')
        vertices=vertices@transform[:3,:3].T+transform[:3,3]
        points=[v for v in vertices if min_height-1e-9<=v[2]<=max_height+1e-9]
        for i,j in edges:
            a,b=vertices[i],vertices[j]
            if abs(b[2]-a[2])<1e-12:continue
            for height in (min_height,max_height):
                f=(height-a[2])/(b[2]-a[2])
                if 0<=f<=1:points.append(a+f*(b-a))
        if len(points)<3:return None
        points=np.asarray(points)[:,:2]
    try:return ConvexHull(points)
    except QhullError:return None


def scene_signature(world):
    """Visual colours, mesh cache paths and annotations cannot change a map."""
    data=[]
    for model in world.findall('model'):
        if model.findtext('static','false')!='true':continue
        for link in model.findall('link'):
            for coll in link.findall('collision'):
                data.append([model.findtext('pose','0 0 0 0 0 0'),link.findtext('pose','0 0 0 0 0 0'),
                             coll.findtext('pose','0 0 0 0 0 0'),ET.tostring(coll.find('geometry'),encoding='unicode')])
    return hashlib.sha256(json.dumps(data,separators=(',',':')).encode()).hexdigest()


def make_map(world, folder, scene, hardware):
    """Static collision geometry only; test its small pixel ROI, not the whole map."""
    settings=hardware['static_map'];resolution=float(settings['resolution'])
    padding=max(.15,float(settings['padding']));scene_origin=scene.get('origin',[0.,0.])
    origin=[scene_origin[0]-padding,scene_origin[1]-padding,0.]
    width=math.ceil((scene['width']+2*padding)/resolution);height=math.ceil((scene['height']+2*padding)/resolution)
    occupied=np.zeros((height,width),dtype=bool)
    for model in world.findall('model'):
        if model.findtext('static','false')!='true' or model.get('name')=='floor':continue
        for link in model.findall('link'):
            frame=pose_matrix(model.findtext('pose'))@pose_matrix(link.findtext('pose'))
            for coll in link.findall('collision'):
                hull=collision_projection(coll.find('geometry'),frame@pose_matrix(coll.findtext('pose')),
                                          settings['min_height'],settings['max_height'])
                if hull is None:continue
                low=np.ceil((hull.points.min(axis=0)-origin[:2])/resolution-.5-1e-8).astype(int)
                high=np.floor((hull.points.max(axis=0)-origin[:2])/resolution-.5+1e-8).astype(int)+1
                x0,y0=np.maximum(low,0);x1,y1=np.minimum(high,[width,height])
                if x0>=x1 or y0>=y1:continue
                xx,yy=np.meshgrid(origin[0]+(np.arange(x0,x1)+.5)*resolution,
                                 origin[1]+(np.arange(y0,y1)+.5)*resolution)
                inside=np.ones(xx.shape,dtype=bool)
                for a,b,c in hull.equations:inside &= a*xx+b*yy+c<=1e-8
                occupied[y0:y1,x0:x1] |= inside
    image=np.where(occupied[::-1],0,254).astype('u1')
    folder.mkdir(parents=True,exist_ok=True)
    (folder/'map.pgm').write_bytes(f'P5\n{width} {height}\n255\n'.encode()+image.tobytes())
    (folder/'map.yaml').write_text(yaml.safe_dump(dict(image='map.pgm',resolution=resolution,
        origin=origin,negate=0,occupied_thresh=.65,free_thresh=.196)))


def make_localization_map(world, folder, hardware):
    """Sample static CAD surfaces as a PCD prior; no dynamic person/chair truth.

    GICP runs against simulated sensor measurements. This prior is still ideal
    geometry, not a SLAM reconstruction, so its map errors differ from hardware.
    """
    spacing = .08
    clouds = []
    def grid(a, b):
        u, v = np.meshgrid(a, b, indexing='ij')
        return u.ravel(), v.ravel()
    for model in world.findall('model'):
        if model.findtext('static', 'false') != 'true':
            continue
        model_pose = pose_matrix(model.findtext('pose'))
        for link in model.findall('link'):
            link_pose = model_pose @ pose_matrix(link.findtext('pose'))
            for collision in link.findall('collision'):
                transform = link_pose @ pose_matrix(collision.findtext('pose'))
                shape = collision.find('geometry')
                box, cylinder, sphere = shape.find('box'), shape.find('cylinder'), shape.find('sphere')
                parts = []
                if box is not None:
                    size = np.fromstring(box.findtext('size'), sep=' ')
                    axes = [np.linspace(-d/2, d/2, max(2, math.ceil(d/spacing)+1)) for d in size]
                    for fixed in range(3):
                        free = [i for i in range(3) if i != fixed]
                        a, b = grid(axes[free[0]], axes[free[1]])
                        for sign in (-1., 1.):
                            points = np.empty((len(a), 3))
                            points[:, free[0]], points[:, free[1]] = a, b
                            points[:, fixed] = sign*size[fixed]/2
                            parts.append(points)
                elif cylinder is not None:
                    r, height = float(cylinder.findtext('radius')), float(cylinder.findtext('length'))
                    angle, z = grid(np.linspace(0, 2*math.pi, max(12, math.ceil(2*math.pi*r/spacing)), endpoint=False),
                                    np.linspace(-height/2, height/2, max(2, math.ceil(height/spacing)+1)))
                    parts.append(np.column_stack([r*np.cos(angle), r*np.sin(angle), z]))
                    a, b = grid(np.linspace(-r, r, max(2, math.ceil(2*r/spacing)+1)),
                                np.linspace(-r, r, max(2, math.ceil(2*r/spacing)+1)))
                    mask = a*a+b*b <= r*r
                    for sign in (-1., 1.):
                        parts.append(np.column_stack([a[mask], b[mask], np.full(mask.sum(), sign*height/2)]))
                elif sphere is not None:
                    radius=float(sphere.findtext('radius'))
                    angle,latitude=grid(np.linspace(0,2*math.pi,max(12,math.ceil(2*math.pi*radius/spacing)),endpoint=False),
                                        np.linspace(-math.pi/2,math.pi/2,max(6,math.ceil(math.pi*radius/spacing))))
                    parts.append(np.column_stack([radius*np.cos(latitude)*np.cos(angle),
                        radius*np.cos(latitude)*np.sin(angle),radius*np.sin(latitude)]))
                if parts:
                    points = np.concatenate(parts) @ transform[:3, :3].T + transform[:3, 3]
                    # Keep high fixed structures in the prior, with the same
                    # scan-height selection applied later by real GICP code.
                    points = points[(points[:, 2] >= .08) &
                                    (points[:, 2] <= max(3., hardware['gicp']['max_height']))]
                    if len(points): clouds.append(points)
    if not clouds:
        raise ValueError('仿真静态场景没有可用于 GICP 的三维表面')
    points = np.concatenate(clouds)
    _, indices = np.unique(np.round(points/.02).astype('i4'), axis=0, return_index=True)
    points = points[indices].astype('<f4')
    header = (f'# static scene prior; not a SLAM map\nVERSION .7\nFIELDS x y z\nSIZE 4 4 4\n'
              f'TYPE F F F\nCOUNT 1 1 1\nWIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n'
              f'POINTS {len(points)}\nDATA binary\n')
    (folder/'map.pcd').write_bytes(header.encode()+points.tobytes())


def prepare(scene_name='normal', pedestrians=True, localization='lio', task='navigation', map_source='slam', backend='gazebo', pedestrian_behavior='yielding', assets='auto', test_case='none', viewer=False):
    from ament_index_python.packages import get_package_share_directory
    if pedestrian_behavior not in ('crossing', 'yielding'):
        raise ValueError('pedestrian_behavior 只能为 crossing/yielding')
    if backend not in ('gazebo', 'mujoco'):
        raise ValueError('backend 只能为 gazebo/mujoco')
    if localization not in ('lio', 'ground_truth'):
        raise ValueError('localization 只能为 lio 或 ground_truth')
    if task not in ('navigation', 'mapping', 'walking') or map_source not in ('scene', 'slam'):
        raise ValueError('task 只能为 navigation/mapping/walking，map_source 只能为 scene/slam')
    if task == 'walking' and (backend != 'mujoco' or localization != 'ground_truth'):
        raise ValueError('walking 是 MuJoCo 关节策略测试，使用 backend:=mujoco 和真值显示')
    if task == 'mapping' and localization != 'lio':
        raise ValueError('建图必须使用 localization:=lio，不能用真值替代里程计')
    if task == 'navigation' and map_source == 'slam' and localization == 'ground_truth':
        raise ValueError('SLAM地图使用自己的地图坐标，请保持 localization:=lio')
    from g1_nav.simulation.assets.lab_assets import available
    instruments=available(assets)
    if scene_name=='305' and instruments is None and assets!='builtin':
        raise ValueError('305详细场景缺少仪器/机械臂模型；先运行 bash scripts/start.sh simulation assets')
    selected = lab_scene.get_scene(scene_name)
    cache_root = Path.home()/'.cache/g1_nav/simulation'
    cache_root.mkdir(parents=True, exist_ok=True)
    cache = Path(tempfile.mkdtemp(prefix='run_', dir=cache_root))
    hardware = yaml.safe_load((ROOT/'config/hardware.yaml').read_text())
    if hardware.get('ros_domain_id') == 84:
        raise ValueError('84 为仿真专用通信域，请为实机 hardware.yaml 选择其他域编号')
    hardware.update(ros_domain_id=84, map_name=selected['map_name'])
    include_people = (task != 'mapping' or pedestrians) and bool(selected['people'])
    hardware['simulation'] = {'localization': localization, 'task': task, 'map_source': map_source, 'backend': backend,
                              'scene':selected['name'],
                              'scene_dimensions':selected.get('measured_dimensions',{'length_m':selected['width'],'width_m':selected['height']}),
                              'dimension_basis':selected.get('dimension_basis','场景设计净尺寸'),
                              'people_included': include_people, 'pedestrian_behavior': pedestrian_behavior,
                              'assets': 'chemlab' if instruments else 'builtin','test_case':test_case,
                              'asset_revision': instruments['revision'] if instruments else None}
    if backend == 'mujoco':
        from g1_nav.simulation.backends.locomotion import policy_assets, UNITREE_COMMIT
        _, policy = policy_assets()
        hardware['simulation']['joint_policy'] = dict(source='unitreerobotics/unitree_rl_mjlab',
            commit=UNITREE_COMMIT, sha256=json.loads((APP / 'simulation/assets/policy_assets.json').read_text())['policy.onnx']['sha256'],
            gait_phase='proportional below command norm 0.1; zero command remains standing')
        ranges = policy['commands']['base_velocity']['ranges']
        # Do not silently lower simulation limits: unsupported settings must be
        # explicit instead of producing a different planner than the real G1.
        from g1_nav.configuration.common import expand_config
        limits = expand_config(hardware)
        requested = {'lin_vel_x': (-min(limits['max_forward_speed'], .25), limits['max_forward_speed']),
                     'lin_vel_y': (-limits['max_lateral_speed'], limits['max_lateral_speed']),
                     'ang_vel_z': (-limits['max_yaw_speed'], limits['max_yaw_speed'])}
        for name, (low, high) in requested.items():
            if low < ranges[name][0] or high > ranges[name][1]:
                raise ValueError(f'实机速度配置超出 MuJoCo 策略支持范围：{name}；不会静默改变仿真导航参数')
    if hardware.get('dds', {}).get('navigation') != 'cyclonedds':
        raise ValueError('当前隔离仿真使用 CycloneDDS；请先统一 hardware.yaml 的导航 DDS，避免仿真与实机不一致')
    validate_config(hardware)
    (cache/'config').mkdir()
    (cache/'config/hardware.yaml').write_text(yaml.safe_dump(hardware, allow_unicode=True))
    (cache/'config/bt').symlink_to(ROOT/'config/bt', target_is_directory=True)
    scene = ET.parse(APP / 'simulation/scenes/lab.sdf')
    # SDFormat 1.9 adds lidar visibility_mask; Fortress uses sdformat12.
    scene.getroot().set('version', '1.9')
    world = scene.getroot().find('world')
    # Gazebo物理周期匹配200 Hz IMU，支持50 Hz雷达子扫描。
    world.find('physics/max_step_size').text = str(1/SENSOR_MODEL['imu_rate'])
    child(world, 'plugin', filename='ignition-gazebo-imu-system', name='gz::sim::systems::Imu')
    if backend=='gazebo':child(world,'plugin',filename='ignition-gazebo-contact-system',name='gz::sim::systems::Contact')
    # 地板、世界边界和地图必须共同改变，不能只缩放外观。
    floor = world.find("model[@name='floor']")
    floor_origin=selected.get('origin',[0.,0.])
    floor_x=floor_origin[0]+selected['width']/2;floor_y=floor_origin[1]+selected['height']/2
    floor.find('pose').text = f"{floor_x} {floor_y} -0.055 0 0 0"
    for size in floor.findall('.//box/size'):
        size.text = f"{selected['width']+2} {selected['height']+2} .1"
    if scene_name=='305':
        floor.find('pose').text=f"{floor_x} {floor_y} -0.05 0 0 0"
    # A quiet mapping session must not bake a stationary synthetic person
    # into the static map. Navigation's pedestrians=false still parks people.
    lab_scene.add_lab(world, selected, pedestrians, include_people, instruments)
    signature=scene_signature(world)
    # Mapping starts with an empty database. SLAM navigation loads measured
    # exports only; never construct a CAD fallback behind the user's back.
    (cache/'maps'/selected['map_name']).mkdir(parents=True,exist_ok=True)
    if task=='navigation' and map_source=='scene':
        make_map(world,cache/'maps'/selected['map_name'],selected,hardware)
        make_localization_map(world,cache/'maps'/selected['map_name'],hardware)
    initial_pose = list(selected['start']);truth_alignment=None
    if task == 'navigation' and map_source == 'slam':
        saved = ROOT/'maps'/selected['map_name']
        metadata = json.loads((saved/'simulation.json').read_text()) if (saved/'simulation.json').is_file() else {}
        if metadata.get('scene_signature') != signature:
            raise ValueError('没有本场景的有效 SLAM 地图。先运行 simulation backend:='+backend+' scene:='+scene_name+
                             ' task:=mapping，走过环境后运行 simulation save。旧地图不会作为真值先验回退。')
        if metadata.get('static_map') != hardware['static_map']:
            raise ValueError('二维地图导出参数已改变，请重新导出仿真 SLAM 地图后再导航')
        for name in ['map.pgm', 'map.yaml', 'map.pcd']:
            digest = hashlib.sha256((saved/name).read_bytes()).hexdigest()
            if digest != metadata.get('files_sha256', {}).get(name):
                raise ValueError('仿真地图文件不完整或已改变，请重新保存地图：'+name)
            shutil.copy2(saved/name, cache/'maps'/selected['map_name']/name)
        initial_pose = metadata['initial_pose']
        from g1_nav.simulation.truth_reference import checked_transform
        if checked_transform(metadata.get('truth_alignment')) is not None:
            truth_alignment=metadata['truth_alignment']
    hardware['simulation']['truth_alignment']=truth_alignment
    (cache/'config/hardware.yaml').write_text(yaml.safe_dump(hardware,allow_unicode=True))
    metadata = dict(scene=selected['name'], scene_signature=signature, task=task, cache=str(cache),
                    initial_pose=[0., 0., 0.] if task == 'mapping' else initial_pose,
                    map_source=map_source, truth_alignment=truth_alignment, people_included=include_people, backend=backend, map_name=selected['map_name'],
                    pedestrian_behavior=pedestrian_behavior,assets='chemlab' if instruments else 'builtin',
                    asset_revision=instruments['revision'] if instruments else None,test_case=test_case,
                    stations=selected['stations'],sensor_seed=42 if backend=='mujoco' else None,
                    scene_statistics=dict(models=len(world.findall('model')),
                        collisions=len(world.findall('.//collision')),
                        mesh_instances=len(world.findall('.//visual/geometry/mesh'))))
    (cache/'simulation.json').write_text(json.dumps(metadata, indent=2))
    profile = load_profile(ROOT/'config/robot_models.yaml', PROFILE)
    share = Path(get_package_share_directory(profile['description_package']))
    urdf = (share/profile['urdf_relative_path']).read_text()
    # Verify upstream hash and geometry through the existing project helper.
    from g1_nav.bringup.launch_common import self_filter_geometry
    geometry = self_filter_geometry(ROOT, PROFILE)
    template = Path(get_package_share_directory('nav2_bringup'))/'params/nav2_params.yaml'
    generate(cache, template, VENDOR_ROS)
    fastlio = yaml.safe_load((cache/'config/generated/fastlio.yaml').read_text())
    raw_range = float(fastlio['/**']['ros__parameters']['mapping']['det_range'])
    make_robot(world, hardware, profile, urdf, share, selected, raw_range)
    scene.write(cache/'lab.sdf', encoding='unicode', xml_declaration=True)
    if backend == 'mujoco':
        from g1_nav.simulation.backends.locomotion import ASSETS
        import subprocess
        subprocess.run([str(ASSETS/'venv/bin/python3'), str(APP / 'simulation/backends/locomotion.py'),
                        '--prepare', str(cache),*(['--with-viewer'] if viewer else [])], check=True, timeout=60)
    params = cache/'config/generated/nav2.yaml'
    nav = yaml.safe_load(params.read_text())
    # Keep the hardware evidence/expiry policy. The shared layer selects
    # reliable bounded readers when use_sim_time is enabled below.
    def simulation_time(value):
        if isinstance(value, dict):
            for key in value:
                if key == 'use_sim_time': value[key] = True
                else: simulation_time(value[key])
        elif isinstance(value, list):
            for item in value: simulation_time(item)
    simulation_time(nav)
    # BT action-client helper nodes are created internally by Nav2; named
    # server parameters alone do not reach them. They must share /clock too.
    nav.setdefault('/**', {}).setdefault('ros__parameters', {})['use_sim_time'] = True
    params.write_text(yaml.safe_dump(nav, sort_keys=False))
    for name in ['fastlio.yaml', 'gicp_localization.yaml', 'rtabmap_mapping.yaml']:
        path = cache/'config/generated'/name
        data = yaml.safe_load(path.read_text())
        for section in data.values(): section['ros__parameters']['use_sim_time'] = True
        path.write_text(yaml.safe_dump(data, sort_keys=False))
    # Only /clock, map/database paths and simulation isolation differ in these
    # algorithm files. Persist the exact source values for a reviewable audit.
    comparison = {'algorithm_audit': audit_configuration(cache, template, hardware),
        'task': task, 'map_source': map_source, 'static_map': hardware['static_map'],
        'scene_assets':metadata['assets'],'asset_revision':metadata['asset_revision'],
        'scene_statistics':metadata['scene_statistics'],'test_case':test_case,
        'sensors': dict(SENSOR_MODEL, raw_ray_limit_m=raw_range,
                        navigation_range_m=hardware['scan_max_range']),
        'sensor_translation_m': sensor_in_base(hardware)[1].tolist(),
        'sensor_rotation': sensor_in_base(hardware)[0].tolist(),
        'algorithm_configuration_source': 'src/g1_nav/configuration/generate_config.py',
        'localization_source': localization, 'backend': backend,
        'differences': ['ROS 域84、仅本机、仿真时钟',
            ('CPU规则射线，非真实非重复扫描' if backend == 'mujoco' else 'GPU规则射线，非真实非重复扫描'),
            ('保留物理身体回波及自身过滤' if backend == 'mujoco' else
             'GPU雷达排除自身显示网格；不验证实机自身遮挡，外部障碍仍保留'),
            '场景先验地图' if map_source == 'scene' else '仿真传感器经实机建图算法导出',
            '仿真定位先等待已知起点确认；实机保留默认自动初始化及人工初值入口',
            ('MuJoCo 29关节动力学与公开RL策略，不是宇树内置SDK步态；碰撞体采用策略原配胶囊近似' if backend == 'mujoco' else '底座为刚体，关节仅运动显示，不含平衡控制'),
            ('物理1000 Hz、策略50 Hz、真实关节反馈50 Hz、RViz目标30 FPS' if backend == 'mujoco' else '物理200 Hz、模型关节25 Hz、RViz目标30 FPS'),
            '仿真使用回环UDP和可靠的过滤点云QoS；实机保留原通信配置',
            '仿真用速度适配器代替SDK，未标定实机步态响应和执行延迟']}
    (cache/'configuration_check.json').write_text(json.dumps(comparison, ensure_ascii=False, indent=2))
    rviz = yaml.safe_load((ROOT/'config/rviz/navigation.rviz').read_text())
    rviz['Visualization Manager']['Displays'] = [d for d in rviz['Visualization Manager']['Displays']
                                                 if d.get('Class') != 'rviz_default_plugins/Image']
    # Keep all navigation/sensor rates. Only reduce optional display work and
    # discard queued visual messages instead of rendering stale clouds.
    rviz['Visualization Manager']['Global Options']['Frame Rate'] = 30
    for display in rviz['Visualization Manager']['Displays']:
        if display.get('Class') == 'rviz_default_plugins/PointCloud2':
            display['Enabled'] = False
            display['Topic']['Depth'] = 1
            display['Selectable'] = False
        if display.get('Class') == 'rviz_default_plugins/RobotModel':
            display['Update Interval'] = .05
    if localization == 'ground_truth':
        rviz['Visualization Manager']['Tools'] = [t for t in rviz['Visualization Manager']['Tools']
                                                 if t.get('Class') != 'rviz_default_plugins/SetInitialPose']
    if task == 'mapping':
        for display in rviz['Visualization Manager']['Displays']:
            if display.get('Name') == 'Saved map':
                display['Name'] = 'SLAM map'
                display['Topic']['Value'] = '/rtabmap/map'
            elif display.get('Name') == 'Live obstacle returns':
                display['Enabled'] = True
                display['Topic']['Value'] = '/cloud_registered'
            elif display.get('Name') not in ('Grid', 'Unitree G1'):
                display['Enabled'] = False
    if task == 'walking':
        for display in rviz['Visualization Manager']['Displays']:
            display['Enabled'] = display.get('Name') in ('Grid','Unitree G1')
    # A compact single dock leaves about 3/4 of RViz for the map.
    rviz['Panels'] = [dict(Class='rviz_common/Displays', Name='Displays')]
    view = rviz['Visualization Manager']['Views']['Current']
    view.update(Distance=16. if scene_name == 'normal' else 25., Pitch=1.2, Yaw=3.14)
    rviz['Window Geometry'] = dict(Height=850, Width=1400, **{'Hide Right Dock': True,
        'QMainWindow State': '000000ff00000000fd00000001000000000000014000000352fc0200000001fb'
        '000000100044006900730070006c0061007900730100000000000003520000001700ffffff00000432'
        '0000035200000004000000040000000800000008fc00000000'})
    (cache/'navigation.rviz').write_text(yaml.safe_dump(rviz, sort_keys=False))
    urdf = urdf.replace('filename="meshes/', f'filename="package://{profile["description_package"]}/meshes/')
    return cache, hardware, profile, urdf, geometry


if __name__ == '__main__':
    print(prepare()[0])
