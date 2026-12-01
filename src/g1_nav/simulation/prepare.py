#!/usr/bin/env python3
"""只生成仿真缓存；不改实机配置、地图或上游 G1 模型。"""
from g1_nav.paths import ROOT, APP, VENDOR_ROS
import math
import hashlib
import json
import shutil
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

from g1_nav.configuration.common import sensor_in_base, validate_config
from g1_nav.configuration.generate_config import generate
from g1_nav.robot.unitree_joint_state_bridge import load_profile
from g1_nav.simulation.scenes import scene as scenes

from g1_nav.simulation.robot import SENSOR_MODEL
from g1_nav.simulation.maps import scene_signature, make_map, make_localization_map

PROFILE = 'g1_29dof_rev_1_0'
SIMULATED_GAIT = dict(heading_response_time=1.2, heading_min_translation=0., heading_min_lateral_translation=0.)
GAIT_CONFIG = ('nav2.yaml', 'controller_server', 'ros__parameters', 'FollowPath')

def compare_algorithm_config(reference, simulated, path=(), overrides=None):
    """Audit the shared settings and record the explicit actuator profile."""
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
    if path[:-1] == GAIT_CONFIG and path[-1] in SIMULATED_GAIT:
        if simulated != SIMULATED_GAIT[path[-1]]:
            raise ValueError('仿真步态参数与配置不符：'+'.'.join(path))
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


def prepare(scene_name='normal', pedestrians=True, localization='lio', task='navigation',
            map_source='slam', pedestrian_behavior='yielding', assets='auto',
            test_case='none', viewer=False, doors='auto', door_seed=None, locomotion='unitree_29'):
    from ament_index_python.packages import get_package_share_directory
    if pedestrian_behavior not in ('crossing', 'yielding'):
        raise ValueError('pedestrian_behavior 只能为 crossing/yielding')
    if localization not in ('lio', 'ground_truth'):
        raise ValueError('localization 只能为 lio 或 ground_truth')
    if task not in ('navigation', 'mapping', 'walking') or map_source not in ('scene', 'slam'):
        raise ValueError('task 只能为 navigation/mapping/walking，map_source 只能为 scene/slam')
    if task == 'walking' and localization != 'ground_truth':
        raise ValueError('walking 是 MuJoCo 关节策略测试，需要真值显示')
    if task == 'mapping' and localization != 'lio':
        raise ValueError('建图必须使用 localization:=lio，不能用真值替代里程计')
    if task == 'navigation' and map_source == 'slam' and localization == 'ground_truth':
        raise ValueError('SLAM地图使用自己的地图坐标，请保持 localization:=lio')
    from g1_nav.simulation.assets.lab_assets import available
    instruments=available(assets)
    if scene_name=='305' and instruments is None and assets!='builtin':
        raise ValueError('305详细场景缺少仪器/机械臂模型；先运行 bash scripts/start.sh simulation assets')
    selected = scenes.get_scene(scene_name)
    if doors not in ('auto','open','closed','random'):
        raise ValueError('doors 只能为 auto/open/closed/random')
    if scene_name=='305' and task=='mapping' and doors not in ('auto','open'):
        raise ValueError('305建图使用 doors:=open，保持门洞可通行；导航时再随机关闭门')
    cache_root = Path.home()/'.cache/g1_nav/simulation'
    cache_root.mkdir(parents=True, exist_ok=True)
    cache = Path(tempfile.mkdtemp(prefix='run_', dir=cache_root))
    hardware = yaml.safe_load((ROOT/'config/hardware.yaml').read_text())
    if hardware.get('ros_domain_id') == 84:
        raise ValueError('84 为仿真专用通信域，请为实机 hardware.yaml 选择其他域编号')
    hardware.update(ros_domain_id=84, map_name=selected['map_name'])
    include_people = (task != 'mapping' or pedestrians) and bool(selected['people'])
    hardware['simulation'] = {'localization': localization, 'task': task, 'map_source': map_source, 'backend': 'mujoco',
                              'scene':selected['name'],
                              'scene_dimensions':selected.get('measured_dimensions',{'length_m':selected['width'],'width_m':selected['height']}),
                              'dimension_basis':selected.get('dimension_basis','场景设计净尺寸'),
                              'people_included': include_people, 'pedestrian_behavior': pedestrian_behavior,
                              'assets': 'chemlab' if instruments else 'builtin','test_case':test_case,
                              'asset_revision': instruments['revision'] if instruments else None}
    from g1_nav.simulation.backends.locomotion import ASSETS, CONTROLLERS, UNITREE_COMMIT, gr00t_assets, policy_assets
    if locomotion not in CONTROLLERS:
        raise ValueError(f'locomotion 可选 {"、".join(CONTROLLERS)}')
    _, policy = policy_assets()
    hardware['simulation']['joint_policy'] = dict(source='unitreerobotics/unitree_rl_mjlab',
        commit=UNITREE_COMMIT, sha256=json.loads((APP / 'simulation/assets/policy_assets.json').read_text())['policy.onnx']['sha256'],
        gait_phase='proportional below command norm 0.1; zero command remains standing')
    if locomotion == 'gr00t_decoupled':
        from g1_nav.simulation.backends.decoupled import SOURCE, REVISION
        hardware['simulation']['joint_policy'] = dict(source=SOURCE, commit=REVISION, weights=gr00t_assets(),
            command_modes=['balance', 'walk'], outputs=15, observations=516, rate_hz=50)
    hardware['simulation']['locomotion'] = locomotion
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
    scene = ET.parse(APP / 'simulation/scenes/world.sdf')
    world = scene.getroot().find('world')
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
    scenes.add_lab(world, selected, include_people=include_people, assets=instruments)
    signature=scene_signature(world)
    # Mapping starts with an empty database. SLAM navigation loads measured
    # exports only; never construct a CAD fallback behind the user's back.
    (cache/'maps'/selected['map_name']).mkdir(parents=True,exist_ok=True)
    if task=='navigation' and map_source=='scene':
        make_map(world,cache/'maps'/selected['map_name'],selected,hardware)
        make_localization_map(world,cache/'maps'/selected['map_name'],hardware)
    initial_pose = list(selected['start']);truth_alignment=None;map_construction=None
    if task == 'navigation' and map_source == 'slam':
        saved = ROOT/'maps'/selected['map_name']
        metadata = json.loads((saved/'simulation.json').read_text()) if (saved/'simulation.json').is_file() else {}
        if metadata.get('scene_signature') != signature:
            raise ValueError('没有本场景的有效 SLAM 地图。先运行 simulation scene:='+scene_name+
                             ' task:=mapping，走过环境后运行 simulation save。旧地图不会作为真值先验回退。')
        if metadata.get('static_map') != hardware['static_map']:
            raise ValueError('二维地图导出参数已改变，请重新导出仿真 SLAM 地图后再导航')
        for name in ['map.pgm', 'map.yaml', 'map.pcd']:
            digest = hashlib.sha256((saved/name).read_bytes()).hexdigest()
            if digest != metadata.get('files_sha256', {}).get(name):
                raise ValueError('仿真地图文件不完整或已改变，请重新保存地图：'+name)
            shutil.copy2(saved/name, cache/'maps'/selected['map_name']/name)
        initial_pose = metadata['initial_pose']
        map_construction=metadata.get('map_update')
        from g1_nav.simulation.truth_reference import checked_transform
        if checked_transform(metadata.get('truth_alignment')) is not None:
            truth_alignment=metadata['truth_alignment']
    hardware['simulation']['truth_alignment']=truth_alignment
    hardware['simulation']['map_construction']=map_construction
    door_states=None
    if scene_name=='305':
        from g1_nav.simulation.scenes.lab_305 import set_door_states
        mode=('random' if task=='navigation' else 'open') if doors=='auto' else doors
        # Validate/copy the canonical open-door map above. Closed leaves are
        # changes observed by the same live lidar, not baked into a new prior.
        door_states=set_door_states(world,mode,door_seed)
        hardware['simulation']['doors']=door_states
    (cache/'config/hardware.yaml').write_text(yaml.safe_dump(hardware,allow_unicode=True))
    metadata = dict(scene=selected['name'], scene_signature=signature, task=task, cache=str(cache),
                    initial_pose=[0., 0., 0.] if task == 'mapping' else initial_pose,
                    map_source=map_source, truth_alignment=truth_alignment, map_construction=map_construction,
                    people_included=include_people, backend='mujoco', locomotion=locomotion, map_name=selected['map_name'],
                    pedestrian_behavior=pedestrian_behavior,assets='chemlab' if instruments else 'builtin',
                    doors=door_states,runtime_scene_signature=scene_signature(world),
                    asset_revision=instruments['revision'] if instruments else None,test_case=test_case,
                    stations=selected['stations'],sensor_seed=42,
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
    scene.write(cache/'lab.sdf', encoding='unicode', xml_declaration=True)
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
    follow = nav['controller_server']['ros__parameters']['FollowPath']
    if follow['plugin'] == 'g1_navigation::G1HeadingController':
        # The simulated gait has its own measured stopping response.
        follow.update(SIMULATED_GAIT)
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
        'map_construction':map_construction,
        'scene_assets':metadata['assets'],'asset_revision':metadata['asset_revision'],
        'scene_statistics':metadata['scene_statistics'],'test_case':test_case,
        'doors':door_states,
        'sensors': dict(SENSOR_MODEL, raw_ray_limit_m=raw_range,
                        navigation_range_m=hardware['scan_max_range'],
                        mount_body='torso_link',
                        articulation='measured_waist_joints',
                        reflectivity='constant_100',device_return_tags=False),
        'sensor_translation_m': sensor_in_base(hardware)[1].tolist(),
        'sensor_rotation': sensor_in_base(hardware)[0].tolist(),
        'algorithm_configuration_source': 'src/g1_nav/configuration/generate_config.py',
        'localization_source': localization, 'backend': 'mujoco',
        'differences': ['ROS 域84、仅本机、仿真时钟',
            'CPU规则射线，保留物理身体回波及自身过滤',
            ('场景先验地图' if map_source == 'scene' else
             '传感器地图经静态场景几何约束校准；不用于评价纯SLAM建图精度'
             if (map_construction or {}).get('method')=='measured_keyframes_registered_to_static_scene'
             else '仿真传感器经实机建图算法导出'),
            '仿真定位先等待已知起点确认；实机保留默认自动初始化及人工初值入口',
            'MuJoCo 29关节动力学与公开RL策略；碰撞体采用策略原配胶囊近似',
            '物理1000 Hz、策略50 Hz、关节反馈50 Hz、RViz目标30 FPS',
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
