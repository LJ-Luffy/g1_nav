#!/usr/bin/env python3
"""Read-only software checks. No ROS sensor launch, Unitree DDS init, or motion."""
import ast
import hashlib
import json
import os
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_prefix
from common import config_digest, validate_config
from launch_common import sdk_environment
from unitree_joint_state_bridge import load_profile

ROOT = Path(__file__).resolve().parents[1]


def main():
    errors = []
    def check(label, action):
        try:
            action()
            print('[通过] '+label)
        except Exception as e:
            errors.append(label)
            print('[缺少或错误] '+label+'：'+str(e))

    config_path = ROOT / 'config' / 'hardware.yaml'
    hardware = yaml.safe_load(config_path.read_text())
    check('硬件参数文件格式', lambda: validate_config(hardware))

    def syntax():
        for path in list((ROOT / 'scripts').glob('*.py')) + list((ROOT / 'launch').glob('*.py')):
            ast.parse(path.read_text(), filename=str(path))
        for path in (ROOT / 'scripts').glob('*.sh'):
            subprocess.run(['bash', '-n', str(path)], check=True, capture_output=True, text=True)
        for path in (ROOT / 'config').glob('*.xml'):
            ET.parse(path)
        for path in list((ROOT / 'config').glob('*.yaml')) + list((ROOT / 'config').glob('*.rviz')):
            yaml.safe_load(path.read_text())
        for path in (ROOT / 'config').glob('*.json'):
            json.loads(path.read_text())
        ET.parse(ROOT / 'ros2_ws' / 'src' / 'g1_description' / 'package.xml')
    check('Python、Bash、YAML、JSON、XML 文件格式', syntax)

    def robot_model():
        profile = load_profile(ROOT / 'config' / 'robot_models.yaml')
        package = profile['description_package']
        source_share = ROOT / 'ros2_ws' / 'src' / package
        urdf_path = source_share / profile['urdf_relative_path']
        raw = urdf_path.read_bytes()
        if hashlib.sha256(raw).hexdigest() != profile['upstream_urdf_sha256']:
            raise ValueError('官方 URDF 的 SHA-256 与固定来源不一致')
        robot = ET.fromstring(raw)
        movable = [joint.attrib['name'] for joint in robot.findall('joint')
                   if joint.attrib.get('type') in ('revolute', 'continuous')]
        configured = [joint['name'] for joint in profile['joints']]
        if movable != configured:
            raise ValueError('低状态关节名称/顺序与官方 URDF 不完全一致')
        child_links = {child.attrib['link'] for joint in robot.findall('joint')
                       for child in joint.findall('child')}
        roots = [link.attrib['name'] for link in robot.findall('link')
                 if link.attrib['name'] not in child_links]
        if roots != [profile['root_frame']]:
            raise ValueError(f'官方 URDF 根链接不是 {profile["root_frame"]}：{roots}')
        for mesh in robot.findall('.//mesh'):
            filename = mesh.attrib.get('filename', '')
            if not filename.startswith('meshes/') or not (source_share / filename).is_file():
                raise FileNotFoundError(f'官方 mesh 缺失或 URI 意外：{filename}')
        installed_share = Path(get_package_prefix(package)) / 'share' / package
        if not (installed_share / profile['urdf_relative_path']).is_file():
            raise FileNotFoundError(f'{package} 尚未 colcon build：{installed_share}')
        for mesh in robot.findall('.//mesh'):
            if not (installed_share / mesh.attrib['filename']).is_file():
                raise FileNotFoundError(f'安装空间缺少 {mesh.attrib["filename"]}')
    check('官方 G1 URDF、29 关节映射、mesh 和安装空间', robot_model)

    def generated():
        for name in ['fastlio.yaml', 'MID360_config.json', 'rtabmap_mapping.yaml',
                     'gicp_localization.yaml', 'nav2.yaml', 'generated_state.json']:
            if not (ROOT / 'config' / name).is_file():
                raise FileNotFoundError('请先运行 scripts/generate_config.py，缺少 '+name)
        state = json.loads((ROOT / 'config' / 'generated_state.json').read_text())
        if state['hardware_sha256'] != config_digest(config_path) or state['project_root'] != str(ROOT):
            raise ValueError('hardware.yaml 修改后，或文件复制到新位置后，需要重新生成配置')
        nav = yaml.safe_load((ROOT / 'config' / 'nav2.yaml').read_text())
        expected_map = ROOT / 'maps' / hardware['map_name'] / 'map.yaml'
        if nav['map_server']['ros__parameters']['yaml_filename'] != str(expected_map):
            raise ValueError('Nav2 地图路径不匹配')
        gicp = yaml.safe_load((ROOT / 'config' / 'gicp_localization.yaml').read_text())
        expected_pcd = ROOT / 'maps' / hardware['map_name'] / 'map.pcd'
        if gicp['gicp_localizer']['ros__parameters']['map_file'] != str(expected_pcd):
            raise ValueError('GICP 三维地图路径不匹配')
        if nav['planner_server']['ros__parameters']['GridBased']['plugin'] != 'nav2_smac_planner/SmacPlanner2D':
            raise ValueError('全局规划器未设为 SmacPlanner2D')
        if nav['controller_server']['ros__parameters']['FollowPath']['motion_model'] != 'Omni':
            raise ValueError('MPPI 未设为 Omni')
        mppi = nav['controller_server']['ros__parameters']['FollowPath']
        if not mppi.get('visualize') or mppi.get('TrajectoryVisualizer') != {
                'trajectory_step': 20, 'time_step': 5}:
            raise ValueError('MPPI RViz 轨迹可视化未启用或采样上限不匹配')
        for key in ('default_nav_to_pose_bt_xml', 'default_nav_through_poses_bt_xml'):
            if not Path(nav['bt_navigator']['ros__parameters'][key]).is_file():
                raise FileNotFoundError('找不到导航行为树 XML')
    check('配置已生成且路径一致', generated)

    def rviz_topics():
        expected = {
            'mapping': {
                ('rviz_default_plugins/Map', 'RTAB-Map 2D preview'): '/rtabmap/map',
                ('rviz_default_plugins/RobotModel', 'Unitree G1'): '/robot_description',
                ('rviz_default_plugins/PointCloud2', 'Registered MID360 cloud'): '/cloud_registered_body',
                ('rviz_default_plugins/PointCloud2', 'Live MID360 returns'): '/livox/points',
                ('rviz_default_plugins/Path', 'FAST-LIO trajectory'): '/path',
            },
            'navigation': {
                ('rviz_default_plugins/Map', 'Saved map'): '/map',
                ('rviz_default_plugins/Map', 'Global costmap'): '/global_costmap/costmap',
                ('rviz_default_plugins/Map', 'Local costmap'): '/local_costmap/costmap',
                ('rviz_default_plugins/RobotModel', 'Unitree G1'): '/robot_description',
                ('rviz_default_plugins/Polygon', 'Robot footprint'): '/local_costmap/published_footprint',
                ('rviz_default_plugins/Path', 'Global planned path'): '/plan',
                ('rviz_default_plugins/Path', 'MPPI local path'): '/transformed_global_plan',
                ('rviz_default_plugins/MarkerArray', 'MPPI candidate trajectories'): '/trajectories',
                ('rviz_default_plugins/PointCloud2', 'Live MID360 returns'): '/livox/points',
                ('rviz_default_plugins/Pose', 'Goal pose'): '/goal_pose',
                ('rviz_default_plugins/MarkerArray', 'People 3D markers'): '/human_pose_markers',
                ('rviz_default_plugins/MarkerArray', 'Detection 3D markers'):
                    '/nu_ros2/detect_poses',
                ('rviz_default_plugins/PoseArray', 'Detected poses'): '/nu_ros2/poses',
                ('rviz_default_plugins/Camera', 'D455_HeadCamera'):
                    '/head_camera/d455/color/image_raw',
            },
        }
        for mode, topics in expected.items():
            rviz = yaml.safe_load((ROOT / 'config' / (mode+'.rviz')).read_text())
            manager = rviz['Visualization Manager']
            if manager['Global Options']['Fixed Frame'] != 'map':
                raise ValueError(mode+' RViz Fixed Frame 应为 map')
            displays = {(item['Class'], item['Name']): item for item in manager['Displays']}
            for key, topic in topics.items():
                display = displays.get(key)
                if not display or not display.get('Enabled'):
                    raise ValueError(mode+' RViz 缺少已开启图层 '+key[1])
                field = 'Description Topic' if key[0].endswith('/RobotModel') else 'Topic'
                if display.get(field, {}).get('Value') != topic:
                    raise ValueError(mode+' RViz 图层 '+key[1]+' 话题不匹配')
            if mode == 'navigation':
                camera = displays[('rviz_default_plugins/Camera', 'D455_HeadCamera')]
                if camera.get('Image Rendering') != 'background and overlay' or not all(
                        camera.get('Visibility', {}).get(name) for name in
                        ('Live MID360 returns', 'MPPI candidate trajectories', 'TF',
                         'People 3D markers', 'Detection 3D markers', 'Detected poses')):
                    raise ValueError('D455 相机未启用关键 3D 叠加层')
                if manager['Views']['Current']['Class'] != 'rviz_default_plugins/ThirdPersonFollower':
                    raise ValueError('导航 RViz 未使用可旋转的 3D 跟随视角')
                if not rviz.get('Window Geometry', {}).get('QMainWindow State'):
                    raise ValueError('导航 RViz 缺少侧边相机窗口布局')
    check('建图和导航 RViz 图层与 ROS 话题一致', rviz_topics)

    packages = {'livox_ros_driver2': 'livox_ros_driver2_node', 'fast_lio': 'fastlio_mapping',
                'rtabmap_slam': 'rtabmap', 'g1_navigation': 'gicp_localizer',
                'nav2_map_server': 'map_server', 'nav2_controller': 'controller_server',
                'nav2_planner': 'planner_server', 'nav2_bt_navigator': 'bt_navigator',
                'nav2_velocity_smoother': 'velocity_smoother', 'nav2_lifecycle_manager': 'lifecycle_manager',
                'rviz2': 'rviz2',
                'robot_state_publisher': 'robot_state_publisher',
                'tf2_ros': 'static_transform_publisher'}
    def package_check():
        for package, executable in packages.items():
            prefix = Path(get_package_prefix(package))
            path = prefix / 'lib' / package / executable
            if not path.is_file():
                raise FileNotFoundError(str(path))
            result = subprocess.run(['ldd', str(path)], capture_output=True, text=True, timeout=10)
            missing = [line.strip() for line in result.stdout.splitlines() if 'not found' in line]
            if missing:
                raise RuntimeError(package+': '+'; '.join(missing))
        converter = Path(get_package_prefix('g1_navigation')) / 'lib' / 'g1_navigation' / 'livox_cloud_converter'
        if not converter.is_file():
            raise FileNotFoundError(str(converter))
        for package in ['rmw_fastrtps_cpp', 'sensor_msgs_py', 'sensor_msgs', 'std_msgs',
                        'rtabmap_msgs', 'nav2_rviz_plugins', 'nav2_mppi_controller',
                        'nav2_smac_planner', 'g1_description']:
            get_package_prefix(package)
        import rclpy
        import numpy
        import cv2
        import scipy
    check('ROS 2 包、可执行程序和动态库', package_check)

    def dds():
        path = Path(hardware['cyclonedds_prefix']).expanduser() / 'lib' / 'libddsc.so'
        if not path.is_file():
            raise FileNotFoundError(str(path))
    check('本地 Cyclone DDS 原生库', dds)

    def sdk():
        child_env = os.environ.copy()
        child_env.update(sdk_environment(hardware))
        result = subprocess.run(['/usr/bin/python3', '-c',
            'import importlib.metadata as m; '
            'from unitree_sdk2py.core.channel import ChannelFactoryInitialize; '
            'from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_; '
            'from unitree_sdk2py.utils.crc import CRC; '
            'from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient; '
            'assert m.version("cyclonedds")=="0.10.2"; '
            'assert callable(LocoClient.SetVelocity); print("imports OK")'],
            env=child_env, capture_output=True, text=True, timeout=30)
        if result.returncode:
            raise RuntimeError('SDK/Python 绑定无法导入。先运行 bash scripts/install_sdk.sh。\n'+result.stderr.strip())
    check('宇树 SDK 和 Cyclone DDS Python 绑定（只导入）', sdk)

    def launch_args():
        child_env = os.environ.copy()
        child_env['ROS_LOG_DIR'] = str(ROOT / 'ros2_ws' / 'log' / 'offline_check')
        child_env['PYTHONDONTWRITEBYTECODE'] = '1'
        for mode in ['mapping', 'navigation', 'robot_visualization']:
            result = subprocess.run(['/usr/bin/python3', '/opt/ros/humble/bin/ros2', 'launch',
                str(ROOT / 'launch' / (mode+'.launch.py')), '--show-args'], env=child_env,
                capture_output=True, text=True, timeout=30)
            if result.returncode:
                raise RuntimeError(result.stderr.strip() or result.stdout.strip())
            if mode in ('mapping', 'navigation') and not all(name in result.stdout for name in
                    ['enable_robot_model', 'enable_joint_feedback', 'robot_profile']):
                raise RuntimeError(mode+' launch 缺少机器人模型参数')
            if mode == 'navigation' and not all(name in result.stdout for name in
                    ['enable_d455_camera', 'enable_d455_mount_tf']):
                raise RuntimeError('navigation launch 缺少 D455 相机参数')
    check('三个启动文件可解析（不启动节点）', launch_args)

    if not hardware['hardware_verified']:
        print('[正常] hardware_verified=false，保留待确认参数。')
    if errors:
        print('\n离线检查尚未完成，请处理上面的缺少或错误。')
        return 1
    print('\n离线软件准备通过。检查过程没有初始化 Unitree DDS，也没有发送运动指令。')
    return 0


if __name__ == '__main__':
    sys.exit(main())
