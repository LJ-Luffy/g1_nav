#!/usr/bin/env python3
"""Read-only software checks. No ROS sensor launch, Unitree DDS init, or motion."""
import ast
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
    check('Python、Bash、YAML、JSON、XML 文件格式', syntax)

    def generated():
        for name in ['fastlio.yaml', 'MID360_config.json', 'rtabmap_mapping.yaml',
                     'rtabmap_localization.yaml', 'nav2.yaml', 'generated_state.json']:
            if not (ROOT / 'config' / name).is_file():
                raise FileNotFoundError('请先运行 scripts/generate_config.py，缺少 '+name)
        state = json.loads((ROOT / 'config' / 'generated_state.json').read_text())
        if state['hardware_sha256'] != config_digest(config_path) or state['project_root'] != str(ROOT):
            raise ValueError('hardware.yaml 修改后，或文件复制到新位置后，需要重新生成配置')
        nav = yaml.safe_load((ROOT / 'config' / 'nav2.yaml').read_text())
        expected_map = ROOT / 'maps' / hardware['map_name'] / 'map.yaml'
        if nav['map_server']['ros__parameters']['yaml_filename'] != str(expected_map):
            raise ValueError('Nav2 地图路径不匹配')
        for key in ('default_nav_to_pose_bt_xml', 'default_nav_through_poses_bt_xml'):
            if not Path(nav['bt_navigator']['ros__parameters'][key]).is_file():
                raise FileNotFoundError('找不到导航行为树 XML')
    check('配置已生成且路径一致', generated)

    packages = {'livox_ros_driver2': 'livox_ros_driver2_node', 'fast_lio': 'fastlio_mapping',
                'rtabmap_slam': 'rtabmap', 'pointcloud_to_laserscan': 'pointcloud_to_laserscan_node',
                'nav2_map_server': 'map_server', 'nav2_controller': 'controller_server',
                'nav2_planner': 'planner_server', 'nav2_bt_navigator': 'bt_navigator',
                'nav2_velocity_smoother': 'velocity_smoother', 'nav2_lifecycle_manager': 'lifecycle_manager',
                'rviz2': 'rviz2'}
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
        for package in ['rmw_fastrtps_cpp', 'sensor_msgs_py', 'rtabmap_msgs', 'nav2_rviz_plugins']:
            get_package_prefix(package)
        import rclpy
        import numpy
        import cv2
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
        for mode in ['mapping', 'navigation']:
            result = subprocess.run(['/usr/bin/python3', '/opt/ros/humble/bin/ros2', 'launch',
                str(ROOT / 'launch' / (mode+'.launch.py')), '--show-args'], env=child_env,
                capture_output=True, text=True, timeout=30)
            if result.returncode:
                raise RuntimeError(result.stderr.strip() or result.stdout.strip())
    check('两个启动文件可解析（不启动节点）', launch_args)

    if not hardware['hardware_verified']:
        print('[正常] hardware_verified=false，保留待确认参数。')
    if errors:
        print('\n离线检查尚未完成，请处理上面的缺少或错误。')
        return 1
    print('\n离线软件准备通过。默认导航模式不连接 G1；真实通信与运动尚未验证。')
    return 0


if __name__ == '__main__':
    sys.exit(main())
