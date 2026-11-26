from g1_nav.paths import ROOT, APP
import atexit
import sys
from pathlib import Path
import yaml

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction,
                            RegisterEventHandler, EmitEvent, SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from g1_nav.bringup.launch_common import (ready_config, frontend, localization_backend, python_process,
                           robot_visualization, sdk_environment, rviz, dds_launch_actions)
from g1_nav.camera.camera_control import load_config as load_camera_config, DISPLAY_TOPIC
from g1_nav.configuration.common import dds_environment, dds_settings
from g1_nav.robot.motion_safety import acquire_command_lock
from g1_nav.bringup.session import LaunchSession


def launch_boolean(context, name):
    value = LaunchConfiguration(name).perform(context).lower()
    if value not in ('true', 'false'):
        raise ValueError(f'{name} 只能是 true 或 false')
    return value == 'true'


def bridge_exited(event, context):
    if context.is_shutdown:
        return []
    return [LogInfo(msg=f'速度桥接进程退出（code={event.returncode}），停止本次导航；请查看上方G1速度接口错误及ROS日志'),
            EmitEvent(event=Shutdown(reason='速度执行链已退出，不能继续导航'))]


def setup(context):
    config = ready_config(ROOT)
    map_dir = ROOT / 'maps' / config['map_name']
    for file in ['map.pcd', 'map.pgm', 'map.yaml']:
        if not (map_dir / file).is_file():
            raise RuntimeError(f'还没有真实地图：{map_dir / file}。先建图并保存，才能启动定位导航')
    enabled = launch_boolean(context, 'enable_motion')
    model_enabled = launch_boolean(context, 'enable_robot_model')
    feedback_enabled = launch_boolean(context, 'enable_joint_feedback')
    robot_profile = LaunchConfiguration('robot_profile').perform(context)
    if enabled and not (model_enabled and feedback_enabled):
        raise RuntimeError('实机导航需要机器人模型和实时关节反馈进行自身过滤；请保留 enable_robot_model:=true 和 enable_joint_feedback:=true')
    if enabled and not (Path(config['cyclonedds_prefix']).expanduser() / 'lib' / 'libddsc.so').exists():
        raise RuntimeError('找不到配置指定的原生 Cyclone DDS 库')
    # 在创建所有导航节点之前拒绝重复启动，避免两套Nav2给同一个速度桥接发指令。
    # 保留至launch进程退出；速度桥接另有发送锁，覆盖节点退出期间的交接。
    navigation_lock = acquire_command_lock(config['network_interface'], role='navigation')
    try:
        # 原launch退出但SDK节点尚在时，也不能先启动另一套Nav2。
        with acquire_command_lock(config['network_interface']):
            pass
    except BaseException:
        navigation_lock.close()
        raise
    atexit.register(navigation_lock.close)
    params = str(ROOT / 'config' / 'generated' / 'nav2.yaml')
    command_bridge = python_process(ROOT, 'robot.g1_cmd_bridge', ROOT / 'config' / 'hardware.yaml',
        ['--ros-args', '-p', 'dry_run:='+('false' if enabled else 'true')], sdk_environment(config) if enabled else {})
    nav_nodes = [
        RegisterEventHandler(OnProcessExit(target_action=command_bridge, on_exit=bridge_exited)),
        ExecuteProcess(cmd=['/usr/bin/python3',str(APP / 'stations/stations.py'),
            '--motion-mode','hardware' if enabled else 'dry_run','serve'],output='screen'),
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             parameters=[params], output='screen'),
        Node(package='nav2_controller', executable='controller_server', name='controller_server',
             parameters=[params], output='screen', remappings=[('cmd_vel', 'cmd_vel_nav')]),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother', name='velocity_smoother',
             parameters=[params], output='screen',
             remappings=[('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel')]),
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             parameters=[params], output='screen'),
        Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server',
             parameters=[params], output='screen', remappings=[('cmd_vel', 'cmd_vel_nav')]),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
             parameters=[params], output='screen'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_navigation',
             parameters=[{'use_sim_time': False, 'autostart': True, 'node_names': [
                 'map_server', 'controller_server', 'planner_server', 'velocity_smoother', 'behavior_server', 'bt_navigator']}],
             output='screen'),
        command_bridge]
    if model_enabled:
        nav_nodes.extend(robot_visualization(ROOT, config, robot_profile, feedback_enabled))
    evaluation_arg = LaunchConfiguration('evaluation').perform(context).lower()
    evaluation_enabled = (config.get('evaluation', {}).get('enabled', True)
                          if evaluation_arg == 'auto' else launch_boolean(context, 'evaluation'))
    if evaluation_enabled:
        evaluation_dir=Path(LaunchConfiguration('evaluation_dir').perform(context)).expanduser()
        if not evaluation_dir.is_absolute():evaluation_dir=ROOT/evaluation_dir
        nav_nodes.append(ExecuteProcess(
            cmd=['/usr/bin/python3', str(APP / 'evaluation/navigation_metrics.py'),
                 '--config', str(ROOT / 'config/hardware.yaml'),
                 '--nav-config', params,
                 '--output-dir',str(evaluation_dir),
                 '--mode', 'hardware' if enabled else 'dry_run'],
            output='screen', sigterm_timeout='20', sigkill_timeout='5'))
    # Keep RViz on the same local transport as navigation. Remote camera DDS
    # reassembly runs in a separate process, with a bounded latest-frame handoff.
    rviz_env = dds_environment(dds_settings(config)['navigation'], base=context.environment,
                               domain=config['ros_domain_id'], local_only=False)
    camera_actions = []
    camera_requested = launch_boolean(context, 'camera') and launch_boolean(context, 'rviz')
    try:
        camera_config = load_camera_config(ROOT / 'config' / 'camera.yaml')
        if camera_config['ros_domain_id'] != config['ros_domain_id']:
            raise ValueError('camera.yaml 与 hardware.yaml 的 ROS 域编号不一致')
        if launch_boolean(context, 'rviz'):
            camera_actions.append(ExecuteProcess(
                cmd=['/usr/bin/python3', str(APP / 'camera/camera_relay.py')], output='screen'))
        if camera_requested:
            camera_actions.append(ExecuteProcess(
                cmd=['/usr/bin/python3', '-m', 'g1_nav.camera.camera_control',
                     'start', '--no-wait'], output='screen'))
    except (OSError, ValueError, TypeError, KeyError, yaml.YAMLError) as error:
        camera_actions.append(LogInfo(msg=f'相机配置未就绪，导航继续启动：{error}'))
    nav_nodes.append(rviz(ROOT, True, IfCondition(LaunchConfiguration('rviz')),
                          env=rviz_env, remappings=[('/camera/color/image_raw', DISPLAY_TOPIC)]))
    session = LaunchSession('hardware' if enabled else 'dry_run',
        dict(enable_motion=enabled, rviz=launch_boolean(context, 'rviz'),
             camera=launch_boolean(context, 'camera')), evaluation_enabled,
        lambda: context.asyncio_loop.call_soon_threadsafe(context.emit_event_sync,
            Shutdown(reason='网页结束导航并保存报告')))
    return ([SetEnvironmentVariable(key, value) for key, value in session.environment.items()]
            + dds_launch_actions(config) + camera_actions + frontend(
                ROOT, config, navigation=True,
                self_filter_profile=robot_profile if model_enabled and feedback_enabled else None)
            + [localization_backend(ROOT)] + nav_nodes)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', description='Open RViz'),
        DeclareLaunchArgument('camera', default_value='true',
                             description='Start the independent PC2 camera service alongside RViz'),
        DeclareLaunchArgument('evaluation', default_value='auto',
                             description='Record navigation evaluation: auto follows hardware.yaml; true/false overrides'),
        DeclareLaunchArgument('evaluation_dir',default_value='logs/evaluation',
                             description='报告保存位置，相对项目根目录；开发验证使用 logs/development'),
        DeclareLaunchArgument('enable_motion', default_value='false',
                             description='Connect to G1 velocity API; default false sends no movement commands'),
        DeclareLaunchArgument('enable_robot_model', default_value='true',
                             description='Publish the official robot model and show it in RViz'),
        DeclareLaunchArgument('enable_joint_feedback', default_value='true',
                             description='Read-only Unitree rt/lowstate; false keeps a static zero pose'),
        DeclareLaunchArgument('robot_profile', default_value='g1_29dof_rev_1_0',
                             description='Profile key from config/robot_models.yaml'),
        OpaqueFunction(function=setup)])
