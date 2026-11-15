"""独立 Gazebo/MuJoCo 仿真入口：不启动实机驱动、PC2 服务或宇树 SDK。"""
from g1_nav.paths import ROOT, APP
import os
import json
import math
from pathlib import Path
import shutil
import sys
import yaml

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable, UnsetEnvironmentVariable, EmitEvent, TimerAction)
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from g1_nav.simulation.prepare import prepare
from g1_nav.simulation.robot import SENSOR_MODEL
from g1_nav.simulation.scenes.scene import get_scene
from g1_nav.simulation.bridge import PARTITION, DDS_URI
from g1_nav.simulation.rendering.graphics import rendering_environment, gazebo_gui_environment
from g1_nav.configuration.common import DDS_PROFILE_VARIABLES
from g1_nav.bringup.launch_common import cloud_converter_parameters


def boolean(context, name):
    value = LaunchConfiguration(name).perform(context).lower()
    if value not in ('true','false'):
        raise ValueError(name+' 只能为 true/false')
    return value == 'true'


def stop_gazebo(_context):
    # Stop the server before ROS disconnects its sensor subscribers. Sending
    # only SIGINT sometimes stalls Fortress's rendering teardown under load.
    import subprocess
    try:
        subprocess.run(['ign', 'service', '-s', '/server_control',
            '--reqtype', 'ignition.msgs.ServerControl', '--reptype', 'ignition.msgs.Boolean',
            '--timeout', '1500', '--req', 'stop: true'],
            env={**os.environ, 'IGN_PARTITION': PARTITION},
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=2)
    except subprocess.TimeoutExpired:
        pass  # The ordinary process shutdown also handles an unready server.
    return []


def setup(context):
    from ament_index_python.packages import get_package_prefix
    backend = LaunchConfiguration('backend').perform(context)
    if backend not in ('gazebo','mujoco'):
        raise ValueError('backend 只能为 gazebo/mujoco')
    try:
        if backend == 'gazebo': get_package_prefix('ros_gz_bridge')
        get_package_prefix('g1_navigation')
    except LookupError as error:
        raise RuntimeError('请先安装 Gazebo 依赖并编译项目，参见主 README 的仿真章节') from error
    if backend == 'gazebo' and not shutil.which('ign'):
        raise RuntimeError('未安装 Gazebo Fortress；参见主 README 的仿真章节')
    if backend == 'gazebo' and not (Path(get_package_prefix('g1_navigation'))/'lib/libg1_sim_visuals.so').is_file():
        raise RuntimeError('缺少 Gazebo 外观插件，请按 README 重新编译 g1_navigation')
    duration = float(LaunchConfiguration('duration').perform(context))
    if not math.isfinite(duration) or not 0 <= duration <= 86400:
        raise ValueError('duration 必须为0～86400秒；0表示不自动结束')
    scene = get_scene(LaunchConfiguration('scene').perform(context))
    dimensions=scene.get('measured_dimensions')
    size_label=(f"前侧净长 {dimensions['length_front_m']:g} m，主体净深 {dimensions['depth_main_m']:g} m，走廊净宽 {dimensions['corridor_width_m']:g} m"
                if dimensions else f"{scene['width']:g}×{scene['height']:g} m")
    localization = LaunchConfiguration('localization').perform(context)
    task = LaunchConfiguration('task').perform(context)
    people_arg=LaunchConfiguration('pedestrians').perform(context).lower()
    moving_people=(task!='mapping') if people_arg=='auto' else boolean(context,'pedestrians')
    moving_people=moving_people and bool(scene['people'])
    if task == 'walking': localization = 'ground_truth'
    map_source = LaunchConfiguration('map_source').perform(context)
    pedestrian_behavior = LaunchConfiguration('pedestrian_behavior').perform(context)
    pedestrian_seed=int(LaunchConfiguration('pedestrian_seed').perform(context))
    if not 0<=pedestrian_seed<2**31:raise ValueError('pedestrian_seed应为0～2147483647的整数')
    assets=LaunchConfiguration('assets').perform(context)
    test_case=LaunchConfiguration('test').perform(context)
    doors=LaunchConfiguration('doors').perform(context)
    door_seed=LaunchConfiguration('door_seed').perform(context)
    door_seed=None if door_seed=='random' else int(door_seed)
    if door_seed is not None and not 0<=door_seed<2**31:
        raise ValueError('door_seed 应为 random 或0～2147483647的整数')
    from g1_nav.simulation.tasks import CASES
    if test_case not in ('none',*CASES):raise ValueError('test 只能为 none/basic/workstations/patrol')
    if test_case!='none' and (task!='navigation' or map_source!='scene'):
        raise ValueError('几何坐标测试模板仅用于显式 map_source:=scene 对照；SLAM地图使用 points --simulation go')
    cache, hardware, profile, urdf, geometry = prepare(scene['name'], moving_people, localization, task, map_source, backend, pedestrian_behavior,assets,test_case,viewer=boolean(context,'gui'),doors=doors,door_seed=door_seed)
    metadata = json.loads((cache/'simulation.json').read_text())
    metadata['pedestrian_seed']=pedestrian_seed
    metadata['pedestrian_model']='primitive_person_and_mobile_robot' if scene['name']=='305' else 'primitive_lab_worker'
    (cache/'simulation.json').write_text(json.dumps(metadata,ensure_ascii=False,indent=2))
    hardware['simulation']['pedestrian_seed']=pedestrian_seed
    (cache/'config/hardware.yaml').write_text(yaml.safe_dump(hardware,allow_unicode=True))
    (cache.parent/'active.json').write_text(json.dumps({**metadata, 'pid': os.getpid(),
        'boot_id': Path('/proc/sys/kernel/random/boot_id').read_text().strip()}))
    config = cache/'config/hardware.yaml'
    params = str(cache/'config/generated/nav2.yaml')
    graphics_env=rendering_environment()
    if backend == 'mujoco':
        from g1_nav.simulation.backends.locomotion import ASSETS
        server = ExecuteProcess(cmd=[str(ASSETS/'venv/bin/python3'),str(APP / 'simulation/backends/mujoco_bridge.py'),
            '--cache',str(cache),*(['--gui'] if boolean(context,'gui') else []),
            '--ros-args','-p','use_sim_time:=true'],output='screen',sigterm_timeout='8',
            additional_env=graphics_env)
    else:
        server = ExecuteProcess(cmd=['ign','gazebo','-s','-r','-v','2', str(cache/'lab.sdf')],
                                output='screen', sigterm_timeout='8',additional_env=graphics_env)
    transport = Node(package='ros_gz_bridge', executable='parameter_bridge', name='gazebo_transport',
        arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
                   '/simulation/contacts@ros_gz_interfaces/msg/Contacts[ignition.msgs.Contacts',
                   '/simulation/odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
                   '/simulation/lidar/points@sensor_msgs/msg/PointCloud2[ignition.msgs.PointCloudPacked',
                   '/simulation/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU',
                   '/simulation/drive@geometry_msgs/msg/Twist]ignition.msgs.Twist',
                   '/simulation/body_visual_poses@geometry_msgs/msg/PoseArray]ignition.msgs.Pose_V',
                   *[topic for person in scene['people'] for topic in (
                       f"/simulation/{person['name']}/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist",
                       f"/simulation/{person['name']}/odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry")
                     if moving_people]],
        output='screen', parameters=[{'use_sim_time': True}]) if backend == 'gazebo' else None
    adapter = ExecuteProcess(cmd=['/usr/bin/python3', str(APP / 'simulation/bridge.py'),
        '--ros-args','-p','use_sim_time:=true', '-p', 'hardware_config:='+str(config),
        '-p','localization:='+localization, '-p','task:='+task, '-p','backend:='+backend,
        '-p','spawn_pose:='+str(metadata['initial_pose'])], output='screen')
    safety = ExecuteProcess(cmd=['/usr/bin/python3', str(APP / 'robot/g1_cmd_bridge.py'),
        '--config',str(config),'--ros-args','-p','use_sim_time:=true', '-p','dry_run:=true'], output='screen')
    pedestrians = ExecuteProcess(cmd=['/usr/bin/python3',str(APP / 'simulation/scenes/moving_obstacles.py'),
        '--scene',scene['name'],'--cache',str(cache),'--behavior',pedestrian_behavior,'--seed',str(pedestrian_seed),'--ros-args','-p','use_sim_time:=true'],
        output='screen',sigterm_timeout='5')
    converter = Node(package='g1_navigation', executable='livox_cloud_converter',
        name='livox_cloud_converter', output='screen', parameters=[{
            **cloud_converter_parameters(hardware, task == 'navigation', geometry, use_sim_time=True),
            'simulation_cloud_topic': '/simulation/lidar/points',
            'simulation_livox': True,
            'simulation_packets_per_scan': SENSOR_MODEL['packets_per_scan']}])
    model = Node(package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': urdf, 'use_sim_time': True,
                     'publish_frequency': float(profile['publish_rate_hz'])}],
        output='screen')
    estimation = []
    if localization == 'lio':
        get_package_prefix('fast_lio')
        estimation = [
            Node(package='fast_lio', executable='fastlio_mapping', name='laserMapping',
                 parameters=[str(cache/'config/generated/fastlio.yaml')], output='screen'),
            ExecuteProcess(cmd=['/usr/bin/python3',str(APP / 'localization/odom_adapter.py'),
                '--config',str(config),'--ros-args','-p','use_sim_time:=true',
                '-p','mapping_mode:='+('true' if task=='mapping' else 'false'),
                '-p','articulated_lidar:=true','-p',
                'neutral_sensor_in_base:='+json.dumps(geometry['self_filter_neutral_transform'])], output='screen'),
            (Node(package='g1_navigation', executable='gicp_localizer', name='gicp_localizer',
                 parameters=[str(cache/'config/generated/gicp_localization.yaml'),
                             {'require_initial_pose': True}], output='screen')
             if task == 'navigation' else
             Node(package='rtabmap_slam', executable='rtabmap', name='rtabmap', namespace='rtabmap',
                 parameters=[str(cache/'config/generated/rtabmap_mapping.yaml')],
                 remappings=[('odom', '/odom'), ('scan_cloud', '/cloud_registered_body'),
                             ('initialpose', '/initialpose')], output='screen'))]
    nodes = []
    for package, executable, remaps in [
        ('nav2_map_server','map_server',[]),
        ('nav2_controller','controller_server',[('cmd_vel','cmd_vel_nav')]),
        ('nav2_velocity_smoother','velocity_smoother',
            [('cmd_vel','cmd_vel_nav'),('cmd_vel_smoothed','cmd_vel')]),
        ('nav2_planner','planner_server',[]),
        ('nav2_behaviors','behavior_server',[('cmd_vel','cmd_vel_nav')]),
        ('nav2_bt_navigator','bt_navigator',[])]:
        nodes.append(Node(package=package,executable=executable,name=executable,
                          parameters=[params],remappings=remaps,output='screen'))
    nodes.append(Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',
        name='lifecycle_manager_simulation',output='screen',parameters=[{
            'use_sim_time':True,'autostart':True,'node_names':['map_server','controller_server',
                'planner_server','velocity_smoother','behavior_server','bt_navigator']}]))
    if task != 'navigation':
        nodes = []
    actions = [*[UnsetEnvironmentVariable(key) for key in DDS_PROFILE_VARIABLES],
        SetEnvironmentVariable('ROS_DOMAIN_ID','84'), SetEnvironmentVariable('ROS_LOCALHOST_ONLY','1'),
        SetEnvironmentVariable('RMW_IMPLEMENTATION','rmw_cyclonedds_cpp'),
        SetEnvironmentVariable('CYCLONEDDS_URI',DDS_URI),
        SetEnvironmentVariable('IGN_PARTITION',PARTITION),
        SetEnvironmentVariable('IGN_GAZEBO_SYSTEM_PLUGIN_PATH',
            str(Path(get_package_prefix('g1_navigation'))/'lib')+':'+os.getenv('IGN_GAZEBO_SYSTEM_PLUGIN_PATH', '')),
        SetEnvironmentVariable('OPENBLAS_NUM_THREADS','1'),
        SetEnvironmentVariable('OMP_NUM_THREADS','1'),
        SetEnvironmentVariable('MKL_NUM_THREADS','1'),
        LogInfo(msg=f"{backend} {scene['label']} {size_label}；"
                    f"任务 {task}；定位 {localization}；地图 {map_source}；仪器模型 {metadata['assets']}；"
                    f"通信域 84，仅本机；缓存 {cache}；不连接实体机器人"),
        *([LogInfo(msg='305门初始状态：'+', '.join(
            {'west_entry':'西门','middle_entry':'中门','east_entry':'东门'}[name]+('开启' if state=='open' else '关闭')
            for name,state in metadata['doors']['states'].items())+f"；door_seed={metadata['doors']['seed']}")]
          if metadata.get('doors') else []),
        server,*([transport] if transport is not None else []),adapter,
        *([safety] if task == 'navigation' else []),converter,model,*estimation,*nodes]
    if backend == 'gazebo':
        actions.insert(0, RegisterEventHandler(OnShutdown(
            on_shutdown=[OpaqueFunction(function=stop_gazebo)], handle_once=True)))
    if task == 'navigation':
        # Losing a display must not tear down sensors or the navigation stack.
        # The point dispatcher monitors this session and cancels its own goal.
        actions.append(ExecuteProcess(cmd=['/usr/bin/python3',str(APP / 'stations/stations.py'),
            '--config',str(config),'--map-yaml',str(cache/'maps'/hardware['map_name']/'map.yaml'),
            '--use-sim-time','--motion-mode','simulation','serve'],output='screen'))
    if moving_people:
        actions.extend([pedestrians, RegisterEventHandler(OnProcessExit(target_action=pedestrians,
            on_exit=[EmitEvent(event=Shutdown(reason='仿真行人控制进程退出'))]))])
    # A lost drive bridge / safety / adapter must not leave Gazebo holding a
    # velocity command. Shut down the whole simulation if a core process exits.
    for process in [server,*([transport] if transport is not None else []),adapter,converter,*estimation,*nodes,
                    *([safety] if task == 'navigation' else [])]:
        actions.append(RegisterEventHandler(OnProcessExit(target_action=process,
            on_exit=[EmitEvent(event=Shutdown(reason='仿真核心进程退出'))])))
    if backend == 'gazebo' and boolean(context,'gui'):
        gui = ExecuteProcess(cmd=['ign','gazebo','-g','--gui-config',str(cache/'gui.config')],
                             output='screen',additional_env=gazebo_gui_environment())
        # Use the installed default plugin set, with the camera centered on our lab.
        default_gui = Path('/usr/share/ignition/ignition-gazebo6/gui/gui.config').read_text()
        default_gui = default_gui.replace('<camera_pose>-6 0 6 0 0.5 0</camera_pose>',
                                         '<camera_pose>-4 -8 18 0 0.65 0.72</camera_pose>')
        if scene['name']=='305':
            default_gui=default_gui.replace('<camera_pose>-4 -8 18 0 0.65 0.72</camera_pose>',
                '<camera_pose>11 -8 21 0 0.9 1.57</camera_pose>')
        default_gui = default_gui.replace('name="quick_start" show_again="true"',
                                         'name="quick_start" show_again="false"')
        (cache/'gui.config').write_text(default_gui)
        actions.extend([gui,RegisterEventHandler(OnProcessExit(target_action=gui,
            on_exit=[EmitEvent(event=Shutdown(reason='Gazebo 窗口关闭'))]))])
        if scene['name']=='305':
            actions.append(ExecuteProcess(cmd=['/usr/bin/python3',str(APP / 'simulation/rendering/display.py'),
                '--gazebo-cutaway'],output='screen'))
    if boolean(context,'rviz'):
        viewer = Node(package='rviz2',executable='rviz2',name='rviz2',
            parameters=[{'use_sim_time':True}],arguments=['-d',str(cache/'navigation.rviz')],
            output='screen',additional_env=graphics_env)
        actions.extend([viewer,RegisterEventHandler(OnProcessExit(target_action=viewer,
            on_exit=[EmitEvent(event=Shutdown(reason='RViz 窗口关闭'))]))])
    if boolean(context,'evaluation') and task == 'navigation':
        evaluation_dir=Path(LaunchConfiguration('evaluation_dir').perform(context)).expanduser()
        if not evaluation_dir.is_absolute():evaluation_dir=ROOT/evaluation_dir
        actions.append(ExecuteProcess(cmd=['/usr/bin/python3',str(APP / 'evaluation/navigation_metrics.py'),
            '--config',str(config),'--mode',backend,'--use-sim-time',
            '--output-dir',str(evaluation_dir),
            '--map-yaml',str(cache/'maps'/hardware['map_name']/'map.yaml'),'--nav-config',params],
            output='screen',sigterm_timeout='20'))
    if test_case!='none':
        trial=ExecuteProcess(cmd=['/usr/bin/python3',str(APP / 'simulation/tasks.py'),test_case],output='screen',sigterm_timeout='5')
        actions.extend([trial,RegisterEventHandler(OnProcessExit(target_action=trial,
            on_exit=[EmitEvent(event=Shutdown(reason='固定目标仿真测试结束'))]))])
    if duration:
        actions.append(TimerAction(period=duration,
            actions=[EmitEvent(event=Shutdown(reason='本次仿真达到指定的墙钟时长'))]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('backend',default_value='gazebo',description='gazebo 导航仿真；mujoco 真实关节策略'),
        DeclareLaunchArgument('scene',default_value='normal',
                             description='normal 普通120㎡；complex 复杂384㎡；305 实扫化学实验室'),
        DeclareLaunchArgument('task',default_value='navigation',description='navigation 导航；mapping 建图；walking 仅测试MuJoCo步态'),
        DeclareLaunchArgument('map_source',default_value='slam',description='默认slam：实机同源建图；scene仅用于显式几何先验对照'),
        DeclareLaunchArgument('duration',default_value='0',description='墙钟秒数后自动结束；0不限时，短测建议60～120'),
        DeclareLaunchArgument('gui',default_value='false',description='打开所选后端的三维场景窗口，增加渲染负载'),
        DeclareLaunchArgument('rviz',default_value='true',description='打开 RViz 导航窗口'),
        DeclareLaunchArgument('evaluation',default_value='true',description='保存仿真导航评价'),
        DeclareLaunchArgument('evaluation_dir',default_value='logs/evaluation',description='报告保存位置，相对项目根目录；开发验证使用 logs/development'),
        DeclareLaunchArgument('pedestrians',default_value='auto',description='auto：导航包含行人，建图不加入行人；可显式true/false'),
        DeclareLaunchArgument('pedestrian_behavior',default_value='yielding',description='yielding 行人近距离避免主动撞人；crossing 不让行压力测试'),
        DeclareLaunchArgument('pedestrian_seed',default_value='42',description='305随机行走种子，相同数值可复现去向；换整数可换路线'),
        DeclareLaunchArgument('doors',default_value='auto',description='305门：auto导航随机、建图全开；可选random/open/closed'),
        DeclareLaunchArgument('door_seed',default_value='random',description='305随机门种子：random每次重抽，指定整数可复现'),
        DeclareLaunchArgument('assets',default_value='auto',description='auto 使用已安装化学模型；builtin 内置简化；chemlab 必须加载已安装模型'),
        DeclareLaunchArgument('test',default_value='none',description='none 手动选点；basic 基础到达；workstations 工位靠近；patrol 跨区域巡检'),
        DeclareLaunchArgument('localization',default_value='lio',
                             description='lio 使用实机 FAST-LIO + GICP；ground_truth 仅用于规划调试'),
        OpaqueFunction(function=setup)])
